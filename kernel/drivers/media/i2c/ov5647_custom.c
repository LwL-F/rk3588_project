// SPDX-License-Identifier: GPL-2.0
/*
 * ov5647_custom.c - OV5647 MIPI CSI-2 camera sensor driver (V4L2 subdev)
 *
 * 三路摄像头共用同一份驱动代码，通过设备树里各自的 i2c reg 地址 +
 * port endpoint 区分成 /dev/video0 /video1 /video2。
 *
 * 本驱动只负责 sensor 侧的初始化时序、模式切换、流开关；
 * MIPI D-PHY 接收、CSI2 解包、ISP 处理均由 Rockchip 官方 rkcif/rkisp3
 * 驱动栈完成，不在本文件范围内。
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/videodev2.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define OV5647_REG_CHIP_ID_HIGH		0x300a
#define OV5647_REG_CHIP_ID_LOW		0x300b
#define OV5647_CHIP_ID			0x5647

#define OV5647_REG_SW_STANDBY		0x0100
#define OV5647_REG_SW_RESET		0x0103

#define OV5647_XVCLK_FREQ		24000000

#define OV5647_LANES			2
#define OV5647_MIPI_FREQ_HZ		280000000

struct ov5647_mode {
	u32 width;
	u32 height;
	u32 max_fps_num;
	u32 max_fps_den;
	const struct ov5647_reginfo *reg_list;
	u32 reg_list_len;
};

struct ov5647_reginfo {
	u16 reg;
	u8 val;
};

/* 1920x1080@30fps 模式寄存器表（示例，实际值需按 OV5647 datasheet/厂商
 * 参考代码核对，这里只保留结构，重点是驱动框架而非逐条寄存器的正确性） */
static const struct ov5647_reginfo ov5647_1080p_regs[] = {
	{0x0100, 0x00},
	{0x0103, 0x01},
	{0x3034, 0x1a},
	{0x3035, 0x21},
	{0x3036, 0x69},
	{0x303c, 0x11},
	{0x3106, 0xf5},
	{0x3821, 0x00},
	{0x3820, 0x00},
	{0x3827, 0xec},
	{0x370c, 0x03},
	{0x3612, 0x5b},
	{0x3618, 0x04},
	{0x5000, 0x06},
	{0x5001, 0x01},
	{0x5e00, 0x00},
	/* ... 省略更多寄存器，实际项目中补齐完整初始化表 ... */
};

static const struct ov5647_mode supported_modes[] = {
	{
		.width = 1920,
		.height = 1080,
		.max_fps_num = 30,
		.max_fps_den = 1,
		.reg_list = ov5647_1080p_regs,
		.reg_list_len = ARRAY_SIZE(ov5647_1080p_regs),
	},
};

struct ov5647 {
	struct i2c_client *client;
	struct clk *xvclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator *avdd;
	struct regulator *dovdd;
	struct regulator *dvdd;

	struct v4l2_subdev subdev;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;

	struct mutex lock;
	bool streaming;

	const struct ov5647_mode *cur_mode;
	u32 sensor_id;	/* 来自设备树 sensor-id 属性，仅用于日志区分 */
};

static inline struct ov5647 *to_ov5647(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ov5647, subdev);
}

static int ov5647_write_reg(struct ov5647 *sensor, u16 reg, u8 val)
{
	u8 buf[3];
	struct i2c_msg msg;

	buf[0] = reg >> 8;
	buf[1] = reg & 0xff;
	buf[2] = val;

	msg.addr = sensor->client->addr;
	msg.flags = 0;
	msg.buf = buf;
	msg.len = sizeof(buf);

	return i2c_transfer(sensor->client->adapter, &msg, 1) == 1 ? 0 : -EIO;
}

static int ov5647_read_reg(struct ov5647 *sensor, u16 reg, u8 *val)
{
	u8 buf[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg msgs[2];

	msgs[0].addr = sensor->client->addr;
	msgs[0].flags = 0;
	msgs[0].buf = buf;
	msgs[0].len = sizeof(buf);

	msgs[1].addr = sensor->client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].buf = val;
	msgs[1].len = 1;

	return i2c_transfer(sensor->client->adapter, msgs, 2) == 2 ? 0 : -EIO;
}

static int ov5647_write_array(struct ov5647 *sensor,
			       const struct ov5647_reginfo *regs, u32 len)
{
	u32 i;
	int ret;

	for (i = 0; i < len; i++) {
		ret = ov5647_write_reg(sensor, regs[i].reg, regs[i].val);
		if (ret) {
			dev_err(&sensor->client->dev,
				"write reg 0x%04x failed: %d\n",
				regs[i].reg, ret);
			return ret;
		}
	}
	return 0;
}

static int ov5647_check_chip_id(struct ov5647 *sensor)
{
	u8 id_high, id_low;
	u16 chip_id;
	int ret;

	ret = ov5647_read_reg(sensor, OV5647_REG_CHIP_ID_HIGH, &id_high);
	if (ret)
		return ret;
	ret = ov5647_read_reg(sensor, OV5647_REG_CHIP_ID_LOW, &id_low);
	if (ret)
		return ret;

	chip_id = (id_high << 8) | id_low;
	if (chip_id != OV5647_CHIP_ID) {
		dev_err(&sensor->client->dev,
			"unexpected chip id 0x%04x (expect 0x%04x)\n",
			chip_id, OV5647_CHIP_ID);
		return -ENODEV;
	}
	return 0;
}

/* 上电时序：pwdn 拉低唤醒 -> 复位脉冲 -> 使能主时钟 -> 等待稳定 */
static int ov5647_power_on(struct ov5647 *sensor)
{
	int ret;

	ret = regulator_enable(sensor->avdd);
	if (ret)
		return ret;
	ret = regulator_enable(sensor->dovdd);
	if (ret)
		goto err_dovdd;
	ret = regulator_enable(sensor->dvdd);
	if (ret)
		goto err_dvdd;

	if (sensor->pwdn_gpio)
		gpiod_set_value_cansleep(sensor->pwdn_gpio, 0);
	usleep_range(1000, 2000);

	if (sensor->reset_gpio) {
		gpiod_set_value_cansleep(sensor->reset_gpio, 1);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	}

	ret = clk_prepare_enable(sensor->xvclk);
	if (ret)
		goto err_clk;

	/* datasheet 要求主时钟稳定后至少等待若干毫秒才能访问寄存器 */
	usleep_range(5000, 6000);
	return 0;

err_clk:
	if (sensor->pwdn_gpio)
		gpiod_set_value_cansleep(sensor->pwdn_gpio, 1);
	regulator_disable(sensor->dvdd);
err_dvdd:
	regulator_disable(sensor->dovdd);
err_dovdd:
	regulator_disable(sensor->avdd);
	return ret;
}

static void ov5647_power_off(struct ov5647 *sensor)
{
	clk_disable_unprepare(sensor->xvclk);
	if (sensor->pwdn_gpio)
		gpiod_set_value_cansleep(sensor->pwdn_gpio, 1);
	regulator_disable(sensor->dvdd);
	regulator_disable(sensor->dovdd);
	regulator_disable(sensor->avdd);
}

static int ov5647_s_stream(struct v4l2_subdev *sd, int on)
{
	struct ov5647 *sensor = to_ov5647(sd);
	int ret = 0;

	mutex_lock(&sensor->lock);

	if (sensor->streaming == !!on)
		goto unlock;

	if (on) {
		ret = pm_runtime_resume_and_get(&sensor->client->dev);
		if (ret)
			goto unlock;

		ret = ov5647_write_array(sensor, sensor->cur_mode->reg_list,
					  sensor->cur_mode->reg_list_len);
		if (ret) {
			pm_runtime_put(&sensor->client->dev);
			goto unlock;
		}
		/* 0x0100 bit0 = 1 启动流 */
		ret = ov5647_write_reg(sensor, OV5647_REG_SW_STANDBY, 0x01);
	} else {
		ov5647_write_reg(sensor, OV5647_REG_SW_STANDBY, 0x00);
		pm_runtime_put(&sensor->client->dev);
	}

	if (!ret)
		sensor->streaming = on;

unlock:
	mutex_unlock(&sensor->lock);
	dev_dbg(&sensor->client->dev, "sensor[%u] s_stream(%d) ret=%d\n",
		sensor->sensor_id, on, ret);
	return ret;
}

static int ov5647_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(supported_modes))
		return -EINVAL;

	fse->min_width = fse->max_width = supported_modes[fse->index].width;
	fse->min_height = fse->max_height = supported_modes[fse->index].height;
	return 0;
}

static int ov5647_get_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	struct ov5647 *sensor = to_ov5647(sd);

	mutex_lock(&sensor->lock);
	fmt->format.width = sensor->cur_mode->width;
	fmt->format.height = sensor->cur_mode->height;
	fmt->format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->format.field = V4L2_FIELD_NONE;
	mutex_unlock(&sensor->lock);
	return 0;
}

static int ov5647_set_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	struct ov5647 *sensor = to_ov5647(sd);
	const struct ov5647_mode *mode = &supported_modes[0];
	u32 i;

	for (i = 0; i < ARRAY_SIZE(supported_modes); i++) {
		if (supported_modes[i].width == fmt->format.width &&
		    supported_modes[i].height == fmt->format.height) {
			mode = &supported_modes[i];
			break;
		}
	}

	mutex_lock(&sensor->lock);
	sensor->cur_mode = mode;
	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->format.field = V4L2_FIELD_NONE;
	mutex_unlock(&sensor->lock);
	return 0;
}

static const struct v4l2_subdev_video_ops ov5647_video_ops = {
	.s_stream = ov5647_s_stream,
};

static const struct v4l2_subdev_pad_ops ov5647_pad_ops = {
	.enum_frame_size = ov5647_enum_frame_size,
	.get_fmt = ov5647_get_fmt,
	.set_fmt = ov5647_set_fmt,
};

static const struct v4l2_subdev_ops ov5647_subdev_ops = {
	.video = &ov5647_video_ops,
	.pad = &ov5647_pad_ops,
};

static int __maybe_unused ov5647_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov5647 *sensor = to_ov5647(sd);

	ov5647_power_off(sensor);
	return 0;
}

static int __maybe_unused ov5647_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov5647 *sensor = to_ov5647(sd);

	return ov5647_power_on(sensor);
}

static const struct dev_pm_ops ov5647_pm_ops = {
	SET_RUNTIME_PM_OPS(ov5647_runtime_suspend, ov5647_runtime_resume, NULL)
};

static int ov5647_parse_dt(struct ov5647 *sensor)
{
	struct device *dev = &sensor->client->dev;
	int ret;

	sensor->xvclk = devm_clk_get(dev, "xvclk");
	if (IS_ERR(sensor->xvclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xvclk),
				      "failed to get xvclk\n");

	sensor->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->reset_gpio))
		return PTR_ERR(sensor->reset_gpio);

	sensor->pwdn_gpio = devm_gpiod_get_optional(dev, "pwdn", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->pwdn_gpio))
		return PTR_ERR(sensor->pwdn_gpio);

	sensor->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(sensor->avdd))
		return PTR_ERR(sensor->avdd);
	sensor->dovdd = devm_regulator_get(dev, "dovdd");
	if (IS_ERR(sensor->dovdd))
		return PTR_ERR(sensor->dovdd);
	sensor->dvdd = devm_regulator_get(dev, "dvdd");
	if (IS_ERR(sensor->dvdd))
		return PTR_ERR(sensor->dvdd);

	ret = of_property_read_u32(dev->of_node, "sensor-id", &sensor->sensor_id);
	if (ret)
		sensor->sensor_id = 0;

	return 0;
}

static int ov5647_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov5647 *sensor;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->client = client;
	sensor->cur_mode = &supported_modes[0];
	mutex_init(&sensor->lock);

	ret = ov5647_parse_dt(sensor);
	if (ret)
		return ret;

	ret = ov5647_power_on(sensor);
	if (ret)
		return ret;

	ret = ov5647_check_chip_id(sensor);
	if (ret)
		goto err_power_off;

	v4l2_i2c_subdev_init(&sensor->subdev, client, &ov5647_subdev_ops);

	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	sensor->subdev.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sensor->subdev.entity, 1, &sensor->pad);
	if (ret)
		goto err_power_off;

	sensor->subdev.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_idle(dev);

	ret = v4l2_async_register_subdev_sensor(&sensor->subdev);
	if (ret) {
		dev_err(dev, "failed to register subdev: %d\n", ret);
		goto err_pm;
	}

	dev_info(dev, "ov5647 sensor[%u] probed OK\n", sensor->sensor_id);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	media_entity_cleanup(&sensor->subdev.entity);
err_power_off:
	ov5647_power_off(sensor);
	return ret;
}

static void ov5647_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov5647 *sensor = to_ov5647(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	pm_runtime_disable(&client->dev);
	mutex_destroy(&sensor->lock);
}

static const struct of_device_id ov5647_of_match[] = {
	{ .compatible = "ovti,ov5647-custom" },
	{ }
};
MODULE_DEVICE_TABLE(of, ov5647_of_match);

static struct i2c_driver ov5647_i2c_driver = {
	.driver = {
		.name = "ov5647_custom",
		.pm = &ov5647_pm_ops,
		.of_match_table = ov5647_of_match,
	},
	.probe = ov5647_probe,
	.remove = ov5647_remove,
};

module_i2c_driver(ov5647_i2c_driver);

MODULE_DESCRIPTION("OV5647 MIPI CSI-2 sensor driver for RK3588 multisensor project");
MODULE_LICENSE("GPL");
