// SPDX-License-Identifier: GPL-2.0
/*
 * mpu6050_ts.c - MPU6050 6-axis IMU character device driver with timestamp
 *
 * 每次读到一组 accel+gyro 样本，用 ktime_get_ns() 打时间戳（CLOCK_MONOTONIC），
 * 与 V4L2 videobuf2 默认使用的时钟源一致，用户态做摄像头帧与IMU样本对齐时
 * 不需要做时钟域转换。
 *
 * 支持两种采样触发方式：
 *   1. INT引脚接了GPIO：数据就绪触发 threaded irq 读取（推荐，抖动小）
 *   2. 没接INT引脚：退化为 hrtimer 定时轮询（sample-rate-hz 决定周期）
 *
 * 用户态通过 read(fd, buf, sizeof(struct imu_sample) * N) 一次性取出
 * kfifo 里缓存的所有样本。
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/kfifo.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/uaccess.h>
#include <linux/ktime.h>

#define MPU6050_REG_WHO_AM_I		0x75
#define MPU6050_WHO_AM_I_VAL		0x68

#define MPU6050_REG_PWR_MGMT_1		0x6b
#define MPU6050_REG_SMPLRT_DIV		0x19
#define MPU6050_REG_CONFIG		0x1a
#define MPU6050_REG_GYRO_CONFIG		0x1b
#define MPU6050_REG_ACCEL_CONFIG	0x1c
#define MPU6050_REG_INT_ENABLE		0x38
#define MPU6050_REG_INT_STATUS		0x3a
#define MPU6050_REG_ACCEL_XOUT_H	0x3b
#define MPU6050_REG_TEMP_OUT_H		0x41
#define MPU6050_REG_GYRO_XOUT_H		0x43

#define MPU6050_RAW_DATA_LEN		14	/* accel(6)+temp(2)+gyro(6) */

#define IMU_FIFO_SIZE			256	/* 必须是2的幂，kfifo要求 */

struct imu_sample {
	__s16 accel_x, accel_y, accel_z;
	__s16 gyro_x, gyro_y, gyro_z;
	__s16 temp;
	__u64 timestamp_ns;
};

struct mpu6050_dev {
	struct i2c_client *client;
	struct miscdevice miscdev;

	int irq;
	struct hrtimer poll_timer;
	bool use_irq;

	u32 sample_rate_hz;
	u32 gyro_range_dps;
	u32 accel_range_g;

	DECLARE_KFIFO(fifo, struct imu_sample, IMU_FIFO_SIZE);
	spinlock_t fifo_lock;
	wait_queue_head_t read_wait;
};

static inline struct mpu6050_dev *misc_to_mpu(struct miscdevice *m)
{
	return container_of(m, struct mpu6050_dev, miscdev);
}

static int mpu6050_read_reg(struct mpu6050_dev *dev, u8 reg, u8 *val)
{
	struct i2c_msg msgs[2];

	msgs[0].addr = dev->client->addr;
	msgs[0].flags = 0;
	msgs[0].buf = &reg;
	msgs[0].len = 1;

	msgs[1].addr = dev->client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].buf = val;
	msgs[1].len = 1;

	return i2c_transfer(dev->client->adapter, msgs, 2) == 2 ? 0 : -EIO;
}

static int mpu6050_write_reg(struct mpu6050_dev *dev, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = {
		.addr = dev->client->addr,
		.flags = 0,
		.buf = buf,
		.len = sizeof(buf),
	};

	return i2c_transfer(dev->client->adapter, &msg, 1) == 1 ? 0 : -EIO;
}

static int mpu6050_burst_read(struct mpu6050_dev *dev, u8 start_reg,
			       u8 *buf, size_t len)
{
	struct i2c_msg msgs[2];

	msgs[0].addr = dev->client->addr;
	msgs[0].flags = 0;
	msgs[0].buf = &start_reg;
	msgs[0].len = 1;

	msgs[1].addr = dev->client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].buf = buf;
	msgs[1].len = len;

	return i2c_transfer(dev->client->adapter, msgs, 2) == 2 ? 0 : -EIO;
}

/* Sample Rate = GyroOutputRate / (1 + SMPLRT_DIV)，DLPF使能时GyroOutputRate=1kHz */
static u8 mpu6050_calc_smplrt_div(u32 rate_hz)
{
	int div;

	if (rate_hz == 0 || rate_hz > 1000)
		rate_hz = 200;

	div = 1000 / rate_hz - 1;
	if (div < 0)
		div = 0;
	if (div > 255)
		div = 255;
	return (u8)div;
}

static u8 mpu6050_calc_gyro_fs_sel(u32 dps)
{
	if (dps <= 250)
		return 0;
	if (dps <= 500)
		return 1;
	if (dps <= 1000)
		return 2;
	return 3; /* 2000dps */
}

static u8 mpu6050_calc_accel_fs_sel(u32 g)
{
	if (g <= 2)
		return 0;
	if (g <= 4)
		return 1;
	if (g <= 8)
		return 2;
	return 3; /* 16g */
}

static int mpu6050_hw_init(struct mpu6050_dev *dev)
{
	int ret;
	u8 id;

	ret = mpu6050_read_reg(dev, MPU6050_REG_WHO_AM_I, &id);
	if (ret)
		return ret;
	if (id != MPU6050_WHO_AM_I_VAL) {
		dev_err(&dev->client->dev,
			"unexpected WHO_AM_I 0x%02x (expect 0x%02x)\n",
			id, MPU6050_WHO_AM_I_VAL);
		return -ENODEV;
	}

	/* 唤醒芯片，退出sleep模式，使用内部8MHz振荡器 */
	ret = mpu6050_write_reg(dev, MPU6050_REG_PWR_MGMT_1, 0x00);
	if (ret)
		return ret;
	usleep_range(10000, 12000);

	/* DLPF: 配置数字低通滤波，Gyro输出率固定为1kHz */
	ret = mpu6050_write_reg(dev, MPU6050_REG_CONFIG, 0x03);
	if (ret)
		return ret;

	ret = mpu6050_write_reg(dev, MPU6050_REG_SMPLRT_DIV,
				 mpu6050_calc_smplrt_div(dev->sample_rate_hz));
	if (ret)
		return ret;

	ret = mpu6050_write_reg(dev, MPU6050_REG_GYRO_CONFIG,
				 mpu6050_calc_gyro_fs_sel(dev->gyro_range_dps) << 3);
	if (ret)
		return ret;

	ret = mpu6050_write_reg(dev, MPU6050_REG_ACCEL_CONFIG,
				 mpu6050_calc_accel_fs_sel(dev->accel_range_g) << 3);
	if (ret)
		return ret;

	if (dev->use_irq) {
		/* INT_ENABLE bit0: DATA_RDY_EN */
		ret = mpu6050_write_reg(dev, MPU6050_REG_INT_ENABLE, 0x01);
		if (ret)
			return ret;
	}

	return 0;
}

static void mpu6050_push_sample(struct mpu6050_dev *dev)
{
	u8 raw[MPU6050_RAW_DATA_LEN];
	struct imu_sample sample;
	int ret;
	unsigned long flags;

	/* burst 读取一次性拿全部14字节，减少总线开销和采样间的时序抖动 */
	ret = mpu6050_burst_read(dev, MPU6050_REG_ACCEL_XOUT_H, raw,
				  MPU6050_RAW_DATA_LEN);
	if (ret) {
		dev_warn_ratelimited(&dev->client->dev,
				      "burst read failed: %d\n", ret);
		return;
	}

	/* 打时间戳的时刻尽量贴近I2C传输完成瞬间，
	 * 这是保证与摄像头帧对齐精度的关键 */
	sample.timestamp_ns = ktime_get_ns();

	sample.accel_x = (raw[0] << 8) | raw[1];
	sample.accel_y = (raw[2] << 8) | raw[3];
	sample.accel_z = (raw[4] << 8) | raw[5];
	sample.temp    = (raw[6] << 8) | raw[7];
	sample.gyro_x  = (raw[8] << 8) | raw[9];
	sample.gyro_y  = (raw[10] << 8) | raw[11];
	sample.gyro_z  = (raw[12] << 8) | raw[13];

	spin_lock_irqsave(&dev->fifo_lock, flags);
	if (kfifo_is_full(&dev->fifo)) {
		/* 与摄像头环形队列同样的"丢旧留新"策略 */
		struct imu_sample discard;

		kfifo_get(&dev->fifo, &discard);
	}
	kfifo_put(&dev->fifo, sample);
	spin_unlock_irqrestore(&dev->fifo_lock, flags);

	wake_up_interruptible(&dev->read_wait);
}

static irqreturn_t mpu6050_irq_thread(int irq, void *data)
{
	struct mpu6050_dev *dev = data;
	u8 status;

	/* 读 INT_STATUS 会自动清中断标志位 */
	if (mpu6050_read_reg(dev, MPU6050_REG_INT_STATUS, &status))
		return IRQ_HANDLED;

	if (status & 0x01)
		mpu6050_push_sample(dev);

	return IRQ_HANDLED;
}

static enum hrtimer_restart mpu6050_poll_timer_fn(struct hrtimer *timer)
{
	struct mpu6050_dev *dev = container_of(timer, struct mpu6050_dev,
						poll_timer);
	ktime_t period;

	mpu6050_push_sample(dev);

	period = ktime_set(0, NSEC_PER_SEC / dev->sample_rate_hz);
	hrtimer_forward_now(timer, period);
	return HRTIMER_RESTART;
}

static ssize_t mpu6050_dev_read(struct file *file, char __user *buf,
				 size_t count, loff_t *ppos)
{
	struct mpu6050_dev *dev = misc_to_mpu(file->private_data);
	struct imu_sample sample;
	size_t copied = 0;
	unsigned long flags;
	int ret;

	if (count < sizeof(sample))
		return -EINVAL;

	if (kfifo_is_empty(&dev->fifo)) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(dev->read_wait,
						!kfifo_is_empty(&dev->fifo));
		if (ret)
			return ret;
	}

	while (copied + sizeof(sample) <= count) {
		bool got;

		spin_lock_irqsave(&dev->fifo_lock, flags);
		got = kfifo_get(&dev->fifo, &sample);
		spin_unlock_irqrestore(&dev->fifo_lock, flags);

		if (!got)
			break;

		if (copy_to_user(buf + copied, &sample, sizeof(sample)))
			return copied ? copied : -EFAULT;

		copied += sizeof(sample);
	}

	return copied;
}

static __poll_t mpu6050_dev_poll(struct file *file, poll_table *wait)
{
	struct mpu6050_dev *dev = misc_to_mpu(file->private_data);

	poll_wait(file, &dev->read_wait, wait);
	return kfifo_is_empty(&dev->fifo) ? 0 : (EPOLLIN | EPOLLRDNORM);
}

static const struct file_operations mpu6050_fops = {
	.owner = THIS_MODULE,
	.read = mpu6050_dev_read,
	.poll = mpu6050_dev_poll,
	.llseek = noop_llseek,
};

static int mpu6050_parse_dt(struct mpu6050_dev *dev)
{
	struct device_node *np = dev->client->dev.of_node;

	if (of_property_read_u32(np, "sample-rate-hz", &dev->sample_rate_hz))
		dev->sample_rate_hz = 200;
	if (of_property_read_u32(np, "gyro-range-dps", &dev->gyro_range_dps))
		dev->gyro_range_dps = 500;
	if (of_property_read_u32(np, "accel-range-g", &dev->accel_range_g))
		dev->accel_range_g = 4;

	return 0;
}

static int mpu6050_probe(struct i2c_client *client)
{
	struct mpu6050_dev *dev;
	int ret;

	dev = devm_kzalloc(&client->dev, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	dev->client = client;
	i2c_set_clientdata(client, dev);

	mpu6050_parse_dt(dev);

	INIT_KFIFO(dev->fifo);
	spin_lock_init(&dev->fifo_lock);
	init_waitqueue_head(&dev->read_wait);

	dev->irq = client->irq;
	dev->use_irq = (dev->irq > 0);

	ret = mpu6050_hw_init(dev);
	if (ret)
		return ret;

	if (dev->use_irq) {
		ret = devm_request_threaded_irq(&client->dev, dev->irq,
						 NULL, mpu6050_irq_thread,
						 IRQF_TRIGGER_RISING | IRQF_ONESHOT,
						 "mpu6050_ts", dev);
		if (ret) {
			dev_warn(&client->dev,
				 "request irq failed(%d), fallback to polling\n",
				 ret);
			dev->use_irq = false;
		}
	}

	if (!dev->use_irq) {
		hrtimer_init(&dev->poll_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
		dev->poll_timer.function = mpu6050_poll_timer_fn;
		hrtimer_start(&dev->poll_timer,
			      ktime_set(0, NSEC_PER_SEC / dev->sample_rate_hz),
			      HRTIMER_MODE_REL);
	}

	dev->miscdev.minor = MISC_DYNAMIC_MINOR;
	dev->miscdev.name = "imu0";
	dev->miscdev.fops = &mpu6050_fops;
	ret = misc_register(&dev->miscdev);
	if (ret) {
		if (dev->use_irq)
			devm_free_irq(&client->dev, dev->irq, dev);
		else
			hrtimer_cancel(&dev->poll_timer);
		return ret;
	}

	dev_info(&client->dev,
		 "mpu6050 probed OK, rate=%uHz gyro=%udps accel=%ug mode=%s\n",
		 dev->sample_rate_hz, dev->gyro_range_dps, dev->accel_range_g,
		 dev->use_irq ? "irq" : "polling");
	return 0;
}

static void mpu6050_remove(struct i2c_client *client)
{
	struct mpu6050_dev *dev = i2c_get_clientdata(client);

	misc_deregister(&dev->miscdev);
	if (!dev->use_irq)
		hrtimer_cancel(&dev->poll_timer);
}

static const struct of_device_id mpu6050_of_match[] = {
	{ .compatible = "invensense,mpu6050-custom" },
	{ }
};
MODULE_DEVICE_TABLE(of, mpu6050_of_match);

static struct i2c_driver mpu6050_i2c_driver = {
	.driver = {
		.name = "mpu6050_ts",
		.of_match_table = mpu6050_of_match,
	},
	.probe = mpu6050_probe,
	.remove = mpu6050_remove,
};

module_i2c_driver(mpu6050_i2c_driver);

MODULE_DESCRIPTION("MPU6050 IMU driver with monotonic timestamp for sensor fusion");
MODULE_LICENSE("GPL");
