# RK3588 三目MIPI摄像头 + MPU6050 IMU 多传感器融合系统

迁移自 `platform2_ptz` + `platform2_ai/ai_eufy` 的多传感器融合设计思路（环形队列管理、
帧级时间戳、置信度融合评分、跨视场接力切换），移植到 RK3588 + 3路MIPI摄像头 + MPU6050 IMU
的硬件平台上，实现一个可编译、可跑通、可验证的最小可行系统。

## 硬件假设

- RK3588 评估板 / 自制载板，Rockchip vendor kernel（5.10 BSP），已包含 `rkcif`/`rkisp3` 驱动
  和 MIPI D-PHY 驱动，本项目不重写这部分，只写 sensor 侧驱动
- 3 路 MIPI 摄像头：OV5647（RAW10，1/2 lane 均可），分别接到 RK3588 的 3 个 CSI RX PHY
- IMU：MPU6050，I2C 接口，INT 引脚接 GPIO 做数据就绪中断（无中断引脚可退化为 hrtimer 轮询）

## 目录结构

```
rk3588_multisensor/
├── kernel/
│   ├── drivers/media/i2c/ov5647_custom.c   # 三路摄像头共用同一份 sensor 驱动
│   └── drivers/misc/mpu6050_ts.c            # IMU 字符设备驱动（打时间戳是关键）
├── dts/
│   └── rk3588-multisensor.dtsi              # 3路摄像头 + IMU 设备树片段
├── app/
│   ├── include/
│   │   ├── cam_ringbuf.h
│   │   ├── imu_ringbuf.h
│   │   └── sensor_fusion.h
│   ├── src/
│   │   ├── cam_ringbuf.c      # 功能1：环形队列 + 智能丢帧保鲜
│   │   ├── cam_capture.c      # V4L2 mmap 采集线程
│   │   ├── imu_ringbuf.c
│   │   ├── imu_capture.c      # /dev/imu0 读取线程
│   │   ├── sensor_fusion.c    # 功能2：时间戳对齐 + 运动触发
│   │   ├── cam_relay.c        # 功能3：三目接力切换
│   │   └── main.c
│   ├── config/
│   │   └── sensor_fusion.cfg  # 可调参数外部化
│   └── Makefile
└── README.md
```

## 三个核心功能

| # | 功能 | 对应原系统模块 |
|---|---|---|
| 1 | 三路摄像头环形缓冲 + 智能丢帧保鲜 | `ai_sourcedata_queue.c` + `ai_sourcedata.c` |
| 2 | IMU-摄像头时间戳对齐 + 运动触发抓拍 | `ptz_radar_ai_fusion.c` 时间窗+置信度融合 |
| 3 | 三目视场接力切换（重叠区目标交接） | `ptz_track_relay.c` + `calib_map_interface.h` |

## 编译

内核驱动（需要在已配置好的 kernel 源码树中编译，此处假设 `KERNEL_DIR` 已指向 BSP 源码树）：

```bash
cp kernel/drivers/media/i2c/ov5647_custom.c $KERNEL_DIR/drivers/media/i2c/
cp kernel/drivers/misc/mpu6050_ts.c $KERNEL_DIR/drivers/misc/
# 把 dts/rk3588-multisensor.dtsi 里的内容 include 进具体板级 dts 文件
# 在对应 Kconfig/Makefile 里加上编译项后
cd $KERNEL_DIR && make ARCH=arm64 modules
```

用户态应用：

```bash
cd app
make
sudo ./multisensor_app
```

## 验证步骤见方案文档

1. `dmesg` 确认 3 个 sensor subdev bind 成功；`v4l2-ctl --list-devices` 看到 `/dev/video0~2`；
   `i2cdetect -y 5` 能看到 `0x68`
2. `v4l2-ctl -d /dev/video0 --stream-mmap --stream-count=30` 验证单路取流
3. 制造消费延迟，观察日志确认丢帧策略是"丢旧留新"
4. 晃动设备观察 camera_ts 与 imu_ts 匹配差值（应在个位数毫秒内），确认运动触发
5. 让物体在三个视场间移动，观察 `active_cam_id` 切换且不抖动
