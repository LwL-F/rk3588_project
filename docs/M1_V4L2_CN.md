# M1：RK3588 V4L2 采集基线

M1 的目标是先把摄像头采集独立跑稳，不接 RGA、RKNN、MPP 或网络：

- 1920×1080；
- 30 FPS；
- NV12 或 NV12M；
- V4L2 MMAP，4 个缓冲区；
- 连续运行 30 分钟；
- 驱动序列号推算的丢帧率低于 0.1%；
- `V4L2_BUF_FLAG_ERROR` 错误帧为 0；
- 采集超时为 0。

## 1. 需要确认的硬件信息

正点原子有多种 RK3588 板型和摄像头模组。开始前记录：

- 开发板完整型号；
- 系统镜像名称与版本；
- 摄像头传感器型号；
- 使用的 MIPI-CSI 接口编号；
- 摄像头排线是否在断电状态下安装。

摄像头节点和媒体拓扑由板型、接口、传感器驱动以及设备树共同决定，不要直接假设
目标节点一定是 `/dev/video0`。

## 2. 将最新版工程同步到 WSL

在 Ubuntu 22.04 WSL 中执行：

```bash
mkdir -p ~/src/rk3588-ai-video-starter
cp -a \
  /mnt/c/Users/Administrator/Documents/Codex/2026-07-28/wo/outputs/rk3588-ai-video-starter/. \
  ~/src/rk3588-ai-video-starter/
chmod +x ~/src/rk3588-ai-video-starter/scripts/*.sh
```

## 3. 将工程传到开发板

把下面的地址和用户名替换成开发板实际值：

```bash
export RK_BOARD=root@192.168.1.100
ssh "$RK_BOARD" 'mkdir -p ~/rk3588-ai-video-starter'
scp -r ~/src/rk3588-ai-video-starter/. \
  "$RK_BOARD":~/rk3588-ai-video-starter/
ssh "$RK_BOARD"
```

如果板端禁止 root SSH，使用系统提供的普通用户，并通过 `sudo` 安装依赖。

## 4. 板端安装依赖并构建

以下命令均在 RK3588 开发板执行：

```bash
sudo apt update
sudo apt install -y build-essential cmake ninja-build v4l-utils

cd ~/rk3588-ai-video-starter
chmod +x scripts/*.sh
./scripts/build_host.sh
```

`build_host` 在这里表示“当前 Linux 主机原生构建”；在 RK3588 上生成的就是
AArch64 程序。

若打开视频节点提示 `Permission denied`：

```bash
sudo usermod -aG video "$USER"
```

随后退出 SSH 并重新登录，使用户组生效。

## 5. 识别正确的视频节点

执行：

```bash
cd ~/rk3588-ai-video-starter
./scripts/probe_v4l2.sh | tee m1-probe.log
```

同时记录板端信息：

```bash
tr -d '\0' </proc/device-tree/model
echo
uname -a
cat /etc/os-release
dmesg | grep -Ei 'rkisp|rkcif|mipi|csi|camera|sensor' | tail -n 100
```

从探测结果里寻找同时满足以下条件的 Capture 节点：

- 支持 `Video Capture` 或 `Video Capture Multiplanar`；
- 格式列表中存在 `NV12` 或 `NM12`；
- 支持 1920×1080；
- 对应已连接的 MIPI 摄像头媒体链路。

`NM12` 是 V4L2 的 NV12M FOURCC，表示 Y 与 UV 位于独立内存平面。

## 6. 先用 v4l2-ctl 做 10 秒基线

假设探测得到的节点为 `/dev/video11`：

```bash
v4l2-ctl \
  -d /dev/video11 \
  --set-fmt-video=width=1920,height=1080,pixelformat=NV12 \
  --set-parm=30 \
  --stream-mmap=4 \
  --stream-count=300 \
  --stream-to=/dev/null \
  --verbose
```

如果节点只支持 `NM12`，将 `pixelformat=NV12` 改成 `pixelformat=NM12`。

这一步失败时先解决传感器、设备树、媒体链路或节点选择问题，不进入自研程序调试。

## 7. 运行自研 MMAP 采集程序

NV12 节点运行 60 秒：

```bash
./scripts/run_m1.sh /dev/video11 60 NV12
```

NV12M/NM12 节点运行 60 秒：

```bash
./scripts/run_m1.sh /dev/video11 60 NV12M
```

程序会：

- 自动选择单平面或多平面 V4L2 API；
- 协商分辨率、像素格式和帧率；
- 申请并映射 4 个 MMAP 缓冲区；
- 使用 `poll → VIDIOC_DQBUF → VIDIOC_QBUF` 循环采集；
- 每秒打印窗口 FPS；
- 依据 V4L2 `sequence` 统计丢帧；
- 统计错误帧与 2 秒采集超时；
- 写出逐帧 CSV 与第一帧原始数据。

日志保存在项目的 `logs/` 目录。采集结束后，脚本会自动分析 CSV，并按
FPS、丢帧率和错误帧给出 `PASS` 或 `FAIL`。

## 8. 30 分钟验收

短测通过后执行：

```bash
./scripts/run_m1.sh /dev/video11 1800 NV12
```

通过标准：

```text
negotiated size:   1920x1080
negotiated fourcc: NV12
average:           接近 30 FPS
drop rate:         < 0.1%
errors:            0
timeouts:          0
```

如果驱动把请求自动调整为其他尺寸或格式，程序会明确告警；这种结果不能算作
1080p/NV12 的 M1 验收通过。

## 9. 第一帧查看

NV12 且没有额外 stride 时，可在板端或 WSL 使用 FFmpeg 检查：

```bash
ffplay \
  -f rawvideo \
  -pixel_format nv12 \
  -video_size 1920x1080 \
  logs/first-时间戳.raw
```

如果画面错位，先通过 `v4l2-ctl --all` 检查 `bytesperline`、多平面布局和实际
协商尺寸。原始 dump 保存的是驱动布局，可能包含 stride padding。

## 10. M1 交付证据

保留以下文件：

- `m1-probe.log`；
- 60 秒短测 `.log` 与 `.csv`；
- 30 分钟验收 `.log` 与 `.csv`；
- 第一帧 `.raw`；
- 开发板型号、镜像版本、摄像头型号和连接接口记录。
