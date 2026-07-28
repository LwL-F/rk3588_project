# RK3588 AI 视频采集、推理、编码与推流

这是从零启动项目的“里程碑 0”骨架。当前版本先在 WSL2/x86_64 上验证
C++17 多线程流水线、有界队列、背压、关闭语义、吞吐量和端到端延迟；下一步再把
四个 mock 阶段逐一替换为 RK3588 板端实现。

## 1. 正确的开发边界

```text
Windows 11
└─ WSL2 / Ubuntu 24.04（编辑、单测、模型转换、交叉编译）
   └─ SSH / rsync
      └─ RK3588 ARM Linux（MIPI、V4L2、DMA-BUF、RGA、RKNN、MPP 真机运行）
```

WSL2 没有 RK3588 的 RGA、NPU、MPP 设备，也不能替代板端 MIPI 摄像头驱动。
因此 WSL 只负责开发与构建，硬件链路必须在板端验证。

## 2. 安装 WSL2

当前电脑尚未安装 WSL。请在“管理员 PowerShell”执行：

```powershell
wsl --install -d Ubuntu-24.04
```

完成后重启 Windows，首次打开 Ubuntu 时创建 Linux 用户名与密码，然后检查：

```powershell
wsl --status
wsl --list --verbose
```

Ubuntu 对应行的 `VERSION` 必须为 `2`。如果下载卡住，可使用：

```powershell
wsl --install --web-download -d Ubuntu-24.04
```

## 3. 把工程放进 WSL 文件系统

不要长期在 `/mnt/c` 下编译 Linux 工程。首次进入 Ubuntu 后执行：

```bash
mkdir -p ~/src
cp -a /mnt/c/Users/Administrator/Documents/Codex/2026-07-28/wo/outputs/rk3588-ai-video-starter ~/src/
cd ~/src/rk3588-ai-video-starter
chmod +x scripts/*.sh
./scripts/bootstrap_wsl.sh
```

## 4. 第一次构建与验收

```bash
cd ~/src/rk3588-ai-video-starter
./scripts/build_host.sh
```

通过标准：

- `queue_test` 通过；
- `captured / preprocessed / inferred / emitted` 都是 120；
- 吞吐量约为 30 FPS；
- 程序正常退出，无卡死。

当前各阶段为：

| 线程 | 当前实现 | 板端目标 |
|---|---|---|
| capture | 30 FPS 定时生成帧描述符 | V4L2 MMAP，随后升级为 DMABUF |
| preprocess | 2 ms mock | RGA：NV12 1920×1080 → RGB 640×640 letterbox |
| inference | 10 ms mock | RKNN Runtime：YOLOv5 INT8、解码、NMS |
| sink | 4 ms mock | MPP H.264/H.265 编码 + TCP/RTSP |

## 5. 交叉编译检查

先验证生成的文件确实是 AArch64：

```bash
./scripts/build_aarch64.sh
```

注意：最终接入 RKNN/RGA/MPP 后，优先使用开发板固件或板卡厂商 SDK 自带的
sysroot、头文件、动态库和工具链，确保用户态库与板端驱动匹配。通用
`aarch64-linux-gnu-*` 只适合当前纯 C++ 骨架。

## 6. 在 RK3588 上建立基线

需要提前知道开发板 IP、用户名和 Linux 固件来源。先在板端安装 `v4l-utils`，
把 `scripts/check_board.sh` 复制到板上运行：

```bash
chmod +x check_board.sh
./check_board.sh | tee board-capabilities.log
```

再检查摄像头格式：

```bash
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --all
v4l2-ctl -d /dev/video0 --list-formats-ext
```

不要默认 `/dev/video0` 就是目标 MIPI 节点；以媒体拓扑和实际输出格式为准。

## 7. 后续里程碑

### M1：V4L2 采集

- 单路 1920×1080、30 FPS、NV12；
- 先用 MMAP 跑稳，再导出/导入 DMABUF；
- 连续运行 30 分钟，统计帧号、时间戳、丢帧率；
- 验收目标：丢帧率低于 0.1%。

M1 的可执行程序、探测脚本和逐条板端命令已经加入工程，参见：
[`docs/M1_V4L2_CN.md`](docs/M1_V4L2_CN.md)。

### M2：YOLOv5 基线

- 先用官方 RKNN Model Zoo 的 YOLOv5 示例跑通；
- 固定 Toolkit、Runtime、NPU 驱动版本并记录；
- ONNX 输出与 RKNN 输出做逐图对比；
- 再接 INT8 校准集、统一 letterbox/归一化/输出解码/NMS。

### M3：RGA 与零拷贝

- NV12 → RGB、缩放和 letterbox 合并为一次 RGA 路径；
- DMA-BUF FD 贯穿采集、RGA、RKNN/编码；
- 每一跳明确 fd 所有权、cache flush/invalidate 与 stride；
- 先保证正确，再测 2.6 ms 的性能目标。

### M4：MPP 编码与 TCP 推流

- 先落盘 H.264/H.265 码流并用 `ffprobe` 验证；
- 再实现带长度头、时间戳和帧序号的 TCP 协议；
- 最后做断线重连、慢客户端丢帧策略和统计信息。

### M5：整链路优化

- 有界队列容量从 3–4 帧起步；
- 采集线程绝不等待网络；
- 分别统计采集、RGA、RKNN、NMS、MPP、发送耗时的 P50/P95/P99；
- 用 `perf`、RKNN benchmark 和厂商工具定位瓶颈；
- 最终验收 1080p/30 FPS、稳定性、延迟和丢帧率。

## 8. 建议的仓库演进结构

```text
include/avpipe/       公共帧描述与有界队列
src/capture/          V4L2 + DMABUF
src/preprocess/       RGA + letterbox
src/inference/        RKNN + YOLOv5 decode/NMS
src/codec/            MPP H.264/H.265
src/transport/        TCP/RTSP
tests/                单元测试和离线回放
cmake/toolchains/     WSL 交叉编译配置
scripts/              环境、构建、部署、板端检查
models/               只放说明/哈希，不提交大模型
```

## 9. 版本与调试原则

- RKNN Toolkit、板端 `librknnrt.so`、NPU 驱动需要形成兼容组合；
- RGA 用户态库要匹配板端驱动；先读取驱动版本；
- 先复现官方 YOLOv5 C/C++ demo，再把代码搬进主工程；
- 原始 ONNX、量化后的 RKNN、校准集清单和预处理参数都要带版本与 SHA256；
- 性能数字必须注明输入尺寸、模型、量化方式、NPU core、频率和采样时长。

## 10. 官方资料入口

- WSL 安装：https://learn.microsoft.com/windows/wsl/install
- RKNN Toolkit2：https://github.com/airockchip/rknn-toolkit2
- RKNN Model Zoo：https://github.com/airockchip/rknn_model_zoo
- YOLOv5 RKNN 示例：https://github.com/airockchip/rknn_model_zoo/tree/main/examples/yolov5
- RGA 用户态库：https://github.com/airockchip/librga
- Rockchip MPP：https://github.com/rockchip-linux/mpp
