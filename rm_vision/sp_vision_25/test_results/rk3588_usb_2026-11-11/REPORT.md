# RK3588 四路 USB MJPEG：握手及小端点诊断记录

状态：已证实用户态小端点通路可同时接收四路 1600×1300、10 FPS。原仓库 V4L2 通路仍未实现这项能力；完整性能验收尚未完成。

本轮优先完成“握手时降低带宽，验证四路原尺寸同时上传”。客户端续测日期为 2026-11-13；设备墙钟仍报告 2026-11-11，见 environment/host-wall-resume.txt。目录沿用前次日期，统计均用单调时钟，没有调整系统时钟。

## 环境与拓扑

- 板卡 FriendlyElec NanoPi M6 V2，RK3588，ARM64，8 核，约 7.7 GiB 内存；Ubuntu 22.04.5，内核 6.1.141，OpenCV 4.5.4。
- 仓库 feat/rk3588-usb-decode，27eef6e32760eb40e1ab42b1c3c6d74b8b4567ea；原配置和 io/usbcamera 源码未修改。
- 四台 DECXIN 0bda:5856，序列号全为 YHTek，不能用序列号区分。使用端口路径 1-1.2.1/2/3/4；物理 front/left/rear/right 尚未确认。
- 四路通过集线器 1-1.2，再经过 1-1，共享 bus 1 的 EHCI USB 2.0 上行；每台协商为 480 Mbit/s。这一结论来自实际端口路径，并非同属 xHCI 的推断。
- V4L2 枚举支持 1600×1300 的 5/10/15/20/25/30/60 FPS。没有可用 JPEG 质量控制；VIDIOC_G_JPEGCOMP 也不支持。曝光、白平衡等本轮保持设备原值，原始控制清单已保存。

## 问题定位与实验方法

原 V4L2 四路在 1600×1300、10 FPS 时，只有一路启动，其余三路 STREAMON 返回 ENOSPC；内核对应 URB 提交 -28。降至 5 FPS、以及单独诊断的 1280×720、800×600、640×480、320×240 模式仍不能四路启动。640×480 的 5 FPS 请求被相机协商为 10 FPS，程序拒绝了这个不一致模式。

运行中的 V4L2 相机选择 alternate 7：3072 字节/微帧。单纯降低帧率减少平均数据量，没有减少这个预留。

直接 UVC Probe 请求 512/768/1024 字节后，相机 GET_CUR 均回复 3072，原始 26 字节回复在 handshake/port1_probe.csv。因此不能声称固件接受了较小的 Probe 值。

为验证较小端点是否实际能工作，在项目内构建了 libuvc，提交号 f1434af4b7040988de716b8b95f85d4d58c0219f，未安装系统库。在调用 uvc_stream_open_ctrl 前设置 ctrl.dwMaxPayloadTransferSize 为 768 或 512，使主机选择描述符已有的 alternate 2 或 1。Commit 读回仍为 3072，但实际较小端点持续收到完整 JPEG。源码依据：libuvc/src/stream.c 的 Commit 和 endpoint 选择流程（https://github.com/libuvc/libuvc/blob/f1434af4b7040988de716b8b95f85d4d58c0219f/src/stream.c）。

该实验通过独立 libuvc/libusb 程序采集；没有修改内核参数、USB 调度策略或永久系统配置。它尚未接入原仓库的 V4L2 采集路径。

## 实测结果

两组均运行 130 秒，排除开头 10 秒，以下为同一公共单调时钟窗口内的正式 120 秒。逐帧 JPEG 验证包括起止标记、软件实际解码和实际尺寸检查。

- 768 字节组：四路各 1200 帧，10.000 FPS；总 JPEG 净载荷 3.612666 MB/s（28.901327 Mbit/s），无无效帧。实际 alternate 2 另有采集期间的 sysfs/debugfs 快照。
- 512 字节组：实际四路均 alternate 1；结果如下。无采集回调序号跳变，不能据此证明 USB 线上完全没有错误或未交付帧。

| USB 端口 | 接收且正确解码帧数 | FPS | MB/s | Mbit/s | 字节份额 | 无效 JPEG |
|---|---:|---:|---:|---:|---:|---:|
| 1-1.2.1 | 1200 | 10.000 | 1.129200 | 9.033599 | 31.27% | 0 |
| 1-1.2.2 | 1200 | 10.000 | 0.721946 | 5.775569 | 20.00% | 0 |
| 1-1.2.3 | 1200 | 10.000 | 0.914782 | 7.318257 | 25.34% | 0 |
| 1-1.2.4 | 1200 | 10.000 | 0.844696 | 6.757567 | 23.39% | 0 |

512 组总 JPEG 净载荷 3.610624 MB/s（28.884993 Mbit/s）。帧率 Jain 公平指数 1.000000，字节率公平指数 0.973859。相同端点/帧率没有实现相同字节率，当前场景未受控，不能把差异只归因于调度。

3072、768、512 字节端点对应每路传输机会容量分别为 24.576、6.144、4.096 MB/s（每微帧 125 us）；这些是端点数据容量，包含 UVC 头的空间，并非实测 MJPEG 净载荷或完整 USB 线速。四路 512 字节容量之和为 16.384 MB/s。不能把这些数值与 480 Mbit/s 或上表净载荷混用。

当前数据证明四路至少能稳定承载本场景约 3.61 MB/s JPEG；没有测出链路最大可用净载荷容量。缩小预留后，768→512 的实际 JPEG 字节率基本未变，收益是允许四路并发启动。

## 带宽预算的边界

按 768 字节组实测总净载荷的 80%，可计算初始参考 B=2.890133 MB/s、各路 B/4=0.722533 MB/s，见 candidate_budget.json。该预算只是本场景的计算参考，尚未执行相机输出限流。每路 1 秒和 10 秒窗口包含相对这个参考预算的偏差；不能将这些数据说成硬性限流通过。

当前相机不提供 JPEG 质量控制，相同帧率时字节份额约 20%–31%。若继续实现净载荷预算，需要测量实际场景并使用相机支持的离散输出帧率；不能用主机丢帧或缩小普通缓冲冒充上传限流。这里也没有完成三种指定复杂度场景。

## CPU、内存和图像

512 字节组有 117 个正式窗口资源样本，跟踪真实 uvc_bandwidth PID。CPU 平均 145.97%，p95 159.92%；100% 代表一个 CPU 核心，8 核总量为 800%。这个数值包括四路软件 JPEG 完整性解码和采集开销，不能作为 MPP 性能结果。

RSS 正式窗口范围 96.89–106.94 MiB，存在上升，尚不能判断是否持续增长。最高采样温度 35.15°C；各核负载、频率、温度原始样本在 monitor.jsonl。没有测量设备功耗，也没有证明 30 分钟内存稳定。

早期采样曾跟踪 timeout 包装进程，后续又遇到本内核缺少 /proc/PID/task/PID/children，导致 768 组资源记录为空。修正后按 PPid 查找真实相机 PID，512 组 resource_samples 有效。早期 CPU/RSS 不用于结论；原始记录未删除。

保存的四张 JPEG 又通过原 MPP/RGA 解码实现逐张解码，实际输出 1600×1300 BGR，stride=4800。同一 JPEG 与软件 PNG 的可见像素误差如下（8 位像素尺度）：

| 端口 | 平均绝对误差 | 最大绝对误差 |
|---|---:|---:|
| 1 | 0.343274 | 11 |
| 2 | 0.257836 | 9 |
| 3 | 0.304284 | 9 |
| 4 | 0.304258 | 8 |

真实 MPP/RGA 设备访问和 ioctl 在 mpp-rga-trace.log，用户库真实路径和哈希在 environment/library_hashes.json。系统 pkg-config 报 MPP 1.3.9、librga 2.1.0；这不证明它们对应文档固定的源提交。Linux 原生构建首次因 MPP pkg-config 缺少头文件子目录失败，显式加入 /usr/include/rockchip 后链接通过。

这次是同 JPEG 图像对照；没有四路同步 software→MPP→software 性能对照，也没有物理灰阶/红蓝色块/装甲板标定场景，不能用均值证明色彩标定准确。逐路软件/MPP 的短时实时测试在 runs/，不是正式四路性能验收。

UVC 实验 CSV 的 jpeg_frame_bytes 来自 libuvc 重组帧，不是 V4L2 bytesused，也不等于线上总字节。host_callback 时间戳在回调入口，不包含此前曝光、USB 传输和等待；validation_us 是回调内完整性验证耗时，不能称为相机到控制延迟。原 V4L2 单路 bytesused/序号/单调时间戳数据另外保存在 runs/。

## 退出、恢复与当前状态

四路上传程序自身返回 0，但随后发现 libuvc 的自动驱动恢复有两路未完成（端口 2、3），内核还记录了关闭时未声明接口的警告。原因尚未完全定位；未将退出 0 当作清理通过。已用 uvc_probe --attach-driver 显式恢复并逐路验证控制/流接口驱动 active=1，日志和最终稳定路径在 restore_port*.log、restored-devices-final.txt。没有靠重启相机隐藏此问题。

恢复后原仓库 usb_capture_cli 再次四路启动：第一路协商成功，第二路 STREAMON 返回 ENOSPC，退出码 1，证明原 V4L2 路径仍未修复，见 original_cli_four_after_restore.log。原 CLI 单路 SIGINT 正常退出另有计时结果。

当前通过的是较小端点的四路原尺寸上传实验。临时通路的自动清理仍需完善；没有进行拔线/停帧故障注入，也没有完成 30 分钟稳定性、受控复杂场景、B/4 字节限流和四路 MPP 性能对照。不能将这份记录当成完整验收通过。

## 数据入口与复现

- measurement.png：512 字节组的带宽、真实进程 CPU 和 RSS 曲线，见下图。BUILD_COMMANDS.md 保存原生构建命令。
- environment/：系统、USB 拓扑、V4L2 模式/控制、用户库及权限。
- handshake/four_payload512_130s/、four_payload768_130s/：command.json、有效配置 JSON 和哈希、协商 CSV、逐帧 CSV、1/10 秒窗口、退出码、内核日志、JPEG/PNG。
- handshake/port1_probe.csv：直接 Probe 请求与设备原始回复。
- handshake/four_payload512_130s/same_jpeg_software_mpp.json：同 JPEG 图像误差。
- original_config.yaml / provenance.json：原配置副本、哈希和基线提交。
- camera_bench.cpp / pipeline_bench.cpp / instrumented/：V4L2 原始采样与逐路解码测量。instrumentation_manifest.json 保存原/插桩文件哈希。
- uvc_probe.cpp / uvc_bandwidth.cpp：本次独立 UVC 握手与端点实验程序。
- run_measured.py / summarize_handshake.py：采样与统计。原始 CSV/JSON 保留。

例如，本次正式 512 字节组实际运行命令保存在 command.json；核心命令为：

```sh
sudo -n build/camera-linux-test/uvc_bandwidth 512 130 10 1600 1300 OUTPUT_DIR 1 2 3 4
```

运行会临时接管这四路 USB 视频接口。结束后须检查驱动绑定；本次恢复的显式命令为 `sudo -n build/camera-linux-test/uvc_probe PORT --attach-driver`。该步骤是对实验状态的清理，不代表相机运行故障可以自动忽略。

![512-byte endpoint measurements](handshake/four_payload512_130s/measurement.png)
