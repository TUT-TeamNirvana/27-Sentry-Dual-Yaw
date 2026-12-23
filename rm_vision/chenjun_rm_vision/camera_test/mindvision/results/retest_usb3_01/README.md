# USB 3.0 再次实测（2026-10-21）

参数保持不变：MindVision SUA133GC（SN 041062620116），最大分辨率 1280×1024，High 档，连续采集，手动曝光 2000 us；驱动提交 7c0aab2e72662ea66b9c41dac91a6d82cb04a127，上游源码未修改。USB 内存上限保持 16 MB。USB 拓扑为 usb 6-1 / 5 Gb/s。未确认用户是否变更过线缆，不能对比归因于线缆变化。

Observed：纯 SDK（不做 RGB 处理和 ROS 发布）连续采集 10 秒通过：1884 帧，188.701 FPS，超时 0、错误 0、SDK 报告丢帧 0。与上一轮带 strace 的 10 秒测试不同，本轮未启用 strace；不能将两轮差异单独归因为硬件变化。

随后启动同参数 ROS 驱动，日志在 Publishing image 约 4.57 s 后首次报告 CameraGetImageBuffer 超时 -12，累计 6 次后退出；进程已正常执行 CameraUnInit。ROS 测量器采用 Reliable 订阅（depth 5），预热 5 秒、统计 60 秒，具体结果见 ros_60s.txt。若没有收到图像，不能据此断言启动阶段没有短暂出图，因为测量开始和预热均晚于驱动开始发布。

Kernel：kernel_before.txt 与 kernel_after.txt 在本轮采集期间无新增 USB 复位、断连或描述符超时日志。

Confirmed：USB 3.0 路径本轮能够传回真实最大尺寸的原始图像，10 秒短时原始采集通过；ROS 持续采集仍失败。188.701 FPS 是原始 SDK 取帧频率，不是 ROS 彩色图像发布帧率，不能拿它代替 ROS 测量。

Root cause：未确认。Hypothesis：纯取帧和处理/发布路径在图像处理、缓冲区持有时间、处理速率、SDK 状态或设备重新打开等方面不同，需要进一步隔离。当前证据不能确认其中任何一项，也不能确认 USB 端口烧坏或电气完全正常。

Fix：本轮未实施修复，未改变驱动、SDK、曝光、速度档、分辨率、USB 系统参数或队列。仅重复测试并保存日志。相机标定仍缺失。

ROS 60 秒测量最终输出（测量程序退出码 1）：

```text
reliable=1 count=0 width=0 height=0 step=0 bytes=0 encoding= frame_id= invalid=0 changed_samples=0 camera_info_count=0 info_size=0x0 info_fx=0
```
