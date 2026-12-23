> 2026-10-21：按用户要求已卸载大恒驱动、SDK、构建和临时下载文件。以下为历史测试记录，复测所需驱动和 SDK 已不在本机。

# 大恒相机实机测试记录（2026-10-21）

结论：GitHub 驱动已拉取，Humble / ARM64 Release 编译通过；全分辨率实机采集失败，尚未取得有效 ROS 图像帧率。不能把设备报告的允许采集帧率当成实测发布帧率，也不能将零消息解释为相机的性能上限。

## 来源和环境

- ROS 驱动：https://github.com/BreCaspian/Galaxy-Camera-ROS2
- 代码路径：`third_party/galaxy_camera_ros2`，上游源码未修改。
- 固定提交：`d684bd4a28cfead172f3ff86dccc9289f0acd4ea`，GPL-3.0-or-later。
- SDK：大恒官方 Galaxy Linux ARM64 `2.4.2507.8231`。
- 下载列表：https://en.daheng-imaging.com/list-59-1.html
- 下载文件：https://en.daheng-imaging.com/uploadfile/2026/0918/20260918014135594.zip
- ZIP SHA256：`0294a883ed4a7c5925c4a963e52c529026100fc0562468b2747d6a025783dad8`。
- SDK 解包运行库和头文件保留在本目录 `sdk/`，通过本目录 `.gitignore` 排除版本控制；未执行官方安装脚本。
- 主机：FriendlyElec NanoPi M6 V2，aarch64，Ubuntu 22.04.5，ROS 2 Humble，rclcpp 16.0.21，默认 rmw_fastrtps_cpp。
- 相机：MER-230-168U3C，序列号 `NE0190040015`。
- 初次检测为 USB 2.0 Hub / 480 Mb/s；开始采集测试前已改为 USB 3.0 直连 / 5 Gb/s。

## 测试条件和结果

设备报告 `WidthMax=1920`、`HeightMax=1200`，当前 BayerRG8 有效载荷为 2304000 字节。ROS 驱动输出格式为 BGR8，预期每帧 6912000 字节。

`full_resolution.yaml` 是本次实机测试的单一 ROS 参数来源：1920×1200，触发关闭，手动曝光 2000 us，手动增益 0 dB，帧率请求 10000 Hz。10000 是设备报告的可写参数上限，**不是实际帧率**。设备链路吞吐限制读回为 300000000 B/s；当前允许采集帧率读回 130.2 Hz。后者同样不是采集或发布实测值。

| 测试 | 实际观察 | 结论 |
|---|---|---|
| Release 构建 | `colcon build` 成功，1 package finished | Build passed |
| ROS 全分辨率，预热 5 s、统计 60 s | 1 个 Image 发布端、QoS 可兼容；图像和 CameraInfo 均收到 0 条 | 没有有效帧率结果 |
| 重新插拔后，纯 SDK 全分辨率、高请求帧率，10 s | 完整帧 0，不完整帧 6，超时 9 | 故障可在 ROS 之外复现 |
| 同线缆、同端口再次插拔，仅请求帧率改为 30 Hz，10 s | 完整帧 0，不完整帧 17，超时 7 | 不支持“仅高速负载触发”的假设 |

SDK 报告 `LeaderBlockID != TrailerBlockID`、传输长度与采集尺寸不一致、采集超时；内核反复报告 SuperSpeed USB reset，随后 `device descriptor read/8, error -110`，有时出现 `-71`。相机掉线后，纯 SDK 设备枚举为 0。

**Root cause：尚未确认。** 已定位到 SDK/USB 采集边界，早于 ROS 发布。线缆、供电、主机 USB 控制器、相机以及 SDK 兼容性尚未完成交叉验证。没有证据认定 ROS 驱动造成底层故障。

**Why it failed：** 本次 SDK 未返回完整有效帧；上游驱动只发布完整帧，因此 ROS 没有收到图像。驱动在采集超时时直接继续等待，节点仍存活，故“node started / topic exists”不能代表有图像。

**Fix：未实施修复。** 没有修改驱动、增加重连、放宽完整帧判定或降低分辨率。30 Hz 仅是隔离负载因素的对照实验，未作为 workaround 或修复。

## 复测命令

以下命令在仓库根目录执行。相机须先恢复正常 USB 枚举，且没有其他进程占用；当前已观察到设备掉线，不能把重新启动节点当作恢复证明。

```bash
source /opt/ros/humble/setup.bash
CAMERA_TEST_DIR="$PWD/camera_test/daheng"
export LIBRARY_PATH="$CAMERA_TEST_DIR/sdk/lib${LIBRARY_PATH:+:$LIBRARY_PATH}"
export LD_LIBRARY_PATH="$CAMERA_TEST_DIR/sdk/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
colcon --log-base "$CAMERA_TEST_DIR/log" build \
  --base-paths third_party/galaxy_camera_ros2 \
  --build-base "$CAMERA_TEST_DIR/build" \
  --install-base "$CAMERA_TEST_DIR/install" \
  --packages-select galaxy_camera_ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$CAMERA_TEST_DIR/install/setup.bash"
# 上游包没有导出此库路径，需显式提供。
export LD_LIBRARY_PATH="$CAMERA_TEST_DIR/install/galaxy_camera_ros2/lib:$LD_LIBRARY_PATH"
export ROS_LOG_DIR="$CAMERA_TEST_DIR/log/ros"
ros2 run galaxy_camera_ros2 galaxy_camera_node \
  --ros-args --params-file "$CAMERA_TEST_DIR/full_resolution.yaml"
```

另一个已 source ROS 环境的终端运行 C++ 测量器：

```bash
CAMERA_TEST_DIR="$PWD/camera_test/daheng"
cmake -S "$CAMERA_TEST_DIR" -B "$CAMERA_TEST_DIR/build/probe" -DCMAKE_BUILD_TYPE=Release
cmake --build "$CAMERA_TEST_DIR/build/probe" -j2
"$CAMERA_TEST_DIR/build/probe/camera_rate_probe" \
  --ros-args -p duration:=60.0 -p warmup:=5.0 -p topic:=/image_raw
```

纯 SDK 对照程序的构建和运行（会设置曝光 2000 us、请求帧率；不保存到相机用户配置）：

```bash
CAMERA_TEST_DIR="$PWD/camera_test/daheng"
g++ -O2 -I"$CAMERA_TEST_DIR/sdk/include" "$CAMERA_TEST_DIR/device_probe.cpp" \
  -L"$CAMERA_TEST_DIR/sdk/lib" -Wl,-rpath,"$CAMERA_TEST_DIR/sdk/lib" \
  -lgxiapi -o "$CAMERA_TEST_DIR/build/device_probe"
LD_LIBRARY_PATH="$CAMERA_TEST_DIR/sdk/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
  timeout -k 2s 20s "$CAMERA_TEST_DIR/build/device_probe" stream 30
```

USB 故障时进程可能阻塞在内核（D 状态），超时或 SIGKILL 也不能保证立即退出；需要断开故障设备让内核 I/O 返回。不得并发启动新的采集进程。

## 证据与限制

原始输出在 `results/`，包括 ROS 节点日志、订阅统计、SDK 对照输出、SDK 日志、内核 USB 日志和构建命令。测量器统计的是单订阅者接收帧率，不能证明无 DDS 丢帧；上游驱动使用主机 `now()` 写图像时间戳，所测消息年龄不包含曝光和采集延迟。

真实标定文件未提供，测试使用空 URL 暴露缺失状态；没有使用上游其他序列号相机的标定数据。几何标定、颜色正确性和端到端视觉算法均未验证。

测试期间临时创建了 `/etc/Galaxy/cfg/log4cplus.properties`，仅用于获取 SDK 底层日志，结束时已删除。未改 usbfs_memory_mb（始终 16）、启动配置、udev、系统服务或系统库。官方 SDK 安装脚本还会修改这些配置，本次未执行。

建议下一步：先用另一根已知正常的 USB 3.0 数据线，在同端口保持相同 SDK 和测试条件做对照；或使用另一台主机运行同一 SDK。获得完整帧以后再继续 ROS 全分辨率帧率测量。
