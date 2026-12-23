# MindVision 相机复测（2026-10-21）

## 大恒卸载范围

已按用户要求删除 `third_party/galaxy_camera_ros2`、`camera_test/daheng/sdk`、`camera_test/daheng/build`、`/tmp/daheng_humble_test`、`/tmp/daheng_sdk`、SDK ZIP 和网页缓存；删除之前诊断创建且已为空的 `/etc/Galaxy/cfg`、`/etc/Galaxy`。大恒历史测试源码和日志保留在 `camera_test/daheng/`，其 README 已标记驱动/SDK 卸载。未对系统库、udev、启动参数或 USB 内存上限做修改。

## 环境与软件

- Ubuntu 22.04.5 / aarch64，ROS 2 Humble，NanoPi M6 V2。
- 驱动：`vendor/ros2_mindvision_camera`，提交 `7c0aab2e72662ea66b9c41dac91a6d82cb04a127`；上游源码未修改。
- SDK：该仓库自带 `mvsdk/lib/arm64/libMVSDK.so`。
- 相机：MV-SUA133GC / SUA133GC，SN `041062620116`。
- SDK 最大分辨率、当前分辨率：1280×1024；预设 0，High 档位（索引 2）。
- `camera_params.yaml` 为 ROS 测试参数来源：手动曝光 2000 us，关闭翻转，默认 Reliable 发布 QoS；其余使用当前 SDK 读回值。节点日志记录模拟增益 64、RGB 增益均 100、Gamma/Saturation 均 100。
- 真实标定未提供，使用空 URL 暴露缺失状态，不使用其他相机的标定数据。原始 SDK 加载的曝光约 99996.9 us，测试运行期间显式设为 2000 us，不保存相机配置。

## 观察与对照

| 条件 | 结果 | 证据 |
|---|---|---|
| Release 构建 | `1 package finished`，退出码 0 | `log/latest_build/` |
| 原 USB 3.0 口，5 Gb/s，ROS | SDK 初始化成功，采集连续超时 -12 后退出；随后启动的 60 s 测量器收到 0 条消息，不能据此否定启动早期曾短暂发布 | `results/driver.log`、`results/full_resolution_60s.txt` |
| 上述失败后纯 SDK 枚举 | -16：未发现设备 | `results/sdk_stream.txt` |
| 同口重新插拔，纯 SDK，1280×1024、High、2000 us，10 s | 625 完整帧，随后 6 次超时；SDK 丢帧计数 0；首末成功帧间约 138.69 FPS，**不代表持续帧率** | `results/sdk_stream_after_replug.txt` |
| 同次 ioctl 跟踪 | 成功提交 USB 请求，无提交失败或 ENOMEM；触发模式 0（连续） | `results/sdk_ioctl.log` |
| 用户换到另一个物理端口，同相机同线缆，实际为 USB 2.0 / 480 Mb/s，纯 SDK，10 s | 291 完整帧，约 29.4755 FPS，超时/错误/SDK 丢帧均 0 | `results/sdk_stream_other_port.txt` |

用户询问原端口是否烧坏：当前证据**不能确认**。原口能以 5 Gb/s 枚举、读写参数并短暂传回完整图像，不能视为完全失效；但不能排除供电、接触和高速信号路径异常。内核未发现过流或欠压记录，此板是否具备相应检测能力未核实，所以缺少日志不能证明电气正常。

换口同时改变 USB 控制器路径和连接速率，不是仅改变端口的严格对照。USB 3.0 链路、线缆的高速部分、供电、主机控制器及 SDK 兼容性仍待隔离。这里未将重插或 USB 2.0 测试当成 USB 3.0 故障修复。

## 复测

在仓库根目录、已连接正确相机且没有其他进程占用时：

```bash
source /opt/ros/humble/setup.bash
MV_TEST_DIR="$PWD/camera_test/mindvision"
colcon --log-base "$MV_TEST_DIR/log" build \
  --base-paths vendor/ros2_mindvision_camera \
  --build-base "$MV_TEST_DIR/build" --install-base "$MV_TEST_DIR/install" \
  --packages-select mindvision_camera --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$MV_TEST_DIR/install/setup.bash"
export LD_LIBRARY_PATH="$PWD/vendor/ros2_mindvision_camera/mvsdk/lib/arm64:$MV_TEST_DIR/install/mindvision_camera/lib:$LD_LIBRARY_PATH"
export ROS_LOG_DIR="$MV_TEST_DIR/log/ros"
ros2 run mindvision_camera mindvision_camera_node \
  --ros-args --params-file "$MV_TEST_DIR/camera_params.yaml"
```

另一个已加载 ROS 的终端：

```bash
MV_TEST_DIR="$PWD/camera_test/mindvision"
cmake -S "$MV_TEST_DIR/probe" -B "$MV_TEST_DIR/build/probe" -DCMAKE_BUILD_TYPE=Release
cmake --build "$MV_TEST_DIR/build/probe" -j2
"$MV_TEST_DIR/build/probe/camera_rate_probe" --ros-args -p warmup:=5.0 -p duration:=60.0 -p reliable:=true
```

纯 SDK 对照（不能与 ROS 驱动同时打开相机）：

```bash
MV_TEST_DIR="$PWD/camera_test/mindvision"
mkdir -p "$MV_TEST_DIR/bin"
g++ -O2 -Ivendor/ros2_mindvision_camera/mvsdk/include "$MV_TEST_DIR/device_probe.cpp" \
  -Lvendor/ros2_mindvision_camera/mvsdk/lib/arm64 \
  -Wl,-rpath,"$PWD/vendor/ros2_mindvision_camera/mvsdk/lib/arm64" \
  -lMVSDK -o "$MV_TEST_DIR/bin/device_probe"
timeout -k 2s 20s "$MV_TEST_DIR/bin/device_probe" stream
```

测量边界：ROS 测量器是一个 Best Effort C++ 订阅者，统计实际接收频率、数据尺寸、时间戳递增及稀疏像素指纹变化；不能证明无 DDS 丢帧。SDK `port=USB3.0` 是设备类型字符串，实际速率以 `lsusb -t` 为准。驱动时间戳来自主机 `now()`，所测消息年龄不包含曝光、传输及图像处理时间。

已保存真实图像样本 `results/sample.png`：1280×1024 RGB8，像素范围 2..255，均值约 5.91，能看到实际场景但画面较暗（本次手动曝光固定 2000 us）。这不构成颜色或几何标定验证。

## 最终 ROS 全分辨率验证结果

同一 USB 2.0 / 480 Mb/s 连接、1280×1024、High 档、手动曝光 2000 us，未修改相机驱动：

| 订阅配置 | 统计窗口 | 图像接收频率 | 结果 |
|---|---|---|---|
| Best Effort，depth 5 | 60 s（首末成功帧间 59.5567 s） | 7.82448 FPS，467 帧 | 大图像接收缺失明显，CameraInfo 在含预热窗口内收到 1945 条 |
| Reliable，depth 5 | 60 s（首末帧间 59.9809 s） | **29.7761 FPS，1787 帧** | 尺寸/数据长度/时间戳递增检查异常 0，像素指纹变化 1786 次 |

Reliable 测试的 CameraInfo 为 1786 条、29.7691 FPS，与图像频率一致；Image 编码 RGB8、step 3840、每帧 3932160 字节、frame_id 为 camera_optical_frame。

帧间隔：p50 33.52 ms，p95 47.76 ms，p99 54.77 ms，最大 66.83 ms。主机发布前时间戳到接收的消息年龄：p50 15.05 ms，p95 16.34 ms，p99 26.37 ms，最大 29.89 ms；不是曝光到显示的端到端延迟。

Root cause（测量差异）：仅改变订阅 QoS 到 Reliable 后，大图像频率从 7.82 提升到 29.78 FPS 并与配对 CameraInfo 一致，证实首轮图像接收频率偏低与 Best Effort 传输相关。尚未定位具体丢失的传输层环节，也不宣称第二轮绝对零丢帧。这个测量问题与 USB 3.0 停止出帧不是同一个故障。

Changed：仅增加测试程序的 reliable 参数和 CameraInfo 频率统计；没有修改上游驱动。Why not workaround：使用与现有发布端匹配的可靠订阅来测量真实接收行为，不过滤错误样本或放宽图像有效性要求。

Verified：驱动编译、USB 2.0 实机持续图像发布、60 s 接收帧率、图像数据有效性和样本保存。Not verified：USB 3.0 持续采集、端口电气状态、真实标定和颜色准确性。CameraInfo 为未标定状态（尺寸 0×0、fx=0），不可直接用于几何解算。

Observed unrelated issue：上游驱动首次调用 CameraImageProcess 时仅 reserve 图像 vector，尚未 resize，然后才在处理后 resize；本次未修改该实现，也未将其认定为 USB 3.0 故障根因。

## 最新 USB 3.0 复测

再次连接至 5 Gb/s 的 USB 3.0 路径，纯 SDK 最大分辨率 10 s：1884 帧、188.701 FPS、超时/错误/SDK 丢帧均 0；随后 ROS 驱动仍在约 4～5 s 后持续采集超时并退出。该结果不能作为 ROS 持续发布通过的证据。详见 [本轮记录](results/retest_usb3_01/README.md)。原始 SDK FPS 与 ROS 彩色发布 FPS 必须区分。
