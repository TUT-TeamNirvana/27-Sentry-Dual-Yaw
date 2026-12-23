# 哨兵导航上位机开发交接

2026-12-21 · RK3588 / aarch64 · ROS 2 Humble · 适用范围为 MID360 定位、导航、SP25 串口转发和电控联调

**当前联调进度（2026-12-21 更新）**　电控 `super-cap-mix` 已克隆至 `mpc-world-yaw-control`，提交 `98aa453`（含 `71ea039` USB 帧尾收包计时与大 Yaw 机械零点实测标定）。板上已确认烧录该版本且已关闭执行器隔离；低速串口台架脉冲已通过 `+X` 正前、`+Y` 正左、大 Yaw 逆时针约 `100°` 坐标变换、撤销停转与 `100 ms` 硬断流自动停转。上位机仍默认 `preview` 且两端 `navigation_socket` 为空。完整定位+地图闭环、视觉并载与实车高速制动距离仍未验收。

**契约已区分新旧固件。** 合法配对仅限 `NV1` ↔ `host_unix_ns`（旧主机 Unix 对时固件）与 `NV1_RX_TTL` ↔ `mcu_rx_mono_us`（`71ea039`+ USB 帧尾收包计时固件）。禁止混配或跳过审核。不要用填写未实测配置或关闭校验来通过检查。

## 1. 先交齐工作区

下文从包含以下三个目录的 RoboMaster 根目录开始。每个新终端先执行这段 Bash。

```bash
ROOT="$PWD"
W="$ROOT/rm_nav/workspaces/z-localization"
N="$W/src/tdt_navigation"
V="$ROOT/rm_vision/sp_vision_25"
M="$ROOT/mpc-world-yaw-control"
git -C "$W" status --short --branch
git -C "$V" status --short --branch
git -C "$M" status --short --branch
```

| 路径 | 交接时看到的内容 | 新机器要核对 |
|---|---|---|
| W | feat/tdt-navigation，HEAD 76e1263 | 整个 N 当前显示为未跟踪目录。保留 N、工作区 config 和驱动、bringup 等本地差异 |
| V | feat/rm-detector，HEAD 6a20210 | 保留 io/gimbal/gimbal.cpp、gimbal.hpp、nv1.h、configs/rk3588_sentry.yaml、tests/run_nv1.sh、tests/nv1_pty.cpp、docs 和 examples/nv1。视觉另有相机和规划修改，按工作区差异分别核对 |
| M | super-cap-mix，HEAD 98aa453（独立克隆） | 保留旧副本 `mpc-world-yaw-control-super-cap-mix` 作历史对照；`71ea039` 已切为 USB 帧尾收包计时 |

**只拉上述 HEAD 会漏掉本机代码。** 移交工作区前用 `git status --short -uall` 核对未跟踪文件。普通 git diff 不含这些文件。保留 rm_nav/third_party 下的 T-DT 固定版本、GTSAM、OSQP 和 OsqpEigen 依赖或其可复现的构建来源。迁机后重新构建，旧 install 含绝对路径软链接。

## 2. 不接硬件复现

以下命令针对已有依赖和构建目录的开发机，均无需启动视觉服务、打开 /dev/gimbal 或接入雷达。使用空闲的本机 ROS 域。每组检查通过后再继续。

### 2.1 核实配置和安装来源

```bash
cd "$W"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=90
ros2 pkg prefix tdt_navigation
grep -E '^(output|navigation_socket):' "$N/config/runtime.yaml"
grep -E '^(com_port|com_baudrate|navigation_socket):' "$V/configs/rk3588_sentry.yaml"
python3 "$N/tools/site_config.py" "$N/config/site.yaml"
```

包前缀应来自 W/install。交接日实查现场配置返回 **退出码 2、19 项未就绪**。这一步单独运行，预期会拦截真实部署。即使 output 为 preview，默认 site.yaml 也会走 deployment 审核。使用下面的离线夹具验证算法，不要把模拟值写回现场配置。

### 2.2 导航回归与离线闭环

```bash
cd "$W"
cmake --build build/tdt_navigation --target navigation_node -j2 &&
  ctest --test-dir build/tdt_navigation --output-on-failure
OUT="$(mktemp -d)"
echo "$OUT"
ros2 run tdt_navigation offline_validation.py --domain 86 --output "$OUT" &&
  cat "$OUT/report.json"
```

全新导航工作区先按 [导航 README](../README.md) 准备依赖，在 W 执行 `CMAKE_BUILD_PARALLEL_LEVEL=2 bash src/tdt_navigation/tools/build.sh`，再加载 install。脚本会构建驱动、定位与导航。离线验证用 offline_site.yaml、合成定位和真实导航节点。检查 report.json 中 passed 和各项 checks，失败先看 node.log，再按 commands.jsonl 中的 sequence、state、valid 和 epoch 定位。合成轨迹不能证明真实定位精度。

### 2.3 用电控 C 源码交叉验证

```bash
cd "$V"
cmake --build build/rk3588-unified --target sp_vision_rk3588 -j2 &&
  MCU_ROOT="$M" NAV_ROOT="$N" bash tests/run_nv1.sh
```

需要已配置的 RK3588 视觉构建目录。构建入口见 V/autostart.sh 和 CMakeLists.txt，测试链接其中的 io、serial、logger、CRC 与数学对象。脚本编译 M 下的 pc_usb_link.c、nv1_protocol.c、sp_vision_protocol.c 和 CRC8_CRC16.c，使用伪串口和虚拟时钟。预期末行含 `PASS SP37 + NV1/34, 72 splits`。覆盖未同步拒收、同步后解码、乱序、撤销、CRC、超时、序号回绕和会话重置。此测试不运行真实 USB 外设及底盘控制任务。

## 3. 按数据流找代码

| 环节 | 输入、处理和输出 | 优先阅读 |
|---|---|---|
| 定位 | MID360 点云和 IMU → ZLIO 前端 → 后端状态和 map 到 odom 修正。前端会话、帧和后端修正要属于同一代次 | W/src/frontend、W/src/backend、N/launch/navigation.launch.py |
| 导航 | 预测位姿投影到云台轴，地图和临时障碍 → YAstar → OSQPCorridor → 碰撞复核和跟踪 → 同一时刻的地图系速度与 yaw | N/src/app/navigation_node.cpp 的 tick、N/config/navigation.yaml |
| 本机提交 | 启用 nv1 后将地图速度旋到云台系，发送 32 字节 Unix 抽象数据报 | N/src/app/nv1_output.hpp 的 nv1Payload、Nv1Output |
| 串口 | 视觉进程独占 /dev/gimbal，921600。收到有效 SP 反馈才读取本机最新命令，检查同 UID、长度、时间与速度，附 CRC16 | V/io/gimbal/gimbal.cpp 的 forward_navigation、V/io/gimbal/nv1.h |
| 电控 | USB 混合拆包、检查时限，按相对角转到底盘系，执行授权和隔离逻辑 | M/application/communication/{pc_usb_link,nv1_protocol}.c、M/application/gimbal/double_yaw_control.c |

**配置来源**　launch 的 config_file 选择 runtime.yaml，site_file 参数优先于 runtime 中的同名路径。runtime 的 tuning_file 指向 navigation.yaml。视觉自启默认使用 V/configs/rk3588_sentry.yaml，现场用实际进程参数核对。改启动配置后重启对应进程并确认加载路径。

**诊断入口**　先看 /frontend/session、/frontend/frame、/frontend/odometry、/backend_node/localization_state 和 /tf，再看 /navigation/status、/navigation/path 和 /navigation/command_preview。目标入口为 /navigation/goal，取消入口为 /navigation/cancel。用 `ros2 topic info -v` 核对发布者及 QoS。status、path、session 和后端状态使用 transient_local，需核对消息时间和代次，避免把保留的旧状态当成实时结果。

**两个容易误判的信号**　command_preview 是深度 1 的 JSON 字符串话题，始终标记 preview_only=true，即便同时开启了 NV1。是否发串口取决于实际 output 和视觉转发。bridge_ready 在预览时可直接成立，在 NV1 模式只反映本机提交记录。两者都不能证明电控收包。NV1 没有独立 ACK。

## 4. 保持坐标和协议一致

- 参考点为底盘控制中心。倾斜安装的 MID360 随 Yaw 旋转。云台水平系采用 FLU，前为 +X、左为 +Y、上为 +Z，速度单位 m/s。ψ 是云台在地图系的偏航角，单位 rad。上位机只发送平移速度，不发送角速度。电控负责云台到车体的旋转。
- 现场 site.yaml 当前记录 IMU 到云台旋转角 [44.60, −0.29, −90.0]°，顺序为 Rz(yaw) Ry(pitch) Rx(roll)。IMU 原点指向 Yaw 轴的向量在 IMU 系为 [−0.01140, 0.06218, −0.06126] m。云台系高度偏移为零不能直接把该向量第三项清零。轴心与底盘控制中心按同心处理。−90° 来自接头朝左的推断，仍须直线实测。
- 手算检查如下。ψ 为 +π/2，地图速度 (+1, 0) 应转成云台速度 (0, −1)。若方向异常，先核对安装偏航和电控大 Yaw 相对角正负。

```text
vx_gimbal =  cos(ψ) * vx_map + sin(ψ) * vy_map
vy_gimbal = -sin(ψ) * vx_map + cos(ψ) * vy_map
```

串口沿用 SP 下行 37 B、上行 43 B。独立 NV1 帧为 34 B，小端，偏移如下。旧 A6 格式不适用。

| 字节 | 内容 |
|---|---|
| 0–3 | 0x4E 0x56、版本 1、valid |
| 4–7 | uint32 序号，允许跳号与自然回绕 |
| 8–15、16–23 | uint64 生成和截止时刻，主机 Unix ns |
| 24–27、28–31 | float32 vx、vy，模长上限 1 m/s |
| 32–33 | 视觉端对前 32 字节计算的 CRC16 |

控制周期 20 ms，当前有效期 100 ms。视觉每个有效反馈最多转发一条，串口不保证 50 Hz。valid=0 撤销时保留序号和生成时间，速度及截止时间为零。反馈中断时撤销也可能发不出去，电控必须独立超时。详细向量见 V/docs/mcu-navigation-handoff.md。

## 5. 下一位开发者的工作顺序

1. **契约配对与时限边界。** 旧固件使用 `NV1` + `host_unix_ns`（按主机 Unix 时间 `stamp ≤ host_now < expires` 判定）；`71ea039`+ 固件使用 `NV1_RX_TTL` + `mcu_rx_mono_us`（按 USB 帧尾接收微秒时间 + `expires_ns - stamp_ns` 判定 TTL，不依赖主机 Unix 对时）。
2. **收包计时已知风险与保留约束。** 若发送前已耗时 30 ms，原规则剩 70 ms，收包重新计 100 ms 可能让总寿命达到 130 ms。上位机保留 `gimbal.cpp` 发送前过期/未来时间检查与 `timing.host_lidar_time_verified`，并在 `tools/site_config.py`、`tools/runtime_config.py`、`src/app/navigation_node.cpp` 强制校验上述配对。上位机重启会重新计序号，仍须确认清除旧数据、隔离并重置会话（USB 断开重连在 `71ea039`+ 会自动调用 `PcUsbResetNavSession`）。
3. **独立完成定位与现场配置。** 禁止底盘输出，测静止漂移、直线距离和方向、正反转轴心位移、回起点误差、重启重定位。记录数据时间、参考测量和误差。现场审核仍缺障碍高度与自滤波、启动位姿、时间验证、误差预算、协议确认、视觉并载预算、地图与三个非共线锚点。另核对 alignment。二维 CAD 通行图与三维定位先验图用途不同，不能用模拟恒等变换替代场地对齐。
4. **实车台架与闭环联调。** 已通过低速串口台架脉冲验证（`+X`、`+Y`、大 Yaw 逆时针约 `100°` 方向、撤销停转、100 ms 硬断流自动停转）。进入完整导航节点联调前仍需补齐现场 `site.yaml` 审核项，配置匹配的 `firmware_navigation_contract` / `mcu_clock_mapping`（当前板上 `98aa453` 为 `NV1_RX_TTL` + `mcu_rx_mono_us`）及相同非空 `navigation_socket`。先启动视觉并确认有效 SP 反馈，再以 `nv1` 输出启动导航。视觉重启后重启导航以重建连接。核对电控收包计数、序号、拒绝原因、`nav_valid`、`nv1_authorized`、`nv1_active`、两坐标系速度与人工接管。
5. **回退与交付。** 退出联调先确认电控撤销导航，再恢复 `output` 为 `preview` 并清空两端 `navigation_socket`，重启对应进程。记录双方源码版本、板上版本、配置、测试日志和实测时延。实车高速运动与制动距离另行验收，不能用离线或低速台架结果推算安全停车距离。

## 6. 常见故障从哪里看

| 现象 | 第一项检查 |
|---|---|
| 启动报 unresolved deployment inputs | 保留错误明细。离线测试选 offline_site.yaml，真实部署补实测项 |
| 无有效预览 | 查看 status 原因、会话和 epoch、TF 时间、目标和地图版本，确认定位数据未断流 |
| 本机提交失败 | 查看视觉是否先启动、同 UID、套接字名、重复发布进程和视觉重启记录 |
| 有 SP 无 NV | 核对实际 output、有效 SP 上行以及视觉日志中的 overload、expired、future、short serial write |
| 电控有收包但拒绝 | 查 CRC、时钟同步、过期、序号和会话。未同步时撤销能通过，不能由此推断有效速度也能通过 |
| 电控速度正确但未执行 | 查看遥控授权、人工平移输入、大 Yaw 就绪、链路状态和隔离宏，先保留隔离复核 |

继续阅读 [导航桥接说明](bridge-gap.md) 和 [录包与验收](bag-and-acceptance.md)。现场问题反馈时附上同一时间段的预览序号、视觉日志、电控接收计数和拒绝原因。
