# T-DT 定位与导航接入

[上位机开发交接与离线复测](docs/host-navigation-handoff.md)

本包接入现有 ZLIO/T-DT 定位输出，调用固定版本 YAstar 与 OSQPCorridor，默认输出**诊断预览**。部署模式可选 [NV1 云台系速度输出](docs/bridge-gap.md)，由 SP25 独占串口。场地锚点和固件验收等部署条件尚未满足。

## 数据链

`FrontendSession + FrontendFrame + backend state + map→odom TF` 同时间戳关联 → 高频前端预测投影 → IMU 到同心云台轴补偿 → 静态/临时障碍硬图 → YAstar 搜索与 OSQPCorridor 优化 → 连续碰撞复核 → 几何跟踪 → 原子预览命令。

- 前端身份、epoch、坐标修正代次、目标版本共同隔离旧结果。仅地图内容更新可在当前图上重新认证。
- 后端状态和变换未完成同版本提交时撤销可信性；不使用 `now()` 替换传感器时间。
- 规划在单个工作线程执行，一项任务和一项结果有界保存；控制回调不等待求解器。
- 速度按向量模长限制至 1 m/s；内部到达需位置与平移速度同时满足并保持。到达精度仍需实车外部测量。
- 临时占用保留在连续 odom 系，地图修正时重投影。只有前端进程/epoch 改变才清空该会话证据。
- 当前 FrontendFrame 没有逐点真实射线起点。运行时点云只增加占用，不以假定 IMU 原点清除占用；容量耗尽明确失效。核心支持具有真实逐点起点的清除证据，并有合成测试。自动清除接入需要另行确定上游数据契约。
- OSQP 当前构建未启用 PROFILING；求解结束后拒绝超预算结果，但不保证求解可硬中断或线程退出最坏时限。

上游固定版本：Z-Localization `76e126328b670adc92981d9b4900cc059a6f2343`；T-DT `b85e90df6dda5dba9345fde92122e0e5337b8b24`。原 `rm_nav/tdt-nav-kit` checkout 不变；另用 `third_party/tdt-nav-kit-b85e90d`。本地依赖 OSQP 1.0.0、OsqpEigen 0.11.0 位于 `third_party/navigation-deps`；不替换系统依赖。

## 构建与测试

在 z-localization 工作区：

```bash
CMAKE_BUILD_PARALLEL_LEVEL=2 bash src/tdt_navigation/tools/build.sh
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=90
colcon test --executor sequential --packages-select frontend backend tdt_navigation \
  --event-handlers console_direct+
colcon test-result --test-result-base build/tdt_navigation --verbose
```

`tools/build.sh` 从其自身位置确定工作区和依赖位置；不依赖某个用户名。构建驱动、接口、前端、后端、bringup 与本包。测试节点、消息类型和运行库必须来自这次 install，不能先 source 其他同名驱动工作区。

## 离线完整闭环

此命令启动真实导航可执行文件、真实 T-DT 算法和合成定位输入，自动结束进程，并保存日志与全部预览命令。使用独立 ROS 域；不会启动雷达或串口。

```bash
ros2 run tdt_navigation offline_validation.py \
  --domain 86 --output evidence/navigation_offline
```

检查包括：无目标就绪、规划运动、旋转云台模型到点及保持、新目标、点云/状态断流、前端重启、LOST、恢复、地图跳变代次、取消、占用目标与 NaN 目标。合成误差不代表真实定位误差。

如需手动启动预览入口（另一个同域终端必须提供合成消息，单独启动不会自行移动）：

```bash
export ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1
ros2 launch tdt_navigation navigation.launch.py \
  site_file:="$(ros2 pkg prefix tdt_navigation)/share/tdt_navigation/config/offline_site.yaml"
```

统一入口支持 `localization:=true driver:=true driver_config:=...`，仅在完整的 **deployment** 场地配置通过核验后可用。缺项时在创建进程前失败；offline 配置禁止启动真实驱动/定位链。三维先验图缺省选择 mapping，有完整包选择 localization；关闭 UWB，不沿用作者机体外参和强制开局坐标。实机用 `use_sim_time:=false`，回放用 `true`，驱动与 `/clock` 不允许同时启动。

## 真实 bag 回放验收

在独立域回放，不运行真实驱动。以下命令运行未改动的 ZLIO/后端，统计输出数量、频率、有限位姿、身份与同时间戳 Frame/TF/state 关联：

```bash
ros2 run tdt_navigation replay_validation.py evidence/mid360_live_20261107 \
  --backend-config config/nanopi_mapping.yaml \
  --domain 87 --output evidence/localization_replay_mapping
# 历史地图只能验证对应采集环境，不能代表新比赛场地的地图对齐：
ros2 run tdt_navigation replay_validation.py evidence/scene_20261107_164025 \
  --backend-config config/nanopi_mapping.yaml --prior pcd/runtime_zlio \
  --domain 88 --output evidence/localization_replay_prior
```

回放数据只证明记录环境下的数据链。不能给这段室内 bag 任意套上 RMUL 场地原点、虚构真实外参或发送运动目标。

## 配置与地图

优先级：launch 的 `site_file` 覆盖 → `runtime.yaml` 指定场地文件；算法参数只来自该 runtime 指定的 `navigation.yaml`。ROS 参数只指定文件与时钟，不复制一套物理参数默认值。

- `config/site.yaml`：真实部署记录，未知项保留 null；用户给出的同心、0.35 m 半径、4 m/s² 制动不是 Agent 实测。
- `config/offline_site.yaml`：独立的合成软件夹具，单位旋转/零杆臂等仅用于仿真。
- `config/runtime.yaml`：话题、时限和输出模式。
- `maps/rmul_2027/map.yaml`：上传地图的独立二值副本，512×352、0.025 m/格、origin `[-0.4,-0.4,0]`。原上传包未改动；provenance.json 记录源文件哈希，map.yaml 记录输出图像哈希。图像只翻转一次，未知空间按占用处理，车体膨胀在运行时只做一次。

此图是 CAD 通行投影，不是点云先验定位图。真实场地坐标：内场西南角 `(0,0)`，+X 东、+Y 北。与 backend map 的真实变换填在 `site.alignment`，不能把仿真恒等变换当作本车测量。

```bash
python3 src/tdt_navigation/tools/site_config.py src/tdt_navigation/config/site.yaml
```

退出码 2 列出缺项。实际部署还需地图锚点、IMU→云台轴外参、障碍高度/自滤范围、定位误差预算与下位机协议等证据。

## ROS 接口

| 接口 | 类型 | 语义 |
|---|---|---|
| `/navigation/goal` | geometry_msgs/PoseStamped | 有限 map 系 xy 目标；新目标撤销旧轨迹 |
| `/navigation/cancel` | std_srvs/Trigger | 取消目标 |
| `/navigation/path` | nav_msgs/Path | 已认证几何路径，无虚构逐点时序 |
| `/navigation/status` | std_msgs/String | 状态与原因，保留最近一条 |
| `/navigation/command_preview` | std_msgs/String（JSON） | 原子诊断消息，**不是固件报文** |

预览 JSON 含 sequence、命令生成时间与 expiry、instance_id、epoch、frame_revision、map_revision、goal_revision、map 系 vx/vy、同代次云台 map yaw、valid、state、`preview_only:true`。无效时 vx/vy 归零。NV1 直接使用原子指令进行坐标转换，JSON 仅供观测。

## 交付边界

实际命令、结果和未验收项见 [evidence/validation.md](evidence/validation.md)，决策见 [evidence/progress.md](evidence/progress.md)。

仍需：机械标定、真实场地/二维图对齐、有效比赛场景三维先验图、真实射线清除契约、NV1 云台系电控固件接入与断流验收、视觉并载尾延迟、最坏制动与实车外部精度验收。未执行运动试验、固件修改、commit 或 push。
