# T-DT 无 UWB 定位导航 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking. 本文只规划；不因阅读本文件而启动 ROS、接管底盘、安装依赖或修改固件。

**Goal:** 在自瞄优先的 RK3588 上接入 T-DT 定位、路径搜索和轨迹优化，使用必备二维地图及可选三维先验图，支持小陀螺下的 1 m/s 上限平移、动态绕障和停稳后 ≤10 cm 的到达精度。

**Architecture:** 保留 ZLIO 与 T-DT 后端；以独立接入层把传感器状态转换为明确底盘控制点、生成一致障碍快照、调用 tdt-nav-kit 并跟踪结果。输出 map 系 vx/vy，由既有电控链路转换到车体系；定位不可信、输入失效或无路时停止平移。

**Tech Stack:** Ubuntu/ROS 2 Humble 作为上游兼容基线（设备实际版本在 G0 核对）；C++17、ament/colcon、Eigen、PCL、GTSAM 4.2.x、OSQP/OsqpEigen 固定兼容版本、rclcpp、tf2、标准 ROS 消息、gtest、launch_testing、rosbag2。

**Spec:** [T-DT 无 UWB 哨兵定位与导航设计说明](2026-12-08-tdt-navigation-design.md)。先读设计再执行，用户确认的要求优先于本文调试建议。

## Global Constraints

- 不使用 UWB；必备二维通行地图，可选三维先验定位地图，同一命令启动。
- 使用 T-DT 定位、搜索和轨迹优化算法；不以 COD/Nav2 算法替换。
- MID-360 随云台 Yaw、不随 Pitch；底盘支持小陀螺。
- 下发的是控制点 B 的 map 系 vx/vy，电控负责速度方向转换；不要求电控回传全局位姿。
- 首版最大平移速度暂定 1 m/s，按向量模长约束；停稳后外部测量目标误差 ≤0.10 m。
- 接收外部目标，自动绕行；无路停车并重试；不包含比赛策略或自瞄改造。
- RK3588 自瞄性能优先；不通过降低自瞄要求或关闭安全检查来达标。
- 不新增未经确认的仓库目录、不修改未经确认的主入口/接口/头文件；不覆盖现有串口出口。
- 现阶段本地仓库不可访问。下文新包文件是拟议落点，不是现有文件；确认目录与接口后才允许创建。
- 本规划不等于已授权运动试验；软件/回放先行，实车试验在具备急停、隔离和现场操作条件下另行安排。

## Review Focus

1. 云台旋转导致雷达平移/速度而底盘未动：必须测并补偿杠杆臂，测试归入 Task 2。
2. 地图图像 Y 轴、OccupancyGrid 与 T-DT 二值语义不同：转换后目标和障碍位置一致，测试归入 Task 3。
3. 搜索器和优化器使用不同障碍版本：拒绝不一致/过期结果，测试归入 Task 5。
4. map 修正、前端重启或时间回退后还在下发旧坐标速度：同代次状态/姿态/命令绑定，测试归入 Task 7。
5. 无先验图漂移、自瞄最坏负载、bag 写入峰值掩盖在平均性能里：用外部测量与尾延迟分别验收，测试归入 Task 9。

---

## 1. 文件落点与责任

### 1.1 已核对的上游文件

| 仓库/文件 | 作用 | 变更策略 |
|---|---|---|
| Z-Localization `config/lio.yaml` | 前端采样/匹配/安装配置 | 保留作者模板；用场地配置覆盖，不直接覆盖作者标定值 |
| `config/backend.yaml` | 后端模式、UWB、开局提示、输出 | 通过继承/覆盖配置，UWB 必须关闭 |
| `src/bringup/launch/bringup.launch.py` | 原定位组合入口 | 新入口包含它；不先改原入口 |
| `src/frontend/apps/node.cpp`、`apps/ros.cpp` | 前端状态、点云和速度输出 | 只读取/适配；非必要不修改 |
| `src/backend/apps/publisher_state.cpp`、`src/backend/src/body.cpp` | 固定刚体参考点输出 | 不把它误当动态底盘外参接口 |
| tdt-nav-kit `src/YAstar/*` | 搜索与地图 | 固定版本引入；首版不改公共头文件 |
| `src/MinimumSnapOsqp/*` | SFC/轨迹优化 | 配置严格碰撞；补齐外层结果审查 |

### 1.2 拟议集成包（先核对现有工程，复用已有实现）

若本地无合适导航包，拟在 ROS 工作区 `src/tdt_navigation/` 集成。此目录及以下子目录都需在实现前按用户 AGENTS.md 确认；本轮不创建。

| 拟议文件 | 单一职责 |
|---|---|
| `package.xml`、`CMakeLists.txt` | ROS 包与上游算法链接；算法源从固定 checkout 引入，不复制成另一套分叉 |
| `include/tdt_navigation/types.hpp` | 内部有时间和版本的值类型；不构造新串口协议 |
| `src/core/reference_point.cpp` | 刚体/动态参考点与速度杠杆臂补偿 |
| `src/core/grid_map.cpp` | 二值语义、坐标转换、硬障碍膨胀 |
| `src/core/obstacles.cpp` | 同步去畸变点云到临时层，观测清除与快照 |
| `src/core/planner.cpp` | 受控调用 T-DT 搜索、MinimumSnap、版本审查 |
| `src/core/tracker.cpp` | 沿弧长跟踪、向量限速、到达判定 |
| `src/core/supervisor.cpp` | 就绪、阻塞、故障、代次切换与运动门控 |
| `src/io/ros_inputs.cpp` | ROS/QoS/状态文本/时间/TF 接入 |
| `src/io/map_loader.cpp` | 图像和 YAML 元数据验证；调用已有库读取 |
| `src/io/command_bridge.cpp` | 对接现有通信节点的逻辑契约，不另开第二串口 |
| `src/app/navigation_node.cpp` | 精简组装、回调和规划工作器调度 |
| `config/navigation.yaml`、`config/site.yaml` | 算法建议参数和经测量场地/设备配置 |
| `launch/navigation.launch.py` | 单入口、模式解析、依赖启动 |
| `test/reference_point_test.cpp`、`grid_map_test.cpp`、`obstacles_test.cpp` | 对应纯逻辑验证 |
| `test/planner_test.cpp`、`tracker_test.cpp`、`supervisor_test.cpp` | 实际算法与调度边界验证 |
| `test/test_navigation_launch.py`、`test/test_command_bridge.py` | 启动/消息/失效的 ROS 测试 |

所有新增 core 声明使用同目录 include 对应头文件；此处列出的名称为设计接口，不冒充现有 API。若本地已有包/类型，G0 制作逐项映射后沿用，不为匹配本文文件名重构现有工程。

## 2. 内部接口契约

下列类型均在拟议 `types.hpp` 定义，使用 `Vec2=Eigen::Vector2d`，时间为同一已标定单调时间域的纳秒。外部 ROS header 时间先经 io 层校验/映射；不可混用系统时间和 MCU uptime。

| 类型 | 字段 |
|---|---|
| `Version` | `localization_epoch:uint64`、`frame_revision:uint64`、`map_revision:uint64`、`goal_revision:uint64`；frame_revision 是集成层在全局坐标发生不连续修正时递增的代次，不等于每次普通预测的序号 |
| `LocalizationSample` | `stamp_ns:int64`、`T_map_imu:Isometry3d`、`linear_imu:Vector3d`、`angular_imu:Vector3d`、`pose_trusted:bool`、`epoch/frame_revision:uint64` |
| `JointSample` | `stamp_ns:int64`、`yaw_chassis_from_gimbal:double`、`yaw_rate:double`、`valid:bool`；仅在偏移补偿需要时启用 |
| `BaseState` | `stamp_ns:int64`、`position_map:Vec2`、`velocity_map:Vec2`、`epoch/frame_revision:uint64`、`trusted:bool` |
| `MapSnapshot` | `stamp_ns:int64`、`localization_epoch/frame_revision/map_revision:uint64`、`width/height:uint32`、`resolution_m:double`、`origin_map:Vec2`、行主序 0/255 栅格；目标版本在规划开始时另行捕获 |
| `Goal` | `position_map:Vec2`、`revision:uint64`；仅接收 frame=map 的有限平面目标 |
| `PlanResult` | `version:Version`、`created_ns:int64`、`path_map:vector<Vec2>`、`success:bool`、`reason:string` |
| `MapVelocity` | `stamp_ns:int64`、`epoch/frame_revision:uint64`、`vx/vy:double`、`valid:bool` |
| `NavState` | `WAITING/READY/MOVING/BLOCKED/ARRIVED/FAULT` |

辅助参数与运行类型同样在 `types.hpp` 定义，避免后续任务自行猜接口：

| 类型 | 字段/约束 |
|---|---|
| `SiteCalibration` | `T_imu_G:Isometry3d`（IMU 到云台转轴参考系）、`p_G_B_in_B:Vector3d`（G 到 B 的位移，以 B 表达）、`coaxial:bool`、`swept_radius_m:double`、`uncertainty_margin_m:double`、`brake_decel_min_mps2:double`、`initial_T_map_G:Isometry3d`、`joint_max_age_ns:int64`；都来自 G0 实测，有限且物理量合法 |
| `MapFiles` | `image_path:string`、`metadata_path:string`、`expected_hash:string`；元数据必须有 resolution、origin、frame、inflation 状态；首版只接收与 map 轴对齐、origin yaw=0 的图，其他图先离线转换 |
| `SynchronizedCloud` | `stamp_ns:int64`、`T_map_imu:Isometry3d`、`points_imu:vector<Vector3d>`、`sensor_origin_map:Vector3d`、`epoch/frame_revision:uint64`；同一次实际观测，禁止拼接不同时刻状态 |
| `ObservationEvidence` | `observed_free_cells:vector<uint32>`、`visible_cells:vector<uint32>`、`source_stamp_ns:int64`、`valid:bool`；来自当前同步扫描的保守射线，不覆盖底图禁行 |
| `PlannerLimits` | `max_speed_mps:double=1.0`、`max_accel_mps2:double`、`work_budget_ns:int64`、`max_output_age_ns:int64`、`collision_step_m:double`；加速度由 G0 固化，collision_step≤resolution/2 |
| `TrackingLimits` | `max_speed_mps:double=1.0`、`max_accel_mps2:double`、`brake_decel_mps2:double`、`lookahead_m:double`、`kp_per_s:double`、`max_pose_age_ns:int64`、`goal_tolerance_m:double`（必须小于外测 0.10 m，扣除误差预算后填写，首次建议 0.03 m）、`arrival_speed_mps:double=0.05`、`arrival_hold_ns:int64=500000000`；平滑/前视参数通过 Task 6 固化 |
| `ArrivalHistory` | `within_limits_since_ns:optional<int64>`、`goal_revision:uint64`、`epoch/frame_revision:uint64`；任一条件失效立即清空计时 |
| `RuntimeInputs` | `base:optional<BaseState>`、`map:shared_ptr<const MapSnapshot>`、`goal:optional<Goal>`、`plan:optional<PlanResult>`、`obstacle_age_ns:int64`、`heading_ready:bool`、`communication_healthy:bool`、`cancel_requested:bool`、`configuration_valid:bool` |
| `SupervisorDecision` | `state:NavState`、`motion_allowed:bool`、`replan_requested:bool`、`reason:string`；任何关键输入错误时 motion_allowed=false |

配置错误抛出带字段名的异常并退出；运行数据错误返回不可信/失败结果并由 supervisor 归零。`JointSample.yaw_chassis_from_gimbal` 明确定义为把 G 轴旋转到 B 表达的 R_B_G 的偏航角，故 `yaw_map_B=yaw_map_G−yaw_B_G`；用 90° 实例测试符号。Clock 映射、自瞄预算属于 io/评测配置，不让纯几何函数读系统时钟。

拟议外部逻辑端点：`/navigation/goal`（PoseStamped）、`/navigation/cancel`（Trigger）、`/navigation/path`（Path）、`/navigation/cmd_vel_map`（TwistStamped，frame=map）、`/navigation/status`（DiagnosticArray）。若已有等效端点优先复用。Twist 的 angular 分量不被桥接为新的自旋指令；底盘自旋仍由既有电控管理。epoch、朝向和通信时效通过现有桥接状态通路协调；如缺失需确认最小接口扩展，不声称 TwistStamped 自带 epoch。

## 3. 阶段任务与独立验收门槛

### Task 0：G0 设备调查与可执行配置基线

**Files:** 读取上游与目标设备的现有配置/通信代码；交付拟议 `config/site.yaml` 和调查记录，未知值不填零。

**Interfaces:** 产出后续任务依赖的 `SiteCalibration`：B 参考点、刚体外参/相对角来源、扫掠半径、时间映射、制动下界、地图锚点、固件速度/朝向契约、自瞄预算及最低数据频率。

- [ ] 恢复本地 checkout 访问，读取本地 AGENTS.md、分支、remote、dirty diff，固定两上游 SHA；不拉取覆盖用户修改。
- [ ] 只读记录 RK3588 RAM、OS/ROS、CPU 拓扑、频率/温度、相机/雷达与存储路径。读取自瞄与通信节点的现有源码和协议，不要求用户重复描述可查事实。
- [ ] 取得 MID-360 安装尺寸、云台转轴/底盘中心关系、相对角和时间反馈；固化 map 轴方向、开局 B 位姿及云台初始角来源。
- [ ] 在现场授权条件下测底盘最大自旋工况、平移制动能力、整车扫掠轮廓；没有测量则相关运动验收保持未放行。
- [ ] 核对现有自瞄硬指标；没有指标时记录可重复基线，与负责人固化预算，不自行放宽。记录静止/持续跟踪/切换与热机数据。
- [ ] 确认拟议目录、ROS 端点、既有头文件和固件字段变更范围；按 AGENTS.md 获得实现前确认。
- [ ] 验收：所有关键配置有测量/源码来源；缺任一关键值程序拒绝运动。若设备缺少必要姿态信息，报告具体最小改动，不假装只发送两浮点数就可完成世界系转换。

**边界：**G0 不承诺耗时天数，不以不存在的源码路径作为已检查证据。配置记录经复核后单独提交；不提交设备凭据。

### Task 1：上游构建与纯算法基准

**Files:** 拟议 `CMakeLists.txt`、`package.xml`、`test/planner_test.cpp`；只读取固定版本 tdt-nav-kit 源码。

**Interfaces:** 形成可链接的内部 `tdt_nav_algorithms` target，包含原始 YAstar、KinodynamicAstar、MinimumSnap、SfcSquare；不运行图片 GUI 示例作为导航服务。

- [ ] 写实际算法测试：120×80 栅格、已知墙与缺口，断言返回路径所有线段位于可行区；堵死缺口后必须无解。
- [ ] 在尚未接入算法 target 时运行该测试，确认因缺少链接目标而失败；接入固定源码及依赖后运行相同测试通过。
- [ ] 验证两上游依赖兼容，不把 README 上的单机平均耗时当 RK3588 结果；对同一地图记录搜索与优化的 P50/P95/P99/最大值。
- [ ] 构建安装后用独立小消费者链接导出 target，防止只在源码树内成功。
- [ ] 验收：真实算法可构建、可独立链接、可无解退出，保留版本/编译参数/耗时；只提交本阶段集成与测试。

### Task 2：定位与控制参考点适配

**Files:** 拟议 `types.hpp`、`reference_point.cpp`、`ros_inputs.cpp`、`test/reference_point_test.cpp`；场地定位覆盖配置。复用 Z-Localization 原生话题。

**Interfaces:** `BaseState makeBaseState(const LocalizationSample&, const std::optional<JointSample>&, const SiteCalibration&)`；纯函数，不发布电机指令。

- [ ] 先写回归：B 固定、云台转一周且 IMU 存在安装偏移，输出 B 位置不动、线速度为零；数值合成误差断言 ≤1e-6 m/m·s⁻¹。
- [ ] 加入底盘转、云台稳和两者同时转的已知运动，校验位置、速度与符号；相对角缺失/过期且非同轴时必须返回不可信。
- [ ] 运行测试确认未补偿时失败，再按刚体旋转与杠杆臂速度实现；sensor 系 twist 先转 map，不直接重命名 frame_id。
- [ ] 用上游 `startup_hint` 解析无图开局锚点及有图提示，覆盖云台开局相对角不为零的情形；不把固定 body 外参冒充动态 base_link。前端进程身份/epoch、后端状态与位姿时间须关联验证；仅 latched 状态 NORMAL 不足以放行。全局不连续修正阈值由 G0 误差预算固化，触发 frame_revision 更新与停车重规划。
- [ ] 在 bag 回放检验同步去畸变点云/位姿一致、会话 epoch/pose revision 可检测；保留原生 TF 单一发布者。
- [ ] 验收：旋转测试不存在假平移，状态不可信时不输出可用 B 状态；独立提交适配层，不改 T-DT 解算核心。

### Task 3：静态二值地图与连续目标坐标

**Files:** 拟议 `grid_map.cpp`、`map_loader.cpp`、`test/grid_map_test.cpp`、场地地图元数据。

**Interfaces:** `MapSnapshot loadStaticGrid(const MapFiles&, const SiteCalibration&)`；`MapSnapshot buildHardGrid(const MapSnapshot&, double swept_radius_m, double uncertainty_margin_m)`。

- [ ] 写 3×2 非对称地图夹具，断言左上/右下障碍投到正确 map 坐标；测试 origin 非零、0.05/0.10 分辨率及行列转换。
- [ ] 断言图像 0/255 和 ROS 0/100/-1 显式转换；未知在二值规划图中不可通行，不允许语义倒置。
- [ ] 测试非法尺寸/像素数/分辨率/原点、NaN/Inf、目标在边界外和障碍中均拒绝；不悄悄 clamp 到边界。
- [ ] 实现元数据验证和唯一硬膨胀路径；测试“窄道小于车体扫掠直径被关闭”，并断言不会因二次加载重复膨胀。
- [ ] 目标保留连续 map 坐标；在 10 cm 图中测试非栅格中心目标的终点连接，不能为了便于搜索把停车目标移到格子中心。首版地图 origin yaw 非零则明确拒绝；目标不包含停车朝向要求，外部目标 orientation 不接管自旋。
- [ ] 验收：地图与场地至少三个不共线锚点对齐；静态图不完整或关键参数缺失就拒绝启动。单独提交。

### Task 4：实时障碍与版本化快照

**Files:** 拟议 `obstacles.cpp`、`test/obstacles_test.cpp`、`ros_inputs.cpp`。

**Interfaces:** `MapSnapshot updateObstacles(const MapSnapshot& static_map, const SynchronizedCloud&, const ObservationEvidence&, int64_t now_ns)`。

- [ ] 用真实处理函数输入地面、墙、车体自身、低挡板、临时车和非有限点；断言只留下需碰撞处理的点，自身过滤不清除真实外部障碍。
- [ ] 测试同一云台观测在不同 yaw 下投影到相同世界障碍；禁止用最新 TF 投影较旧点云。
- [ ] 测临时车离开且射线确认空闲时解除临时层；被遮挡/未观测时保守保留，不因 TTL 独自变自由；静态禁行区永不被清除。
- [ ] 测消息断流与时间回退，分别产生不健康状态与新版本；定位 epoch/frame_revision 改变清理旧观测缓存；同一 epoch 内正常小修正重投影 odom 占用证据。增加“障碍被遮挡、原始点云已超出短时缓存、随后发生小修正”的测试，仍须保守占用或停车，不能误清障碍。
- [ ] 实现不可变快照并记录来源时间、定位 epoch/frame_revision、map revision；相同障碍内容仅更新时间，不增加内容 revision；点云新鲜度检查先于规划放行。
- [ ] 验收：添加、保留、清除障碍均可解释其观测依据；不启动第二套里程计。单独提交。

### Task 5：T-DT 搜索、优化及发布前审查

**Files:** 拟议 `planner.cpp`、`test/planner_test.cpp`。

**Interfaces:** `PlanResult plan(const BaseState&, const Goal&, const MapSnapshot&, const PlannerLimits&)`；一个工作器独占算法实例。

- [ ] 在静态可行图中加入挡路的动态车，测试搜索、SFC 和 MinimumSnap 都绕开它；逐段复核图与输出轨迹。
- [ ] 把同一个合并硬障碍数组交给搜索/化简与优化器，显式 OSQPCorridor、严格碰撞；测试优化失败但点列非空也不执行。
- [ ] 用实际算法制造无路/超迭代等失败；对结果校验器单测额外覆盖 NaN/Inf、空结果、越界、目标/地图/epoch 不匹配。只对调度使用受控工作器，不 Mock 搜索本身声称验证算法。
- [ ] 规划期间更新目标或定位 epoch/frame_revision，旧结果即便完成也必须拒绝。仅地图内容变化时，在最新图上复核路径和当前 B 到路径的安全连接，通过后重新认证为最新版本；持续 10 Hz 观测且一次规划 >100 ms 时仍能产生可执行路线。新障碍进入轨迹或制动范围必须立即制动，不能等下一次 2 Hz 规划。检查上游互斥锁避免重入与主循环等待。
- [ ] 配置计算预算，记录真实完成时间；`setTL` 只作软预算，过期结果不得使用，不宣称能在 OSQP 内硬中断。
- [ ] 首版将 MinimumSnap 输出明确包装为几何路径，不生成伪时间/速度；必要时合并重复点并检查每条连续线段，间隔不大于半格。
- [ ] 验收：实际动态障碍进入两级规划；全部失败保持停止，未实现未经批准的直线兜底或算法替换。单独提交。

### Task 6：几何轨迹跟踪与平移停稳

**Files:** 拟议 `tracker.cpp`、`test/tracker_test.cpp`。

**Interfaces:** `MapVelocity track(const PlanResult&, const BaseState&, const TrackingLimits&, int64_t now_ns)`；`bool arrived(const Goal&, const BaseState&, const ArrivalHistory&)`。

- [ ] 测直线、折线、平滑弯道、重复点和零长度段；前视进度不倒退/跳到自交路径另一支，终点不会被不断越过。
- [ ] 断言任何输入下有效速度有限且 `hypot(vx,vy)≤1.0`；特别覆盖对角线，不能每轴 1 m/s 导致总速超限。
- [ ] 以 G0 制动数据实现到终点/障碍的减速与加减速限制；近障停止可绕过平滑器的常规缓变，但实际制动仍由已测动力学限制。
- [ ] 测换轨时从当前速度衔接；规划失效、位姿过期、NaN/Inf 均输出零/invalid，不继续旧路径。
- [ ] 测到点仍高速通过不算 ARRIVED；B 平移速度 ≤0.05 m/s、位置误差 ≤已分配的内部阈值持续 0.5 s 才通过内部判据；底盘自旋角速度不影响平移停稳判定。测试模拟定位偏差叠加后仍执行外测 ≤0.10 m 判据，不把内部阈值直接设置为 0.10 m。
- [ ] 用带真实速度/制动限制的运动模型仿真验证控制收敛，再在现场授权下从低速验证；仿真结果不替代外部定位精度验收。单独提交。

### Task 7：单入口、状态机与电控桥接

**Files:** 拟议 `supervisor.cpp`、`command_bridge.cpp`、`navigation_node.cpp`、`navigation.launch.py`、对应三个测试文件。

**Interfaces:** `SupervisorDecision step(const RuntimeInputs&, int64_t now_ns)` 返回 NavState、运动放行与重规划请求；桥接器消费 MapVelocity 和同代次地图朝向信息。

- [ ] 写启动测试：相同入口在未配置三维图时选择无先验模式，有有效图选择先验模式，坏路径/坏地图报错退出；UWB 输入不参与解算。
- [ ] 用真实上游配置解析验证 startup_hint、prior_map、loop 的有效配置，不只断言 launch 参数字符串；不无意继承作者场地坐标和外参。
- [ ] 状态测试覆盖未就绪不移动、健康有路移动、堵死停车限频重试、解除阻塞后重规划、取消与新目标打断。
- [ ] 用虚拟时钟/带超时条件等待测试定位/点云/姿态/通信陈旧、时间回退和 epoch 改变；同一 epoch 内全局修正超过设计门槛时必须增加 frame_revision 并归零，小修正则重投影障碍并原子同步朝向/速度；下一控制周期撤销异常指令，旧规划结果不能复活。
- [ ] 按已批准协议复用唯一串口出口。测试粘包、半包、CRC 错误、乱序、重复和非有限字段；MCU 看门狗需台架实证，不能用主机 mock 代替。
- [ ] 台架测试 map +X/+Y 指令在底盘 0°/90°/180°/270°及连续自旋时方向一致；同步云台 map yaw 与相对编码器基准。协议不够时停止接线工作并提交具体变更，软件可继续离线验证。
- [ ] 验收：只输出 map 系平移速度，不额外写自旋指令；坏数据归零、健康无路重试、任一过程重启不执行旧状态。单独提交。

### Task 8：bag 录制、回放及三维先验地图生产

**Files:** 复用现有 `config`/测试/文档目录补录制清单与验证记录；不改 T-DT 地图工具算法。

**Interfaces:** 输入原始 bag、版本/标定元数据；输出经过清理并与二维 map 对齐的 T-DT 完整先验地图包。

- [ ] 核对 rosbag2 存储/MCAP 插件，按设计清单录原始 Livox 点云、IMU、TF 与关键状态；保存参数/SHA，不只录 pose。
- [ ] 录短包后用 `ros2 bag info` 和实际回放验证类型、时间戳、静态 TF、逐点时间、消息数量和丢失统计。
- [ ] 按上游 README 回放建图、保存完整地图包，离线清理动态残影，生成描述子；不把单个显示 PCD 当完整先验包。
- [ ] 使用已知锚点对齐三维先验图和二维规划图；改坐标后同步配置，禁止两套独立原点。
- [ ] 相同目标/轨迹分别回放有/无先验模式，检查修正、故障、重置代次和命令失效行为；用同一数据测计算成本。
- [ ] 验收：bag 可重放、先验图可加载，诊断录制/全量录制的 CPU、磁盘、丢帧分别有记录。单独提交文档与必要工具配置。

### Task 9：RK3588 联合优化与整系统验收

**Files:** `config/navigation.yaml`、`config/site.yaml` 与验证报告；所有变更保留实验前后参数和结果。

**Interfaces:** 输出每工况 passed/failed/not-run，附软件版本、配置哈希、指标与原始记录；没有达标就不声称完成。

- [ ] 按同一自瞄场景依次测：仅自瞄 → 加前端 → 加后端 → 加障碍 → 加搜索/优化/控制 → 加录 bag，确定真正瓶颈。
- [ ] 先关可视化/冗余发布和复制，再调整线程/点密度/后台频率；每轮只改一类参数，比较定位误差、障碍检测和自瞄尾延迟。
- [ ] 对有/无三维图 × 底盘不转/自旋 × 云台稳定/扫转 × 可通行/临时堵路/完全堵死建立矩阵；动态测试覆盖机器人同尺寸测试物静止、横穿、迎面，速度分档至 1 m/s，记录相对接近速度、首次可见距离与刹停余量。3 m 建议检测范围、最低障碍高度与盲区方向限速按设计验证；未测更高速度不宣称已覆盖比赛全工况。无安全条件的组合标 not-run。
- [ ] 每种正常到达模式至少完成 10 次不同方向/距离目标；外部测量 B 点到目标距离每次 ≤0.10 m，不能只检查内部 estimated error。包含非格子中心目标。
- [ ] 连续测试时长至少 30 min，且包含不少于实际整局时长的重复往返；比较冷机和热机、自瞄追踪/切换峰值、录制峰值。测试时间为设计建议，实际更长赛程按更长覆盖。
- [ ] 校核 1 m/s 上限、50 Hz 指令目标和基于制动距离的限速；实测刹停距离及命令撤销时限。无需强行在所有道路跑满 1 m/s。
- [ ] 对每种故障记录“检测时刻→归零指令→MCU实际执行→平移停稳”时间，不用一条零速度日志证明已经停住。
- [ ] 按 G0 固化自瞄预算判定共存；若不满足先限速并保留功能完整。仍不能同时达标则报告算力缺口，独立导航设备是后续选项，不自动采购/改变部署。
- [ ] 完成一次全分支审查：检查源算法/启动/接口是否越权修改；验证通过后按用户选择集成，不自动推送、发布或运动。

## 4. 编译与测试入口

以下为集成包实现后的目标命令，本轮未运行、未声称已存在该包：

```bash
# 在已配置的 Ubuntu/ROS 2 工作区
colcon build --symlink-install --packages-up-to tdt_navigation
source install/setup.bash
colcon test --packages-select tdt_navigation --event-handlers console_direct+
colcon test-result --verbose

# 统一入口，模式从有效场地配置解析
ros2 launch tdt_navigation navigation.launch.py

# bag 自检
ros2 bag info /absolute/path/to/recording
```

C++ 核心测试通过 `ament_cmake_gtest` 注册，ROS 接入测试使用 `launch_testing`。在 T-DT 前后端修改发生时，再追加对应上游测试；不因适配包测试通过而宣称上游全部测试已通过。上位机串口 parser 若复用现有实现，应运行其原有通信测试而非复制测试后绕过真实 parser。

每阶段仅运行适用证明：配置/纯算法用单测与独立消费者，时间与故障用受控时钟，真实传感器用 bag，串口看门狗与性能用目标硬件；不在业务主干加入 `if(is_test)` 或替换被测算法来构造通过结果。

## 5. 交付与当前状态

交付应包含：固定上游版本、场地/设备配置、可复现构建与启动、二/三维地图坐标说明、电控接口契约、bag 清单、分阶段测试记录和最终共存报告。许可证按两个固定上游及依赖实际文本核对，不只依赖 README 标题。

当前已完成：需求确认、固定公开源码审查、设计与任务计划。未完成：本地 checkout 核对、新包/接口批准、实现、编译、bag 回放、台架和 RK3588 实车验收。任务完成状态以复核到的证据更新，不能把规划文件写完当作导航完成。
