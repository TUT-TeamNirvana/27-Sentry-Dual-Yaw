# 定位—导航软件接入与离线验证报告

日期：2026-12-08。工作区：`rm_nav/workspaces/z-localization`，分支 `feat/tdt-navigation`。

## 结论

已完成独立导航包、ROS 接入、统一预览入口、固定 T-DT 算法构建、全量前后端/导航离线测试、真实雷达 bag 的无先验及历史先验回放。当前终点是**带代次、朝向和有效期的诊断预览**，没有连接 SP25 串口或驱动底盘。

真实安装外参、比赛场地坐标对齐、固件导航协议仍未提供。不能将本次结果称为整车自主导航、比赛场景地图定位、稳定 50 Hz 硬实时控制或 ≤10 cm 实车到点验收。

## 构建、版本和包路径

Ubuntu 22.04.5 / aarch64 / ROS 2 Humble；Python 3.10.12，CMake 3.22.1。Eigen 3.4.0，PCL 1.12.1，yaml-cpp 0.7.0，nanoflann 1.4.2，APR 1.7.0，TBB 2021.5.0，GTSAM **4.2.2**。OSQP 1.0.0 / OsqpEigen 0.11.0 使用工作区本地依赖。详见 [versions.json](2026-12-08-integration/versions.json)。

Livox 驱动 1.2.6；SDK2 checkout `c0796f04c143143899c87a773d9f6b7136453c0b`。本轮未重新探测雷达硬件或修改网络；回放输入来自此前 MID360 真实采集记录。

运行解析路径已检查为本工作区 `install/livox_ros_driver2` 与 `install/tdt_navigation`。Z-localization HEAD `76e126328b670adc92981d9b4900cc059a6f2343`，T-DT 算法固定 `b85e90df6dda5dba9345fde92122e0e5337b8b24`，未修改上游算法文件。

可复现构建命令：

```bash
cd ~/Project/RoboMaster/rm_nav/workspaces/z-localization
CMAKE_BUILD_PARALLEL_LEVEL=2 bash src/tdt_navigation/tools/build.sh
source /opt/ros/humble/setup.bash
source install/setup.bash
```

最终该脚本构建 **6 个包成功**，用时 51.2 s（增量构建；首次本轮 Release 构建 4 min 38 s）。日志存在未使用 CMake 参数、ROS 显式消息构造器等编译警告，没有构建错误。[完整日志](2026-12-08-integration/reproducible-build.log)。已存在依赖没有重新安装或替换。

## 验证结果

| 项目 | 实际结果 | 证据 |
|---|---|---|
| 前端、后端、导航测试 | colcon 汇总 324 tests，0 errors，0 failures，0 skipped | [汇总](2026-12-08-integration/test-results.log) |
| 导航包 | 15/15 个 CTest 测试组通过，含真实节点/DDS 集成测试 | [日志](2026-12-08-integration/navigation-tests.log) |
| 独立安装消费者 | 工作区外配置、编译并运行成功，链接导出的算法与核心库 | [日志](2026-12-08-integration/installed-consumer.log) |
| 原始上传地图 | 69 个文件 SHA256 校验通过，原包未修改 | 原包 verify_package.py |
| 合成 ROS 闭环 | 15 项场景全部通过，旋转云台模型内到点误差 0.01438 m | [报告](2026-12-08-integration/offline-ros/report.json) |
| 真实短 bag，无先验 | 80 帧、1530 个前端预测、1528 个地图里程计；80 组可信 Frame/TF/state 精确时间关联 | [报告](2026-12-08-integration/replay-mapping/report.json) |
| 真实场景 bag，历史先验 | 1004 帧、12681 个预测、12540 个地图里程计；659 组可信精确关联；正常状态和先验配准修正实际出现 | [报告](2026-12-08-integration/replay-prior/report.json) |

短 bag：帧时间戳频率约 9.9995 Hz，地图里程计约 200.012 Hz。场景 bag：提交帧约 15.746 Hz，地图里程计约 200.011 Hz；前端提交频率不要求等于原始雷达包频率。两次观察均未发现输出时间回退或非法位姿/四元数。短 bag 按 0.5 倍速回放，场景 bag 按 1 倍速；这里是传感器时间戳频率，不是未经区分的墙钟接收速率。

场景先验包 `pcd/runtime_zlio` 是同一历史采集环境的地图。其通过不证明上传 RMUL2027 CAD 图与实物/雷达 map 已对齐，也不证明独立环境泛化或绝对定位精度。没有修改后端状态判定来强制 NORMAL。

合成闭环实际运行真实 YAstar + OSQPCorridor 和导航可执行文件，没有 Mock 核心规划。覆盖：无目标就绪、开始运动、云台旋转模型到点、到点保持、换目标、点云/状态断流、前端进程换代、LOST/恢复、地图跳变版本、取消、占用目标、NaN 目标。输入为独立夹具；**模型位置误差不是外部测量的实车误差**。

前后端完整套件通过后，最终只修改导航包并复验其 15 组测试；最终汇总来自这些最新结果。保留的 `system-tests-before-last-navigation-guard.log` 是最后一处导航保护修复前的原始全量运行记录，其中失败已由后续导航日志消除，并非最终通过日志。

## 时序与性能边界

旧全图膨胀：5 次约 796.5–798.1 ms。先改成等价形态学核后约 7 ms；最终采用一格方形腐蚀 + 精确距离变换，5 次测量为 7.08、4.92、5.37、4.63、8.01 ms。[日志](2026-12-08-integration/inflation-benchmark.log)、[测量源码](2026-12-08-integration/map_benchmark.cpp)。

新旧算法逐格参考比较覆盖多种半径和开方边界值，保留“栅格方形覆盖”的原保守判据；不是缩小机器人尺寸或降低输入频率。

最终合成运行记录 224 条指令，序列无缺口：周期中位数 19.99 ms、p95 22.89 ms、p99 30.12 ms、最大 31.83 ms。[指标](2026-12-08-integration/offline-metrics.json)、[完整命令](2026-12-08-integration/offline-ros/commands.jsonl)。这些是短时软件运行证据；不是 30 分钟温升/视觉并载或硬实时证明。控制周期配置为 20 ms，不能据此声称每次都在 20 ms 内完成。

OSQP 的本地构建提示未启用 PROFILING，不能用 setTL 声称硬中断。结果完成后检查预算，超时不执行；工作器析构可能等待正在求解的任务，最坏退出时间尚未证明。

## 修改与直接原因

主要新增/完善均在 `src/tdt_navigation`：

- `src/io/runtime_inputs.cpp`：使用前端进程/epoch 和相同时间戳的帧、后端状态、map→odom 变换完成提交；新状态/变换未配齐时撤销信任，包含同时间戳但内容变化的变换。
- `src/core/reference_point.cpp`：利用 IMU→轴心的已知外参补偿位置与速度；本机实测值仍为空，不套用作者外参。
- `src/io/map_loader.cpp`、`tools/import_map.py`、`maps/rmul_2027`：严格二值地图和坐标读取，独立转换上传 PGM 的 254 自由像素，原图不动，未知按占用，保留哈希。
- `src/core/obstacles.cpp`：保留同一 voxel 内命中的范围；只有实例/epoch 变化才清空 odom 证据，地图修正重投影；无真实逐点起点不清除。
- `src/core/grid_map.cpp`：修复线段终点格线交点的遍历越界；等价距离变换减少膨胀耗时。
- `src/core/planner.cpp`：连续路径审查；区分同格有效零边路径与真正搜索失败，同格不同连续端点仍交给 OSQPCorridor。
- `src/core/tracker.cpp`：恢复时从实测速度开始；前视连线和候选速度的停止路径必须通过当前图检查。
- `src/core/supervisor.cpp`：规划请求身份防止故障前旧结果复活；换轨使用新轨迹自身的初始段；当前分支复核，不连回旧起点。
- `src/app/navigation_node.cpp`、`src/io/command.cpp`、`launch/navigation.launch.py`：有界规划工作器、ROS 组装、统一配置核验和原子 JSON 诊断输出。
- `tools/offline_validation.py`、`replay_validation.py`、测试与文档：可复现验证，不启动真实驱动或串口。

原工程唯一新增的修改是 **测试文件** `src/frontend/test/integration/initialization_test.cpp`。原测试对 `difference(x,y).norm()` 要求严格零，实际发现 `difference(x,x)` 自身也为 1.38882e-41；旋转、位置、速度和两组偏置逐项完全一致。现直接逐项严格相等检查，不修改业务算法、不放宽精度阈值、不删除“不修改状态”的验收要求。[原失败与自差证明](2026-12-08-integration/upstream-no-mutation-proof.log)、[通过证据](2026-12-08-integration/upstream-test-green.log)。

用户原有 bringup/Livox launch 改动、设备配置与历史 evidence 保留。没有自动 commit、push，未改 SP25/chenjun 或固件。

## 根因与验证

| Root cause / Why it failed | Fix / Why not workaround | Verification |
|---|---|---|
| 同格内后续点覆盖旧点，单条射线可能误删整格 | 保留命中范围，完整覆盖才清除 | SameVoxelMustRetainBothHitsUntilBothObservedFree |
| map 修正代次被误当 odom 重置，遮挡障碍消失 | 仅实例/epoch 重置清证据，frame_revision 仅换代与重投影 | MapCorrectionRetainsOccludedOdomEvidence |
| 去畸变终点不携带实际测量原点，假 IMU 射线可误清 | 仅具有真实起点的射线可清除；实际前端无此数据时保留 | UnmeasuredRayOriginCannotClearOccupiedEvidence |
| 新状态和旧 TF 混用 | 未提交的时间/版本/矩阵变化撤销可信性 | PendingNewTransform… / SameStampChangedTransform… |
| 故障恢复沿用旧速度 | 清空跟踪历史，从当前测量重新初始化 | FaultRecoveryStartsFromMeasuredVelocity |
| 仅审核几何路径，前视切角未审查 | 候选连线及停止路径在当前硬图上逐段检查 | UncertifiedCornerChordMustStop |
| 故障前工作器结果可复活 | 请求身份与当前会话/目标共同匹配 | CompletionBeforeFaultCannotResurrect |
| 线段端点浮点格线导致跨过终点 | 到达端点所在格后不再跨越该轴 | NearVerticalSegmentEndingOnGridCorner… |
| 单点搜索结果同时表示无路与同格 | 只接受同一自由格的零边图路径，连续端点继续优化 | ContinuousEndpointsInSameFreeCellStillReachOptimizer |

上述审查问题均先复现失败再修复；[审查回归红灯记录](2026-12-08-integration/review-regressions-red.log)。所有新核心测试最后在全绿测试组中复验。

## 可直接执行的验证

```bash
# 工作区中，source /opt/ros/humble/setup.bash 和 install/setup.bash 后：
export ROS_DOMAIN_ID=90 ROS_LOCALHOST_ONLY=1
colcon test --executor sequential --packages-select frontend backend tdt_navigation \
  --event-handlers console_direct+
colcon test-result --test-result-base build --verbose

# 自动完整合成闭环，不需要手动发送目标：
ros2 run tdt_navigation offline_validation.py --domain 86 \
  --output evidence/navigation_offline_new

# 手动预览入口，不启动真实驱动/定位：
export ROS_DOMAIN_ID=86
ros2 launch tdt_navigation navigation.launch.py \
  site_file:="$(ros2 pkg prefix tdt_navigation)/share/tdt_navigation/config/offline_site.yaml"

# 单独重放真实输入，通过已有前后端：
ros2 run tdt_navigation replay_validation.py evidence/mid360_live_20261107 \
  --backend-config config/nanopi_mapping.yaml --domain 87 \
  --output evidence/localization_replay_new
```

本机设备启动、建图保存与录包仍沿用原工程。若录制这次预览链，可在原录包列表增加 `/navigation/goal /navigation/path /navigation/status /navigation/command_preview`；该预览链不是 MCU 执行证据。

## 配置与决策记录（含代价）

1. 新接入包及其内部接口由用户继续实现的指令授权；原定位/自瞄/固件接口不扩展。代价：硬件链仍需后续协议确认。
2. 在现有 `feat/tdt-navigation` 新包内隔离实现，保留原用户修改，不提交/推送。代价：需要用户之后决定版本集成。
3. 原 T-DT checkout 留在 814d5ce，另用未修改的 b85e90d 固定 checkout。代价：保留两个 checkout 占用空间。
4. 未知部署量为 null，合成数据不作为校准。代价：真实部署入口当前拒绝缺项。
5. YAstar 无路的实际返回是起点单点，修正最初原库测试的空向量假设；集成层另外拒绝无路并处理同格。代价：必须靠外层连续路径审查而非只看向量非空。
6. 用户恢复任务后完成新包内部软件与预览，不改既有接口或杜撰串口报文。代价：当前不能控制底盘。
7. 上传图仅作规划投影，保留原包并生成独立二值副本；恒等对齐仅用于夹具。代价：真实场地仍需测量对齐和有效三维定位图。
8. 缺逐点测量起点，运行时不清除旧障碍。代价：动态物体可能留下保守禁行区域；证据容量耗尽明确使地图失效，而非静默释放空间。
9. 保留工作器软预算限制，不引入未经要求的进程看门狗。代价：求解/退出最坏时间、视觉并载与硬实时未认证。

独立审查未判定的实车精度、实际点云负载回调时延、视觉并载和场地避障均接受为未验收项；不能由本次合成结果替代。无额外 Minor 美化修改。

## 尚未验收

- 实测 IMU→云台轴旋转和杆臂、LiDAR→IMU 外参、障碍高度/自滤范围、误差预算。
- 雷达地图与 RMUL 二维图的锚点及变换；上传包不含比赛场景实测三维先验图。
- 实际动态点云负载、盲区与最小障碍物、真实射线清除接入。
- SP25 唯一串口出口、原子速度/朝向/代次/有效期契约、MCU 时钟映射和看门狗。
- 实车方向、制动、自旋中平移、外部到点精度、长时间温升和视觉并载时序。

以上是实际缺项，不以零标定、伪造 NORMAL、扩大缓存或关闭检查补齐。
