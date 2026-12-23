# 双 F4 双 Yaw 职责与 CAN2 协议

单工程两固件：`-DROBOT_BOARD_ROLE=CHASSIS`（下板，默认）与 `=GIMBAL`（上板）分别编译，
产物分别在 `build/Debug/`、`build/Gimbal-Debug/`。两块板 CAN2 直连。

## 10 ms 功能周期

上板（ID 3）是目标与坐标变换的唯一所有者：

1. 读取 MiniPC 目标/导航快照。
2. 读取下板大 Yaw 状态。
3. 读取本地小 Yaw 编码器。
4. 用 `DOUBLE_YAW_PC_OFFSET_X_M/Y_M` 做目标原点到小 Yaw 轴的平面偏移补偿。
5. 分配大小 Yaw 对地目标。
6. 执行小 Yaw 闭环。
7. 由 `heading_body = heading_big - relative_big` 求底盘对地航向，并将 MiniPC 的 G 系速度转换为 B 系速度。
8. 发布 B 系底盘速度和大 Yaw 对地角度；CAN2 通信任务负责实际发包。

上板还独占：灵足 EL05 Pitch（私有速度模式 + 回零状态机）、摩擦轮与拨弹盘、DT7 遥控器
（DBUS，USART3），并把遥控器数据转发给下板。

遥控器接上板。左中、左下使用摇杆手动控制。左下同时开启 USB 视觉接收监测，
RTT 每秒报告最近帧是否有效、有效帧累计数及 CRC 错误数。此时右上为小陀螺
（`CHASSIS_SPIN_WZ`，1.5 rad/s），右中为底盘跟随，右下为底盘不跟随。
Pitch 在这三个右拨杆档位都可进入原有使能流程。左上配右下使用键鼠移动，其他左上组合不接受移动输入。

下板（ID 2）只执行并反馈：

1. 接收 B 系底盘速度和大 Yaw 对地目标。
2. 执行底盘速度闭环。
3. 执行大 Yaw 位置/速度串级控制。
4. 读取裁判系统串口（USART6），把枪口热量与弹丸初速转发给上板。
5. 更新状态并发送反馈。

下板不得再次旋转 `vx/vy`，也不解析 MiniPC USB。任一命令帧超过 250 ms 未更新即失效并清零。

## CAN2 线协议

CAN2 使用 1 Mbit/s（APB1 42 MHz / 3 / 14TQ）、11 位标准数据帧、DLC=8：

`StdId = 0x400 | (type << 6) | (target_board << 3) | index`

多字节整数均为小端有符号 int16。角度比例 10000，线速度和角速度比例 1000，
热量比例 1，弹速比例 100。Byte 6 为 valid / 状态位（bit7 = `DUAL_YAW_WIRE_V2`），Byte 7 为自增序号。

| ID | 方向 | 内容 | 周期 |
|---|---|---|---|
| `0x550` | 上板→下板 | `vx_B, vy_B, wz_B, mode, valid, seq`（index 0，Byte 6 的 bit 1–2 为模式） | 10 ms |
| `0x551` | 上板→下板 | 大 Yaw 对地目标角、request、valid、seq（index 1） | 10 ms |
| `0x552` | 上板→下板 | 上板发射/云台状态：小 Yaw 角、Pitch 角、弹频、`UPPER_*` 标志（index 2） | 20 ms |
| `0x518` | 下板→上板 | 板状态、模式、seq（index 0） | 10 ms |
| `0x519` | 下板→上板 | 大 Yaw 对地角、相对底盘角、平台角速度、flags、seq（index 1） | 10 ms |
| `0x51A` | 下板→上板 | 裁判系统：枪口热量、热量上限、弹丸初速、队伍色、valid（index 2） | 20 ms |

## 发送调度

生产者（各控制任务）只发布内存快照，**CAN2 通信任务是唯一发送者**：

- 任务节拍 2 ms，按帧独立周期与相位错峰：index 0/1 每 10 ms、相位 0 ms；
  index 2 每 20 ms、相位 4 ms；上板遥控器转发每 16 ms、相位 2 ms。
- 单次节拍最多写 2 帧，为 STM32 的 3 个 CAN2 发送邮箱留余量。
- 发送失败（`HAL_BUSY` / `HAL_ERROR`）不推进该帧的槽位时间戳，下一节拍用最新快照重发，
  序号只在发送成功后自增。因此重试帧沿用同一序号，会被对端按重复帧丢弃其内容，
  只保证线上有一帧；对端状态要等下一周期 `seq+1` 才刷新。
- 硬件里排队超过 20 ms 的帧会被 `CAN2_ServiceTx()` 主动 abort（对端不在线时
  `AutoRetransmission=ENABLE` 会把邮箱长期占住），累计计数 `can2_tx_expired`，
  与 `tx/busy/err` 一起在 1 Hz 板间日志里打印。
- 上板 CAN1（EL05 Pitch 扩展帧 + GM6020 + 摩擦轮/拨弹 `0x200`）同样三邮箱；
  发送路径在邮箱满时对 ≥5 ms 的滞留帧做软回收，通信任务每 2 ms 再跑
  `CAN1_ServiceTx()` 做 20 ms 硬回收，计数 `can1_tx_expired`，与 `[lingzu]` 日志一起看。
- 任务优先级（对齐开源 C 板/HERO/RoboRTS）：
  `IMU`+`gimbal`=Realtime → `chassis`+`shoot`=High →
  板间/USB/裁判/检测/LED=Normal；上板射击周期 2 ms，配合 CAN1 软回收缓解邮箱争用。

## 超时、掉线与恢复

接收端在每次 `BoardLinkGet*` 时校验目标板号、格式、序号与 **250 ms** 时效，超时即清零输出。
序号为 8 位滚动窗口：`delta == 0` 判重复，`delta >= 128` 判乱序旧帧；
距上次接收已 ≥250 ms 时旁路整条判定，允许对端重启后复用序号。

对端掉线时的动作（均为“停输出”，不清除已完成的状态）：

| 模块 | 掉线动作 | 恢复后 |
|---|---|---|
| 下板底盘 | `Lock` + 四轮输出清零，`armed` 清零 | 若掉线前 `armed`，自动重新使能继续原控制，**不需要摇杆回中** |
| 下板大 Yaw | `ready = false`、命令作废、速度给 0 | 保留 `HOME_READY`，不重新回零，可直接继续 |
| 上板小 Yaw | `active = false`，停止发布有效导航/大 Yaw 指令 | 保留 `HOME_READY`，重新捕获当前姿态后继续 |
| 上板 Pitch | 下发零速暂停，回零计时顺延 | 自动继续原速度控制，**不重新回零** |
| 上板发射机构 | `ShootEnable(false)` | 需重新使能 |
| 热量保护 | 裁判帧超过 250 ms 即视为无许可，不沿用旧值 | — |

## 裁判系统

裁判串口**接在下板**：USART6，PG9 = RX / PG14 = TX，115200 8N1，DMA 双缓冲 + IDLE 中断，
任务由 `REFEREE_COMM_ENABLE` 门控（下板 1、上板 0）。下板解算后经 `0x51A` 把枪口热量、
热量上限、弹丸初速和队伍色转给上板；上板发射机构用它做热量与数据时效保护。
底盘功率限幅当前两项开关（`REFEREE_POWER_LIMIT_ENABLE`、`CHASSIS_POWER_LIMIT_ENABLE`）均为关，
裁判数据不影响底盘出力。

## 坐标约定

- B 系：底盘前为 +X、左为 +Y、逆时针为 +wz。
- G 系：MiniPC 的地面/全局平面坐标，+wz 同样为逆时针。
- G→B：
  - `vx_B = cos(yaw_B) * vx_G + sin(yaw_B) * vy_G`
  - `vy_B = -sin(yaw_B) * vx_G + cos(yaw_B) * vy_G`
- MiniPC 目标 XYZ 的 X/Y 原点偏移必须实车标定；当前两个偏移参数默认为 0 m。
