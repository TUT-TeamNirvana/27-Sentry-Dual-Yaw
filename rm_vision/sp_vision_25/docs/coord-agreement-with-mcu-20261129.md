# 视觉 ↔ 电控 坐标约定（共同确认）

日期：2026-11-29（电控按小Yaw C板安装修订）  
视觉仓库：`/home/pi/Project/RoboMaster/rm_vision/sp_vision_25`  
电控仓库：`d:\Project\up`（`application/gimbal/mech_flu.h`）

## 视觉侧：代码不用改

| 项 | 现状（保持） |
|---|---|
| `configs/rk3588_sentry.yaml` | `R_gimbal2imubody = I` |
| 闭环反馈 | 只用上行 `q[wxyz]` → `set_R_gimbal2world(q)` |
| Mode1/2 | `plan.pitch = -bullet_traj.pitch`（抬头为负），`gimbal.send` 直通 |
| Mode3 | `big_yaw_pitch` 图像下正 → 抬头为负，`send_omni_search` 直通 |
| 符号 | **不要**对 pitch / big_yaw_pitch 再取反 |

## 已共同确认

| 项 | 约定 |
|---|---|
| 坐标系 | FLU：X 前、Y 左、Z 上；ZYX `yaw→pitch→roll` |
| 小Yaw C板安装 | 枪管前 = 机械 +X；**C板前方朝向机械 −X**（绕共同 Z 转 180°） |
| 上行 `q` | 电控 `q_mech = q_solver * Rz(+90)`（BMI088 `Rz(-90)` + 封装相对机械 `Rz(180)`） |
| 外参 | 视觉 `R_gimbal2imubody = I`，禁止再乘 180° |
| Yaw | 左正右负；`VISION_YAW_SIGN=+1` |
| Pitch | **下正上负（抬头为负）**；Mode1/2 与 Mode3 同号直通 |
| SIGN | `DOUBLE_YAW_VISION_PITCH_SIGN = +1`（禁止 −1） |
| 电控内部 | `IMU_TO_JOINT_SIGN = -1`（关节正速度抬头 ↔ 协议 pitch）；视觉无感知 |
| 授权 | 左拨杆中位 |
| 协议 | 上行 43 B / 下行 37 B，`SP` + RM CRC16，921600 |

## 开环验收（烧电控后）

- 手抬枪管 → `eulers(q)` / 上行 pitch **更负**
- `dummy --pitch -0.15` / `--big-yaw-pitch -0.15` → **抬头**
- 目标在画面上方 → 下行 `Δpitch < 0`

## 源码锚点

- 视觉：`planner.cpp` `return {azim, -bullet_traj.pitch}`；yaml `R_gimbal2imubody=I`
- 电控：`mech_flu.h`；`ApplyVisionCommand` `SIGN=+1`；`CAN_cmd_lingzu` `IMU_TO_JOINT_SIGN`
