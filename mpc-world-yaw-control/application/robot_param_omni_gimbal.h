/**
  * @file       robot_param_omni_infantry.h
  * @brief      这里是全向轮步兵机器人参数配置文件，包括物理参数、PID参数等
  * @history
  *  Version    Date            Author          Modification
  *  V1.1.0     2024-11-3     Harry_Wong        1. 完成云台所有基本控制
  *  V1.1.1     2025-1-15     CJH               1. 完成射击基本功能
  *  V1.1.2     2025-11-05    CJH               1. 完成底盘基本功能
  *                                             2. 完善参数   
  */

#ifndef INCLUDED_ROBOT_PARAM_H
#define INCLUDED_ROBOT_PARAM_H
#include "robot_typedef.h"

#define CHASSIS_TYPE CHASSIS_NONE  // 本工程不控制底盘
#define GIMBAL_YAW_DOUBLE_ENABLE 1  // 上板 CAN2 直控大 Yaw DM-J4310
/* DM-J4310 编码器正方向与云台/底盘 Yaw 正方向相反（与原下板标定一致）。 */
#define CHASSIS_GIMBAL_YAW_SIGN (-1)
/* 裁判系统串口只接在下板（底盘）；上板不占用 USART6，热量/弹速走板间帧 index=2。 */
#define REFEREE_COMM_ENABLE 0
#define REFEREE_POWER_LIMIT_ENABLE 0
#define GIMBAL_TYPE GIMBAL_DOUBLE_YAW  // 上板小Yaw+下板大Yaw联动
#define SHOOT_TYPE SHOOT_FRIC_TRIGGER  // 双摩擦轮 + 拨弹盘
#define CONTROL_TYPE GIMBAL_ONLY       // 仅控制云台侧设备
#ifndef PC_LINK_ENABLE
#define PC_LINK_ENABLE 0  // 暂停RK3588 MiniPC视觉链路，云台使用遥控器控制
#endif
#define VISION_REMOTE_INTERLOCK_ENABLE 1   // 遥控在线：左中视觉跟随不发弹；左上视觉跟随并发弹；左下纯遥控不授权视觉
#define PITCH_OFFLINE_PROTECTION_ENABLE 1  // Pitch运行后反馈超时触发停机并自动重新使能
#ifndef PC_AIM_ENABLE
#define PC_AIM_ENABLE 0  // 双Yaw直接使用目标XYZ平面解算
#endif
#define MECHANICAL_ARM_TYPE MECHANICAL_ARM_NONE  //选择机械臂类型
#define __GYRO_BIAS_YAW 0.0f  // 开机imu_calibrate_gyro()已校准零飘，此处不再叠加固定偏置

/*-------------------- Chassis --------------------*/
//physical parameters ---------------------
#define WHEEL_RADIUS (0.073f)  //(m)轮子半径
#define WHEEL_CENTER_DISTANCE \
    (0.22f)  // Effective rotational lever arm (m); calibrate chassis geometry

//motor parameters ---------------------
//底盘电流发送参数
#define CHASSIS_CAN (1)
#define CHASSIS_STDID (0x200)

/* 超级电容控制器：CAN2上使用0x061命令、0x051反馈。
 * 20ms周期满足说明书10~50ms要求；100ms无反馈进入掉线禁用状态。 */
#define SUP_CAP_ENABLE 0
#define SUP_CAP_CAN 1U
#define SUP_CAP_COMMAND_PERIOD_MS 20U
#define SUP_CAP_FEEDBACK_TIMEOUT_MS 100U
#define SUP_CAP_DEFAULT_POWER_LIMIT 37U
#define SUP_CAP_DEFAULT_ENERGY_BUFFER 50U
#define SUP_CAP_TX_FAILURE_LIMIT 3U

//电机ID ---------------------
#define WHEEL_1_ID (1)  // front-left
#define WHEEL_2_ID (2)  // front-right
#define WHEEL_3_ID (3)  // rear-right
#define WHEEL_4_ID (4)  // rear-left

//电机CAN ---------------------
#define WHEEL_1_CAN (1)
#define WHEEL_2_CAN (1)
#define WHEEL_3_CAN (1)
#define WHEEL_4_CAN (1)

//电机种类
#define WHEEL_1_MOTOR_TYPE ((MotorType_e)DJI_M3508)
#define WHEEL_2_MOTOR_TYPE ((MotorType_e)DJI_M3508)
#define WHEEL_3_MOTOR_TYPE ((MotorType_e)DJI_M3508)
#define WHEEL_4_MOTOR_TYPE ((MotorType_e)DJI_M3508)

/* 电机安装方向：模型以绕车心逆时针切向为正。
 * 根据实车前后/平移/转向均反向的反馈，四轮原始正转对应顺时针切向，统一设为-1。
 * 该符号用于轮速目标和模式切换反解；PID反馈仍保留原始转子方向，不额外取反。 */
#define WHEEL_1_DIRECTION (-1)  // 左前 ID1
#define WHEEL_2_DIRECTION (-1)  // 右前 ID2
#define WHEEL_3_DIRECTION (-1)  // 右后 ID3
#define WHEEL_4_DIRECTION (-1)  // 左后 ID4

//电机减速比
#define WHEEL_1_RATIO (19)
#define WHEEL_2_RATIO (19)
#define WHEEL_3_RATIO (19)
#define WHEEL_4_RATIO (19)

//电机模式
#define WHEEL_1_MODE (0)
#define WHEEL_2_MODE (0)
#define WHEEL_3_MODE (0)
#define WHEEL_4_MODE (0)

/* 2026-11-25 移植 LIF 的 Improve PID 后，底盘环路改用 PID_calc_dt（按真实 dt 积分）。
 * 那一版 Ki/Kd 的单位是"每秒"，旧参数是"每次调用"。为了不重新整定，
 * 下面继续写原来好记的"每周期"数值，由宏按标称控制周期换算，数值上完全等价：
 *   旧 Iout += 0.02*err  每 2ms  ==  新 Iout += 10.0*err*dt
 * 改 CHASSIS_CONTROL_PERIOD_MS 时这两个宏会自动跟着变，不用再手改 Ki。 */
#define CHASSIS_PID_KI(x) ((x) * (1000.0f / (float)CHASSIS_CONTROL_PERIOD_MS))
#define CHASSIS_PID_KD(x) ((x) * ((float)CHASSIS_CONTROL_PERIOD_MS / 1000.0f))

//PID parameters ---------------------
/* 四轮各用独立PID及独立参数；与下板 infantry 参数同步。
 * 注意：上板 CHASSIS_TYPE == CHASSIS_NONE，这一段当前不参与编译。 */
#define KP_OMNI_VEL_ID1 (145.0f)  // 左前
#define KI_OMNI_VEL_ID1 CHASSIS_PID_KI(0.02f)
#define KD_OMNI_VEL_ID1 CHASSIS_PID_KD(0.1f)
#define KP_OMNI_VEL_ID2 (135.0f)  // 右前：172638日志回中抖动较明显，比其余三轮再低一档
#define KI_OMNI_VEL_ID2 CHASSIS_PID_KI(0.02f)
#define KD_OMNI_VEL_ID2 CHASSIS_PID_KD(0.1f)
#define KP_OMNI_VEL_ID3 (145.0f)  // 右后
#define KI_OMNI_VEL_ID3 CHASSIS_PID_KI(0.02f)
#define KD_OMNI_VEL_ID3 CHASSIS_PID_KD(0.1f)
#define KP_OMNI_VEL_ID4 (145.0f)  // 左后
#define KI_OMNI_VEL_ID4 CHASSIS_PID_KI(0.02f)
#define KD_OMNI_VEL_ID4 CHASSIS_PID_KD(0.1f)
#define MAX_IOUT_OMNI_VEL (1000.0f)
#define MAX_OUT_OMNI_VEL (16000.0f)
/* 轮速微分低通 RC。当前底盘未启用 PID_DERIVATIVE_FILTER，本值不生效；
 * 保留它是为了以后要压 M3508 的 1rpm 量化台阶时能直接打开开关。 */
#define CHASSIS_WHEEL_D_LPF_RC (0.010f)  // s
/* 四轮PID直接使用原始转子速度；卡尔曼仅用于整车Vx/Vy反馈。
 * 两个独立1维随机游走模型，每2ms更新，Q/R/P单位为(m/s)^2。
 * 初始值待落地日志标定；不能沿用原电机(rad/s)^2的Q/R。
 * enable=0时整车外环也直接使用原始反解速度；不叠加旧的一阶低通。 */
#define CHASSIS_BODY_KF_ENABLE 1
#define CHASSIS_BODY_KF_Q (0.0004f)
#define CHASSIS_BODY_KF_R (0.0025f)
#define CHASSIS_BODY_KF_P0 (0.0025f)
/*
 * RTT仍保留全部轮速目标、原始反馈及PID分项，不改变电机输出。 */
/* 下载版Vx/Vy外环：10ms PI，轮速内环2ms；反馈为轮速反算，非独立地面测速。 */
#define CHASSIS_BODY_VEL_ENABLE 1
#define KP_CHASSIS_BODY_VEL (0.40f)
#define KI_CHASSIS_BODY_VEL CHASSIS_PID_KI(0.002f)  // 每10ms更新一次积分，换算成每秒
#define MAX_IOUT_CHASSIS_BODY_VEL (0.15f)           // m/s
#define MAX_OUT_CHASSIS_BODY_VEL (0.30f)            // 每轴修正m/s
#define CHASSIS_BODY_MAX_SPEED (2.4f)               // 修正后合速度上限，独立于2.0m/s遥控目标
#define CHASSIS_BODY_VEL_PERIOD_MS 10U
#define CHASSIS_BODY_VEL_SETPOINT_DEADZONE (0.02f)
/* 整车旋转角速度外环：IMU Z反馈，10ms PI，输出追加到原Wz给定。
 * Ki为每次更新的系数（0.004/10ms约等于连续Ki=0.4/s），不是电机PID参数。
 * enable=0恢复直接Wz；若关闭，也需关闭下方航向环。 */
#define CHASSIS_YAW_RATE_ENABLE 1
#define KP_CHASSIS_YAW_RATE (0.20f)
#define KI_CHASSIS_YAW_RATE CHASSIS_PID_KI(0.004f)  // 首轮恒速仍快约2~3%，小幅加快积分纠偏，待复测
#define KD_CHASSIS_YAW_RATE CHASSIS_PID_KD(0.0f)
#define MAX_IOUT_CHASSIS_YAW_RATE (0.25f)  // rad/s
#define MAX_OUT_CHASSIS_YAW_RATE (0.60f)   // rad/s，纠偏量
#define CHASSIS_YAW_COMMAND_MAX (5.0f)     // rad/s，追加纠偏后的硬上限，不改变遥控±4
/* 双Yaw小陀螺模式选择与转速规划：
 * - CHASSIS_SPIN_WAVE_ENABLE=0：普通恒速小陀螺，恒定目标 CHASSIS_SPIN_WZ (8.0 rad/s ≈ 1.27 转/秒 ≈ 76.4 rpm)；
 * - CHASSIS_SPIN_WAVE_ENABLE=1：同向正弦变速小陀螺（0.4~1.2 转/秒，3 s 一周期）；
 * 起停均受 3.6 rad/s^2 斜坡平滑限幅，BIG_YAW_SPEED_MAX_RAD_S(15) 余量充足。 */
#define CHASSIS_SPIN_WAVE_ENABLE 0
#define CHASSIS_SPIN_WZ_MIN (2.5132741f)      /* 0.4 转/秒 */
#define CHASSIS_SPIN_WZ_CENTER (5.0265482f)   /* 0.8 转/秒 */
#define CHASSIS_SPIN_WZ_MAX (7.5398224f)      /* 1.2 转/秒 */
#define CHASSIS_SPIN_WZ_AMPLITUDE (2.5132741f)
#define CHASSIS_SPIN_PERIOD_S (3.0f)
#define CHASSIS_SPIN_SLEW_RATE (3.6f)
#define CHASSIS_SPIN_WZ (8.0f) /* 赛场主流全向轮哨兵恒速小陀螺：8.0 rad/s ≈ 1.27 转/秒 ≈ 76.4 rpm */
#define CHASSIS_SPIN_MAX_SPEED (1.5f)  // 小陀螺车体系平移目标合速度，m/s
#define CHASSIS_SPIN_COMMAND_MAX (CHASSIS_SPIN_WZ_MAX + MAX_OUT_CHASSIS_YAW_RATE)
#define CHASSIS_SPIN_EXIT_RATE (0.15f)  // 退出旋转后降至此角速度以内才捕获新航向
#define CHASSIS_YAW_RATE_PERIOD_MS 10U
#define CHASSIS_YAW_RATE_DISAGREE_RAD_S (1.0f)
/* 松杆捕获当前朝向并保持；有旋转输入时立即让位给遥控角速度。
 * 外环20ms，输入角度误差rad、输出目标角速度rad/s；先只用P。 */
#define CHASSIS_HEADING_ENABLE 1
#define KP_CHASSIS_HEADING (2.0f)
#define KI_CHASSIS_HEADING CHASSIS_PID_KI(0.0f)
#define KD_CHASSIS_HEADING CHASSIS_PID_KD(0.0f)
#define MAX_IOUT_CHASSIS_HEADING (0.0f)
#define CHASSIS_HEADING_MAX_RATE (1.0f)               // 航向恢复速度上限rad/s，非遥控转速上限
#define CHASSIS_HEADING_DEADBAND_RAD (0.0087266463f)  // 0.5度，容许微小偏差
#define CHASSIS_HEADING_PERIOD_MS 20U
#define CHASSIS_TELEMETRY_PERIOD_MS 20U  // 50Hz，控制周期2ms

/* 遥控映射：右拨杆下/中=底盘不跟随（底盘跟随已删除）、上=小陀螺；
 * 左拨杆上=键鼠（不授权自瞄）、中=自瞄+发射使能、下=只跟随视觉不发弹。
 * 左摇杆平移量由上板按小Yaw坐标系旋转到底盘坐标系后，通过CAN2下发。 */
#define CHASSIS_RC_DEADLINE (30.0f)
#define CHASSIS_RC_MAX_RANGE (660.0f)
#define CHASSIS_RC_MAX_SPEED (2.0f)     // m/s，保留原轮径/减速比，需实测校核
#define CHASSIS_RC_MAX_VELOCITY (4.0f)  // rad/s，普通模式
#define CHASSIS_IMU_YAW_SIGN 1          // IMU映射至底盘系：逆时针角速度为正，首测必须核对
#define CHASSIS_CONTROL_PERIOD_MS 2U
#define CHASSIS_CONTROL_MAX_GAP_MS 10U
#define CHASSIS_MODE_SWITCH_INDEX 0U
#define CHASSIS_LOCK_ON_WHEEL_OFFLINE 1
#define CHASSIS_DEBUG_FORCE_MODE 0
/* 四角45度全向轮：ID顺序FL/FR/RR/RL，正方向统一为逆时针切向。
 * 各WHEEL_n_DIRECTION是电机原始正转与该切向的对应，必须架空逐轮核对。
 * 不再用135度全局旋转补偿轮位。轮半径、轮心距与方向均为标定参数。 */
#define CHASSIS_CTRL_ROT_DEG (0.0f)
/* 当前固件运行在云台上板；CAN2板间帧发送给底盘下板。 */
#define __SELF_BOARD_ID BOARD_SELF_ID
#define CHASSIS_PEER_BOARD_ID BOARD_PEER_ID
#define __CONTROL_LINK_RC CL_RC_DIRECT
#define CHASSIS_BOARD_CAN 2U
#define CHASSIS_BOARD_SEND_PERIOD_MS 16U

/*-------------------- Gimbal --------------------*/
//云台电流发送参数
#define GIMBAL_CAN (1)
#define GIMBAL_STDID (0x1FF)

//gimbal_init-------------------------------
#define GIMBAL_INIT_TIME (uint32_t)1000

//mouse sensitivity ---------------------
#define MOUSE_SENSITIVITY (40000.0f)
//remote controller sensitivity ---------------------
#define REMOTE_CONTROLLER_SENSITIVITY (100000.0f)
#define REMOTE_CONTROLLER_MAX_DEADLINE (20.0f)
#define REMOTE_CONTROLLER_MIN_DEADLINE (-20.0f)
//motor parameters ---------------------
//电机id
#define GIMBAL_DIRECT_YAW_ID ((uint8_t)4)
#define GIMBAL_DIRECT_PITCH_ID ((uint8_t)4)

//电机can口
#define GIMBAL_DIRECT_YAW_CAN ((uint8_t)1)
#define GIMBAL_DIRECT_PITCH_CAN ((uint8_t)1)

//电机种类
#define GIMBAL_DIRECT_YAW_MOTOR_TYPE ((MotorType_e)DJI_M6020)
#define GIMBAL_DIRECT_PITCH_MOTOR_TYPE ((MotorType_e)LINGZU_MOTOR)

//旋转方向
#define GIMBAL_DIRECT_YAW_DIRECTION (1)
#define GIMBAL_DIRECT_PITCH_DIRECTION (1)

//减速比
#define GIMBAL_DIRECT_YAW_REDUCTION_RATIO (1)
#define GIMBAL_DIRECT_PITCH_REDUCTION_RATIO (1)

//电机运行模式
#define GIMBAL_DIRECT_YAW_MODE (DJI_VOLTAGE_MODE)
#define GIMBAL_DIRECT_PITCH_MODE (LINGZU_MODE_MOTION)

// Raw EL05 encoder angle at the calibrated Pitch zero.
#define GIMBAL_EL05_PITCH_ZERO_RAD (5.915f)

//physical parameters ---------------------
/* 2026-11-29 pitch_lim 手拨标定（zero=2.215）：
 *   硬限位 joint max=+0.512 / min=-0.619 rad（raw 2.727 / 1.596）
 * 软限位向内收 0.020 rad，避免 MIT 顶死过温。 */
#define GIMBAL_UPPER_LIMIT_PITCH (0.492f)
#define GIMBAL_LOWER_LIMIT_PITCH (-0.599f)

//电机角度中值设置
#define GIMBAL_DIRECT_PITCH_MID (0.05505f)  //Pitch机械行程中点；安全范围约[-0.370, 0.480] rad
#define GIMBAL_DIRECT_YAW_MID (-1.0410f)    //云台初始化正对齐的时候使用的yaw轴正中心量

//PID parameters ---------------------
//YAW ANGLE
#define KP_GIMBAL_YAW_ANGLE (20.00f)
#define KI_GIMBAL_YAW_ANGLE (0.003f)
#define KD_GIMBAL_YAW_ANGLE (0.35f)
#define MAX_IOUT_GIMBAL_YAW_ANGLE (0.05f)
#define MAX_OUT_GIMBAL_YAW_ANGLE (13.0f)
//VELOCITY:角速度
#define KP_GIMBAL_YAW_VELOCITY (20000.0f)
#define KI_GIMBAL_YAW_VELOCITY (1.0f)
#define KD_GIMBAL_YAW_VELOCITY (0.0f)
#define MAX_IOUT_GIMBAL_YAW_VELOCITY (7000.0f)
#define MAX_OUT_GIMBAL_YAW_VELOCITY (30000.0f)

/*-------------------- Double yaw --------------------*/
/* 上板GM6020小Yaw参数；大Yaw由CAN2对板控制。 */
#define DOUBLE_YAW_SMALL_CAN 1U
#define DOUBLE_YAW_SMALL_ID 4U
#define DOUBLE_YAW_SMALL_DIRECTION 1
#define DOUBLE_YAW_SMALL_MID_ECD 7652U
#define DOUBLE_YAW_SMALL_LIMIT_RAD 1.22173048f  // +/-70 deg
#define DOUBLE_YAW_CONTROL_PERIOD_MS 2U
#define DOUBLE_YAW_CONTROL_MAX_GAP_MS 20U
#define DOUBLE_YAW_STARTUP_MS 700U
/* 双板运行：等待下板状态和大Yaw就绪，掉线时暂停、恢复后自动继续。 */
#define DOUBLE_YAW_REQUIRE_PEER 1
#define DOUBLE_YAW_BOARD_CAN 2U
/* 与 dual_yaw_can.h 的有效期保持一致；发送失败重试和恢复不依赖延长超时。 */
#define DOUBLE_YAW_BOARD_TIMEOUT_MS 250U
#define DOUBLE_YAW_BOARD_SEND_PERIOD_MS 10U
#define DOUBLE_YAW_RC_SEND_PERIOD_MS 16U
#define DOUBLE_YAW_RC_CHANNEL 0U
#define DOUBLE_YAW_RC_DEADBAND 30.0f
#define DOUBLE_YAW_RC_MAX 660.0f
#define DOUBLE_YAW_RC_MAX_RATE 6.5f
#define DOUBLE_YAW_RC_MAX_LEAD_RAD 3.0f
/* 右摇杆纵向 → Pitch。POSITION_MODE=1：摇杆直接映射关节绝对角（诊断用，旁路 IMU）。
 * POSITION_MODE=0：摇杆积分为速度；满杆 4.00 rad/s。
 * 高速接近软限位时由 GIMBAL_PITCH_LIMIT_MARGIN 内线性收速度，到位切力矩。 */
#define DOUBLE_YAW_PITCH_RC_CHANNEL RC_CH_RIGHT_VERTICAL
#define DOUBLE_YAW_PITCH_RC_POSITION_MODE 0
#define DOUBLE_YAW_PITCH_RC_MAX_RATE 4.00f
/* 距软限位该余量内，出界方向速度按剩余行程线性衰减到 0。 */
#define GIMBAL_PITCH_LIMIT_MARGIN (0.080f)
/* MIT 关节速度指令上限（含视觉速度前馈 / IMU rate_cmd）；遥控仍受 RC_MAX_RATE 限制。
 * 需 ≥ world_pitch.world_rate_max，否则外环余量被灵足夹死。 */
#define DOUBLE_YAW_PITCH_JOINT_VEL_MAX 7.0f
//yaw pid parameters ---------------------
#define DOUBLE_YAW_REFERENCE_SLEW 9.1f// 角度环 slew 系数
#define DOUBLE_YAW_SPEED_MAX 7.8f// 速度环输出上限(最大角速度)
#define DOUBLE_YAW_ANGLE_KP 50.0f// 角度环 Kp
#define DOUBLE_YAW_ANGLE_KI 0.0f// 角度环 Ki
#define DOUBLE_YAW_ANGLE_KD 1.0f// 角度环 Kd（由 10ms 的 5.0 按 2ms 周期等比折算）
#define DOUBLE_YAW_ANGLE_IOUT_MAX 0.55f// 角度环积分限幅
#define DOUBLE_YAW_SPEED_KP 3700.0f// 速度环 Kp
#define DOUBLE_YAW_SPEED_KI 0.6f// 速度环 Ki（由 10ms 的 3.0 按 2ms 周期等比折算）
#define DOUBLE_YAW_SPEED_KD 0.0f// 速度环 Kd
#define DOUBLE_YAW_VOLTAGE_MAX 26000.0f// 输出电流/电压限幅
//回零标定
#define DOUBLE_YAW_SPEED_IOUT_MAX 2200.0f
/* 回零态反馈为 GM6020 整数 RPM（最小步进 ~0.105 rad/s），用较低比例与电压斜率避免高频滋滋震荡；
 * 配合温和时间积分克服静摩擦，确保小角度偏置也能稳稳拉进 ±3° 完成回零。 */
#define DOUBLE_YAW_HOME_SPEED_KP 1200.0f
#define DOUBLE_YAW_HOME_SPEED_KI_S 15000.0f
#define DOUBLE_YAW_HOME_SPEED_IOUT_MAX 4500.0f
#define DOUBLE_YAW_HOME_OUTPUT_SLEW 60000.0f
#define DOUBLE_YAW_HOME_MAX_RATE 1.95f
#define DOUBLE_YAW_HOME_KP 6.0f
#define DOUBLE_YAW_HOME_TOLERANCE_RAD 0.052359878f
#define DOUBLE_YAW_HOME_STOP_SPEED 0.50f
#define DOUBLE_YAW_HOME_SETTLE_MS 50U
#define DOUBLE_YAW_HOME_TIMEOUT_MS 10000U
#define DOUBLE_YAW_IMU_YAW_SIGN 1.0f
/* 实机标定：MiniPC主自瞄Yaw误差与小Yaw机械闭环同向；仅作用于mode 1/2。 */
#define DOUBLE_YAW_VISION_YAW_SIGN (1.0f)
/* 机械 FLU：枪管 +X、左 +Y、上 +Z。ZYX pitch 低头为正、抬头为负。
 * 上行 q/euler 与下行 pitch/vel/acc 同一套，不再取反。
 * 关节正方向为物理抬头，与 FLU pitch 反号（IMU_TO_JOINT = -1）。 */
#define DOUBLE_YAW_VISION_PITCH_SIGN (1.0f)
#define DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN (-1.0f)
/* 视觉 MPC 层级前馈（世界系 AIM mode 1/2；单位 rad / rad/s / rad/s²）：
 *   yaw/pitch kv 分开：缩放 yaw_vel / pitch_vel（建议各自 ≤1）
 *   yaw ka → WorldYaw.j_yaw（GM6020 电压单位/(rad/s^2)，非 CAD kg·m²）
 *            inertia_ff = ka*yaw_acc + ka*d(ω_tgt)/dt，|iff|≤1500
 *   pitch ka → WorldPitch.j_pitch（N·m/(rad/s^2)=等效 J；CAD≈0.022）
 *              torque_ff = ka*pitch_acc（IMU 系）；Lingzu *IMU_TO_JOINT→关节系
 *              |tff|≤1.5 N·m；限位出界方向清零 vel/acc FF
 * 符号：yaw 左+；pitch 下+上-；pitch 角/速/加同号映射，禁止只反位置环。
 * 咔哒/冲击：ka/kv 全 0 作基线；无咔哒再开小 kv，最后才开 ka。
 * 2026-12-01：对比跟随，前馈暂回 0。 */
#define DOUBLE_YAW_VISION_YAW_VEL_FF_KV (1.0f)
#define DOUBLE_YAW_VISION_PITCH_VEL_FF_KV (1.0f)
#define DOUBLE_YAW_VISION_YAW_ACC_FF_KA (5.0f)
#define DOUBLE_YAW_VISION_PITCH_ACC_FF_KA (0.022f)
#define DOUBLE_YAW_GYRO_VARIANCE 0.00001f
#define DOUBLE_YAW_BIAS_VARIANCE 0.000001f
#define DOUBLE_YAW_ENCODER_VARIANCE 0.000004f
/* 左摇杆速度在小Yaw坐标系表达：前为+X、左为+Y。 */
#define DOUBLE_YAW_CHASSIS_RC_MAX_SPEED CHASSIS_RC_MAX_SPEED
#define DOUBLE_YAW_BIG_RECENTER_KP (2.0f)
#define DOUBLE_YAW_BIG_RECENTER_MAX_RATE (1.0f)
/* 小Yaw轴到MiniPC目标坐标原点的平面偏移，表达在MiniPC目标坐标系。
 * 正X向前、正Y向左；实车测量后替换，0表示两原点重合。 */
#define DOUBLE_YAW_PC_OFFSET_X_M 0.0f
#define DOUBLE_YAW_PC_OFFSET_Y_M 0.0f

/* Pitch：私有协议通信类型 0x01 五参数运控闭环。 */
#define GIMBAL_PITCH_MOTION_POS_REF (0.08726646f)  // rad，5 deg
#define GIMBAL_PITCH_MOTION_VEL_REF (0.0f)         // rad/s
/* MIT 内环：IMU 模式 next≈当前角，主要靠 kd 跟 rate_cmd。
 * 2026-12-01：vision mode=0 时 hold 微抖 → 略增 kd 抑噪声放大。 */
#define GIMBAL_PITCH_MOTION_KP (80.0f)
#define GIMBAL_PITCH_MOTION_KD (6.5f)
/* 常值偏置（重力模型之外）；有公式补偿时一般为 0。 */
#define GIMBAL_PITCH_MOTION_TORQUE_FF (0.0f)
/* CAD 重力补偿（转轴 = 输出坐标系 X，g = −Z）：
 * m=1.467 kg，质心 (25.668, -52.075, 10.923) mm。
 * θ 绕 X：cy'=cy cosθ − cz sinθ → τx = −mg·cy' = COS·cosθ + SIN·sinθ
 * COS = −mg·cy = 0.749 N·m，SIN = mg·cz = 0.157 N·m（水平 θ=0 约 0.75 N·m）。
 * 下发前再乘 motor.direction。 */
#define GIMBAL_PITCH_GRAVITY_SCALE (0.0f)
#define GIMBAL_PITCH_GRAVITY_COS_NM (0.749f)
#define GIMBAL_PITCH_GRAVITY_SIN_NM (0.157f)

/*-------------------- Shoot --------------------*/
//physical parameters ---------------------
#define FRIC_RADIUS 0.025f  // (m)摩擦轮半径 2.5 cm
#define SHOOT_PI 3.14159265358979f
#define BULLET_NUM 10                        // 定义拨弹盘容纳弹丸个数
#define GUN_NUM 1                            // 定义枪管个数（一个枪管2个摩擦轮）
#define TRIGGER_REDUCTION_RATIO 1.0f         // M2006 输出轴到拨弹盘的外部传动比
#define TRIGGER_MOTOR_REDUCTION_RATIO 36.0f  // M2006 内置减速比

/*MOTOR paramters --------------------*/

//电机种类
#define TRIGGER_MOTOR_TYPE ((MotorType_e)DJI_M2006)
#define FRIC_MOTOR_TYPE ((MotorType_e)DJI_M3508)

//电机ID
#define TRIGGER_MOTOR_ID 3
#define FRIC_MOTOR_R_ID 1
#define FRIC_MOTOR_L_ID 2

//电机can口
#define TRIGGER_MOTOR_CAN 1
#define FRIC_MOTOR_R_CAN 1
#define FRIC_MOTOR_L_CAN 1
/* 还原北极熊原始发射控制周期 1ms(1000Hz)，与原始摩擦轮/拨弹 PID 整定频率一致。 */
#define SHOOT_CONTROL_TIME 1

//电机std_id
#define STD_ID 0x200
  // 默认弹频（Hz）；TRIGGER_SPEED 为对应拨弹电机轴角速度 (rad/s)
  // 需 ≥ 卡弹判定最低转速（500 rpm），否则 C610 堵转保护不生效。
  #define SHOOT_DEFAULT_FREQUENCY (25.0f)
#define TRIGGER_SPEED                                           \
    (SHOOT_DEFAULT_FREQUENCY * 2.0f * SHOOT_PI                   \
     * TRIGGER_MOTOR_REDUCTION_RATIO                            \
     / (BULLET_NUM * TRIGGER_REDUCTION_RATIO))
//摩擦轮速度
#define FRIC_R_SPEED (686.0f)
#define FRIC_L_SPEED (-686.0f)
#define FRIC_SPEED_LIMIT (550.0f)

/*ECD parameters------------*/
//电机反馈码盘值范围
#define HALF_ECD_RANGE 4096
#define ECD_RANGE 8191

//电机rpm 变化成 旋转速度的比例
#define MOTOR_RPM_TO_SPEED 0.00290888208665721596153948461415f
#define MOTOR_ECD_TO_ANGLE 0.000021305288720633905968306772076277f
#define FULL_COUNT 18

/*BLOCK&REVERSE parameters------------*/

//初版   看门狗防堵转
#define BLOCK_TRIGGER_SPEED 5.0f
#define BLOCK_TIME 1000
#define REVERSE_TIME 1250
#define REVERSE_SPEED (-20.0f)

/*MIT parameters ---------------------*/

#define TRIGGER_SPEED_MIT_KD (0.0f)  //  (none)

/*PID parameters ---------------------*/

//拨弹轮电机PID速度环
#define TRIGGER_SPEED_PID_KP (280.0f)
#define TRIGGER_SPEED_PID_KI (0.3f)
#define TRIGGER_SPEED_PID_KD (0.5f)

#define TRIGGER_SPEED_PID_MAX_OUT (10000.0f)
#define TRIGGER_SPEED_PID_MAX_IOUT (1000.0f)

//拨弹轮电机PID角度环
#define TRIGGER_ANGEL_PID_KP (300.0f)
#define TRIGGER_ANGEL_PID_KI (0.5f)
#define TRIGGER_ANGEL_PID_KD (0.05f)

#define TRIGGER_ANGEL_PID_MAX_OUT (800.0f)
#define TRIGGER_ANGEL_PID_MAX_IOUT (300.0f)

//摩擦轮电机PID
#define FRIC_SPEED_PID_KP (651.0f)
#define FIRC_SPEED_PID_KI (0.08f)
#define FRIC_SPEED_PID_KD (4.3f)

#define FRIC_PID_MAX_OUT (16000.0f)
#define FRIC_PID_MAX_IOUT (1100.0f)

#define SHOOT_HEAT_REMAIN_VALUE 70

#endif /* INCLUDED_ROBOT_PARAM_H */
