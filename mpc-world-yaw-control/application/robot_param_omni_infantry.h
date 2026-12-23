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

#define CHASSIS_TYPE CHASSIS_OMNI_WHEEL         // 选择底盘类型
#define GIMBAL_TYPE GIMBAL_DOUBLE_YAW      // 选择云台类型
#define GIMBAL_YAW_DOUBLE_ENABLE 0         // 大Yaw已迁至上板CAN2，下板禁止收发DM4310
#define GIMBAL_CONTROL_TIME 2                     // 下板底盘IMU角速度采集上报周期2ms (500Hz)
#define SHOOT_TYPE SHOOT_NONE            // 选择发射机构类型
#define CONTROL_TYPE CHASSIS_ONLY          // 选择控制类型
#ifndef PC_LINK_ENABLE
#define PC_LINK_ENABLE 0                   // MiniPC USB由上板独占
#endif
#ifndef PC_AIM_ENABLE
#define PC_AIM_ENABLE 0                    // 下板不解析视觉目标
#endif
#define CHASSIS_CONTROL_TIME_MS 2U         // 底盘闭环周期2ms (500Hz)，与北极熊原版一致，消除10ms下25Hz拍频振荡
#define MECHANICAL_ARM_TYPE MECHANICAL_ARM_NONE  //选择机械臂类型
#define __GYRO_BIAS_YAW 0.0f                     // 开机imu_calibrate_gyro()已校准零飘，此处不再叠加固定偏置

/*-------------------- Chassis --------------------*/
//physical parameters ---------------------
#define WHEEL_RADIUS (0.073f)            //(m)轮子半径
#define WHEEL_CENTER_DISTANCE (0.22f)  // Effective rotational lever arm (m); calibrate chassis geometry

//motor parameters ---------------------
//底盘电流发送参数
#define CHASSIS_CAN (1)
#define CHASSIS_STDID (0x200)

/* 超级电容控制器：CAN2上使用0x061命令、0x051反馈。
 * 20ms周期满足说明书10~50ms要求；100ms无反馈进入掉线禁用状态。 */
/* 启用超级电容通信与状态机：CAN2 上使用 0x061 命令、0x051 反馈。 */
#define SUP_CAP_ENABLE 1
#define SUP_CAP_CAN 2U
#define SUP_CAP_COMMAND_PERIOD_MS 20U
#define SUP_CAP_FEEDBACK_TIMEOUT_MS 100U
#define SUP_CAP_DEFAULT_POWER_LIMIT 100U
#define SUP_CAP_DEFAULT_ENERGY_BUFFER 50U
#define SUP_CAP_TX_FAILURE_LIMIT 3U

/* 启用下板四轮底盘功率模型限幅调用。 */
#define CHASSIS_POWER_LIMIT_ENABLE 1

/* 裁判系统接在下板（底盘）USART6：PG9=RX / PG14=TX，115200 8N1，DMA双缓冲。
 * 下板只负责接收与解算，枪口热量/弹速经板间帧 index=2 转发给上板发射机构；
 * 上板角色不接裁判串口，故 robot_param_omni_gimbal.h 里该项为 0。 */
#define REFEREE_COMM_ENABLE 1
/* 开启裁判系统底盘功率上限与缓冲能量读取，接入功率外环与超电控制。 */
#define REFEREE_POWER_LIMIT_ENABLE 1

//电机ID ---------------------
#define WHEEL_1_ID (1) // front-left
#define WHEEL_2_ID (2) // front-right
#define WHEEL_3_ID (3) // rear-right
#define WHEEL_4_ID (4) // rear-left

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
#define WHEEL_1_DIRECTION (-1) // 左前 ID1
#define WHEEL_2_DIRECTION (-1) // 右前 ID2
#define WHEEL_3_DIRECTION (-1) // 右后 ID3
#define WHEEL_4_DIRECTION (-1) // 左后 ID4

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
 * 2026-12-09 恢复底盘内环周期为 2 ms (500 Hz)，对齐北极熊原版离散稳定性；
 * 2 ms 下：CHASSIS_PID_KI(0.01f) = 5.0 /s，CHASSIS_PID_KD(0.1f) = 0.0002 s，
 * 与北极熊原版 2 ms 离散参数 Ki=0.01、Kd=0.1 完全等价；10 ms 外环单独按自身周期写死。 */
#define CHASSIS_PID_KI(x) ((x) * (1000.0f / (float)CHASSIS_CONTROL_PERIOD_MS))
#define CHASSIS_PID_KD(x) ((x) * ((float)CHASSIS_CONTROL_PERIOD_MS / 1000.0f))

//PID parameters ---------------------
/* 四轮各用独立PID及独立参数；速度单位转子rad/s，输出C620电流指令原始值。
 * 2026-11-29：170/150 → 145/135，继续压回中抖动；ID2 右前仍低一档。 */
#define KP_OMNI_VEL_ID1 (145.0f) // 左前
#define KI_OMNI_VEL_ID1 CHASSIS_PID_KI(0.01f)
#define KD_OMNI_VEL_ID1 CHASSIS_PID_KD(0.1f)
#define KP_OMNI_VEL_ID2 (135.0f) // 右前：172638日志回中抖动较明显，比其余三轮再低一档
#define KI_OMNI_VEL_ID2 CHASSIS_PID_KI(0.01f)
#define KD_OMNI_VEL_ID2 CHASSIS_PID_KD(0.1f)
#define KP_OMNI_VEL_ID3 (145.0f) // 右后
#define KI_OMNI_VEL_ID3 CHASSIS_PID_KI(0.01f)
#define KD_OMNI_VEL_ID3 CHASSIS_PID_KD(0.1f)
#define KP_OMNI_VEL_ID4 (145.0f) // 左后
#define KI_OMNI_VEL_ID4 CHASSIS_PID_KI(0.01f)
#define KD_OMNI_VEL_ID4 CHASSIS_PID_KD(0.1f)
#define MAX_IOUT_OMNI_VEL (1000.0f)
#define MAX_OUT_OMNI_VEL (16000.0f)
/* 轮速微分低通 RC。当前底盘未启用 PID_DERIVATIVE_FILTER，本值不生效；
 * 保留它是为了以后要压 M3508 的 1rpm 量化台阶时能直接打开开关。 */
#define CHASSIS_WHEEL_D_LPF_RC (0.010f) // s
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
#define KI_CHASSIS_BODY_VEL (0.20f) // 10ms外环：0.002/10ms = 0.20/s（独立于2ms内环周期）
#define MAX_IOUT_CHASSIS_BODY_VEL (0.15f) // m/s
#define MAX_OUT_CHASSIS_BODY_VEL (0.30f) // 每轴修正m/s
#define CHASSIS_BODY_MAX_SPEED (2.4f) // 修正后合速度上限，独立于2.0m/s遥控目标
#define CHASSIS_BODY_VEL_PERIOD_MS 10U
#define CHASSIS_BODY_VEL_SETPOINT_DEADZONE (0.02f)
/* 整车旋转角速度外环：IMU Z反馈，10ms PI，输出追加到原Wz给定。
 * Ki为每次更新的系数（0.004/10ms约等于连续Ki=0.4/s），不是电机PID参数。
 * enable=0恢复直接Wz；若关闭，也需关闭下方航向环。 */
#define CHASSIS_YAW_RATE_ENABLE 1
#define KP_CHASSIS_YAW_RATE (0.20f)
#define KI_CHASSIS_YAW_RATE (0.40f) // 10ms外环：0.004/10ms = 0.40/s（独立于2ms内环周期）
#define KD_CHASSIS_YAW_RATE (0.0f)
#define MAX_IOUT_CHASSIS_YAW_RATE (0.25f) // rad/s
#define MAX_OUT_CHASSIS_YAW_RATE (0.60f) // rad/s，纠偏量
#define CHASSIS_YAW_COMMAND_MAX (5.0f) // rad/s，追加纠偏后的硬上限，不改变遥控±4
#define CHASSIS_SPIN_WZ (8.0f) // 左拨杆中档，正值逆时针
#define CHASSIS_SPIN_WZ_LOW (6.0f) // 左拨杆下档
#define CHASSIS_SPIN_WZ_HIGH (10.0f) // 左拨杆上档
#define CHASSIS_SPIN_MAX_SPEED (1.5f) // 小陀螺车体系平移目标合速度，m/s
#define CHASSIS_SPIN_COMMAND_MAX (CHASSIS_SPIN_WZ_HIGH + MAX_OUT_CHASSIS_YAW_RATE)
#define CHASSIS_SPIN_EXIT_RATE (0.15f) // 退出旋转后降至此角速度以内才捕获新航向
#define CHASSIS_YAW_RATE_PERIOD_MS 10U
#define CHASSIS_YAW_RATE_DISAGREE_RAD_S (1.0f)
/* 松杆捕获当前朝向并保持；有旋转输入时立即让位给遥控角速度。
 * 外环20ms，输入角度误差rad、输出目标角速度rad/s；先只用P。 */
#define CHASSIS_HEADING_ENABLE 1
#define KP_CHASSIS_HEADING (2.0f)
#define KI_CHASSIS_HEADING (0.0f)
#define KD_CHASSIS_HEADING (0.0f)
#define MAX_IOUT_CHASSIS_HEADING (0.0f)
#define CHASSIS_HEADING_MAX_RATE (1.0f) // 航向恢复速度上限rad/s，非遥控转速上限
#define CHASSIS_HEADING_DEADBAND_RAD (0.0087266463f) // 0.5度，容许微小偏差
#define CHASSIS_HEADING_PERIOD_MS 20U
#define CHASSIS_TELEMETRY_PERIOD_MS 20U // 50Hz，控制周期2ms

/* 参考basic_framework_LIF：右拨杆S1下/中=不跟随（底盘跟随已删除）、上=小陀螺；
 * 左拨杆S2下/中/上仅在小陀螺模式选择6/8/10rad/s。
 * 上电及故障恢复要求三轴回中后才重新使能；遥控掉线等异常仍立即锁定。 */
#define CHASSIS_RC_DEADLINE (30.0f)
#define CHASSIS_RC_MAX_RANGE (660.0f)
#define CHASSIS_RC_MAX_SPEED (2.0f)      // m/s，保留原轮径/减速比，需实测校核
#define CHASSIS_RC_MAX_VELOCITY (4.0f)   // rad/s，普通模式
#define CHASSIS_IMU_YAW_SIGN 1 // IMU映射至底盘系：逆时针角速度为正，首测必须核对
/* DM-J4310编码器正方向与底盘Yaw正方向相反；仅修正底盘使用的云台相对角。 */
#define CHASSIS_GIMBAL_YAW_SIGN (-1)
#define CHASSIS_CONTROL_PERIOD_MS 2U
#define CHASSIS_CONTROL_MAX_GAP_MS 10U
#define CHASSIS_MODE_SWITCH_INDEX 0U
#define CHASSIS_SPIN_SWITCH_INDEX 1U
#define CHASSIS_LOCK_ON_WHEEL_OFFLINE 1
#define CHASSIS_DEBUG_FORCE_MODE 0
/* 四角45度全向轮：ID顺序FL/FR/RR/RL，正方向统一为逆时针切向。
 * 各WHEEL_n_DIRECTION是电机原始正转与该切向的对应，必须架空逐轮核对。
 * 不再用135度全局旋转补偿轮位。轮半径、轮心距与方向均为标定参数。 */
#define CHASSIS_CTRL_ROT_DEG (0.0f)
#define __SELF_BOARD_ID BOARD_SELF_ID
#define CHASSIS_PEER_BOARD_ID BOARD_PEER_ID
#define __CONTROL_LINK_RC CL_RC_CAN
#define CHASSIS_BOARD_CAN 2U
#define CHASSIS_BOARD_SEND_PERIOD_MS 16U

/*-------------------- Gimbal --------------------*/
//云台电流发送参数
#define GIMBAL_CAN (2)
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
#define GIMBAL_DIRECT_YAW_ID ((uint8_t)5)
#define GIMBAL_DIRECT_PITCH_ID ((uint8_t)2)

//电机can口
#define GIMBAL_DIRECT_YAW_CAN ((uint8_t)1)
#define GIMBAL_DIRECT_PITCH_CAN ((uint8_t)2)

//电机种类
#define GIMBAL_DIRECT_YAW_MOTOR_TYPE ((MotorType_e)DM_4310)
#define GIMBAL_DIRECT_PITCH_MOTOR_TYPE ((MotorType_e)DJI_M6020)

//旋转方向
#define GIMBAL_DIRECT_YAW_DIRECTION (1)
#define GIMBAL_DIRECT_PITCH_DIRECTION (1)

//减速比
#define GIMBAL_DIRECT_YAW_REDUCTION_RATIO (10.0f)
#define GIMBAL_DIRECT_PITCH_REDUCTION_RATIO (1)

//电机运行模式
#define GIMBAL_DIRECT_YAW_MODE (DM_MODE_SPEED)
#define GIMBAL_DIRECT_PITCH_MODE (0)

/* DM-J4310上位机配置：ESC_ID=5、MST_ID=0、CTRL_MODE=3。
 * 原生速度模式命令ID为0x205，反馈标准帧ID为0x000。 */
#define GIMBAL_DIRECT_YAW_DM_NATIVE_SPEED 1
#define GIMBAL_DIRECT_YAW_FEEDBACK_ID 0x000U
#define GIMBAL_DIRECT_YAW_STATE_COMMAND_PERIOD_MS 100U
/* DM-J4310反馈可能低于1 kHz，单独放宽超时，避免短暂抖动触发失能。 */
#define GIMBAL_DIRECT_YAW_FEEDBACK_TIMEOUT_MS 50U
/* 普通控制时右摇杆水平量直接映射为DM-J4310速度；回中死区内为0。 */
#define GIMBAL_DIRECT_YAW_RC_MAX_SPEED 5.0f
#define GIMBAL_DIRECT_YAW_RC_DEADZONE 30.0f
#define GIMBAL_DIRECT_YAW_RC_MAX_INPUT 660.0f
#define GIMBAL_DIRECT_YAW_PLATFORM_SIGN \
    (CHASSIS_GIMBAL_YAW_SIGN * GIMBAL_DIRECT_YAW_DIRECTION)
/* 大Yaw手动模式直接给速度；只有INIT/自瞄使用位置环。 */
#define GIMBAL_DIRECT_YAW_INIT_MAX_SPEED 1.0f
#define GIMBAL_DIRECT_YAW_AIM_MAX_SPEED 2.0f
#define GIMBAL_DIRECT_YAW_INIT_TOLERANCE_RAD 0.052359878f
#define GIMBAL_DIRECT_YAW_INIT_STOP_RATE 0.50f
#define GIMBAL_DIRECT_YAW_INIT_SETTLE_MS 50U
/* 自瞄由右键显式接管；PcAimResult.yaw按当前视线误差解释。 */
#define GIMBAL_DIRECT_YAW_AUTO_AIM_RIGHT_MOUSE 1
#define GIMBAL_DIRECT_YAW_PC_YAW_IS_ERROR 1

//physical parameters ---------------------
#define GIMBAL_UPPER_LIMIT_PITCH (0.3f)
#define GIMBAL_LOWER_LIMIT_PITCH (-0.5f)

//电机角度中值设置
#define GIMBAL_DIRECT_PITCH_MID (2.3731f)  //云台初始化正对齐的时候使用的pitch轴正中心量
#define GIMBAL_DIRECT_YAW_MID  (-0.0859029293f) // DM-J4310输出轴实测机械零位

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

//PITCH ANGLE
#define KP_GIMBAL_PITCH_ANGLE (25.0f)  //4.5
#define KI_GIMBAL_PITCH_ANGLE (0.0f)
#define KD_GIMBAL_PITCH_ANGLE (3.0f)  //3.0
#define MAX_IOUT_GIMBAL_PITCH_ANGLE (1.0f)
#define MAX_OUT_GIMBAL_PITCH_ANGLE (15.0f)
//VELOCITY:角速度
#define KP_GIMBAL_PITCH_VELOCITY (3500.0f)  //1200
#define KI_GIMBAL_PITCH_VELOCITY (30.0f)
#define KD_GIMBAL_PITCH_VELOCITY (50.0f)
#define MAX_IOUT_GIMBAL_PITCH_VELOCITY (10000.0f)
#define MAX_OUT_GIMBAL_PITCH_VELOCITY (30000.0f)

/*-------------------- Shoot --------------------*/
//physical parameters ---------------------
#define FRIC_RADIUS 0.03f              // (m)摩擦轮半径
#define BULLET_NUM 8                   // 定义拨弹盘容纳弹丸个数
#define GUN_NUM 1                      // 定义枪管个数（一个枪管2个摩擦轮）
#define TRIGGER_REDUCTION_RATIO 1.0f   // 定义英雄电机到拨弹盘的齿轮减速比

/*MOTOR paramters --------------------*/

//电机种类
#define TRIGGER_MOTOR_TYPE ((MotorType_e)DJI_M2006)
#define FRIC_MOTOR_TYPE ((MotorType_e)DJI_M3508)

//电机ID
#define TRIGGER_MOTOR_ID 8
#define FRIC_MOTOR_R_ID 6
#define FRIC_MOTOR_L_ID 5

//电机can口
#define TRIGGER_MOTOR_CAN 1
#define FRIC_MOTOR_R_CAN 1
#define FRIC_MOTOR_L_CAN 1

//电机std_id
#define STD_ID 0x1FF
//单环拨弹速度
#define TRIGGER_SPEED               (700.0f)
//摩擦轮速度
#define FRIC_R_SPEED                  (686.0f) 
#define FRIC_L_SPEED                  (-686.0f) 
#define FRIC_SPEED_LIMIT            (550.0f) 

/*ECD parameters------------*/
//电机反馈码盘值范围
#define HALF_ECD_RANGE              4096
#define ECD_RANGE                   8191

//电机rpm 变化成 旋转速度的比例
#define MOTOR_RPM_TO_SPEED          0.00290888208665721596153948461415f
#define MOTOR_ECD_TO_ANGLE          0.000021305288720633905968306772076277f
#define FULL_COUNT                  18

/*BLOCK&REVERSE parameters------------*/

//初版   看门狗防堵转
#define BLOCK_TRIGGER_SPEED         5.0f
#define BLOCK_TIME                  1000
#define REVERSE_TIME                1250
#define REVERSE_SPEED               (-20.0f) 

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

#define SHOOT_HEAT_REMAIN_VALUE     70

#endif /* INCLUDED_ROBOT_PARAM_H */
