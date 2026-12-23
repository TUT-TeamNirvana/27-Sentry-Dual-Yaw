/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       chassis_omni.c/h
  * @brief      全向轮底盘控制器。
  * @note       包括初始化，目标量更新、状态量更新、控制量计算与直接控制量的发送
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0   2025.03.03      Harry_Wong        1.重新构建全向轮底盘代码，完成基础控制
  *  V1.1.0   2025.11.05       CJH              1. 完成底盘与云台协同控制
  *                                             2. 完成底盘键鼠控制
  *                                             3. 修正全向轮解算的错误
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
*/
#include "robot_param.h"
#if (CHASSIS_TYPE == CHASSIS_OMNI_WHEEL)
#ifndef CHASSIS_OMNI_H
#define CHASSIS_OMNI_H
#include "motor.h"
#include "chassis.h"
#include "pid.h"
#include "remote_control.h"
#include "struct_typedef.h"
/*-------------------- Structural definition --------------------*/
typedef enum {
    CHASSIS_LOCK,      //底盘锁定，所有轮子速度设定为0
    CHASSIS_NO_FOLLOW, //底盘不跟随云台，平移方向仍以云台坐标系为准
    CHASSIS_SPIN,      //小陀螺模式
} ChassisMode_e;

/**
 * @brief  底盘轮子PID
 */
 typedef struct
{
    pid_type_def wheel_velocity[4];//麦轮速度解算PID

    pid_type_def body_velocity[2]; // Vx/Vy外环PI，输出速度修正m/s
    pid_type_def yaw_rate; // IMU整车角速度外环，输出Wz修正rad/s
    pid_type_def heading; // 航向角外环，输出目标角速度rad/s
} PID_t;   

/**
 * @brief  底盘期望
 */
typedef struct
{
    float vx;
    float vy;
    float wz;
} Reference_t;

/**
 * @brief  底盘数据结构体
 * @note   底盘坐标使用右手系，前进方向为x轴，左方向为y轴，上方向为z轴
 */
typedef struct
{
    const RC_ctrl_t * rc;  // 底盘使用的遥控器指针
    ChassisMode_e mode;    // 底盘模式

    /*-------------------- Motors --------------------*/
    Motor_s wheel[4];  //底盘电机

    /*-------------------- Values --------------------*/
    Reference_t reference; 
    Reference_t reference_rc;
    Reference_t feedback_body, feedback_body_filtered; // 轮速反算的原始/外环滤波车体速度

    fp32 feedback[4];
    fp32 set[4];

    fp32 yaw_delta;

    uint16_t x_time;
    uint16_t y_time;
    uint8_t spin_flag;
    uint8_t shift_flag;

    uint8_t sc_flag;
    uint32_t f_flag;
} Chassis_s;

/* Watch/RTT：四轮速度、Vx/Vy、IMU角速度和松杆航向保持。 */
typedef struct {
    float yaw_requested, yaw_measured, yaw_correction, yaw_integral, heading_error;
    float heading_target, heading_actual; // rad，目标仅heading_hold时有效
    float heading_rate; // rad/s，航向外环输出，未保持时为0
    float raw_wheel_speed[4];
    float body_vx, body_vy, body_wz;
    float body_vx_correction, body_vy_correction;
    uint8_t body_limited, body_valid;
    uint8_t heading_hold, output_limited;
    uint8_t yaw_limited;
} ChassisControlDebug_t;
extern ChassisControlDebug_t chassis_control_debug;
extern float chassis_body_kalman_debug[2][2]; // Vx、Vy的K和P，P单位(m/s)^2


typedef enum {
    CHASSIS_STOP_INITIALIZING, CHASSIS_STOP_WAIT_DISABLE, CHASSIS_STOP_WAIT_NEUTRAL,
    CHASSIS_STOP_SWITCH, CHASSIS_STOP_REMOTE, CHASSIS_STOP_MOTOR,
    CHASSIS_STOP_CAN_TX, CHASSIS_STOP_TIMING, CHASSIS_STOP_CONFIG, CHASSIS_STOP_IMU, CHASSIS_STOP_NONE
} ChassisStopReason_e;
typedef struct {
    uint8_t initialized, armed, remote_online, motors_online, imu_ready;
    ChassisMode_e mode;
    ChassisStopReason_e reason;
    uint32_t last_update_ms;
} ChassisStatus_t;
/* LED/调试使用一致的发布快照；不能直接读写控制任务的chassis。 */
bool ChassisReadStatus(ChassisStatus_t *status);

extern void ChassisInit(void);

extern void ChassisSetMode(void);

extern void ChassisObserver(void);

extern void ChassisReference(void);

extern void ChassisConsole(void);

extern void ChassisSendCmd(void);

#endif 
#endif 
