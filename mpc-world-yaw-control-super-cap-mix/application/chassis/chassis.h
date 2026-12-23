/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       chassis.c/h
  * @brief      底盘模块对外开放的接口函数
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Sep-18-2024     Penguin         1. done
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  */

#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdbool.h>
#include "robot_param.h"

#if CHASSIS_TYPE != CHASSIS_NONE

// void ChassisSetCali(void);
// void ChassisCmdCali(void);

#define rc_deadband_limit(input, output, dealine)          \
    {                                                      \
        if ((input) > (dealine) || (input) < -(dealine)) { \
            (output) = (input);                            \
        } else {                                           \
            (output) = 0;                                  \
        }                                                  \
    }

typedef enum __ChassisState {
    CHASSIS_STATE_NORNAL,  // 底盘正常状态
    CHASSIS_STATE_ERROR    // 底盘错误状态
} ChassisState_e;

/**
 * @brief 获取底盘状态（未启用）
 */
uint8_t ChassisGetStatus(void);

/**
 * @brief 获取底盘控制周期 (ms)
 */
uint32_t ChassisGetDuration(void);

/**
 * @brief 获取底盘坐标系下的速度vx (m/s)
 */
float ChassisGetSpeedVx(void);

/**
 * @brief 获取底盘坐标系下的速度vy (m/s)
 */
float ChassisGetSpeedVy(void);

/**
 * @brief 获取底盘坐标系下的速度wz (rad/s)
 */
float ChassisGetSpeedWz(void);

enum {
    CHASSIS_YAW_RATE_VALID = 1U << 0,
    CHASSIS_YAW_RATE_DEGRADED = 1U << 1,
    CHASSIS_YAW_RATE_DISAGREE = 1U << 2,
};

typedef struct {
    float yaw_rate_rad_s;
    float wheel_yaw_rate_rad_s;
    uint32_t sample_ms;
    uint8_t flags;
} ChassisYawRateEstimate_t;

/* IMU为正常角速度反馈，四轮编码器反解只用于一致性检查和IMU失效降级。 */
bool ChassisReadYawRateEstimate(ChassisYawRateEstimate_t *out);

#endif  // CHASSIS_TYPE
#endif  // CHASSIS_H
/*------------------------------ End of File ------------------------------*/
