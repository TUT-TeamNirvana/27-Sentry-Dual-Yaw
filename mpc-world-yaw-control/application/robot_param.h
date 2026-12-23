/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       robot_param.h
  * @brief      这里是机器人参数配置文件，包括底盘参数，物理参数等
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Mar-31-2024     Penguin         1. done
  *  V1.0.1     Apr-16-2024     Penguin         1. 添加云台和发射机构类型
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  */

#ifndef ROBOT_PARAM_H
#define ROBOT_PARAM_H


#include "board_config.h"
#include "robot_typedef.h"
#include "struct_typedef.h"

// 根据上下板角色开关自动导入对应的机器人参数配置文件
#if (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL)
#include "robot_param_omni_gimbal.h"
#else
#include "robot_param_omni_infantry.h"
#endif

// 选择机器人的各种类型
// 【遥控器类型】必须和实际硬件一致：
//   RC_DT7   = DJI DT7 / DBUS 接收机，18 字节帧，走 sbus_to_rc()
//   RC_ET08A = ET08A 等 SBUS 接收机，25 字节帧，走 Et08aSbusToRc()
// 判断依据（看日志）：lost 一直停在上电初值 15、sw 又能随拨杆变 —— 说明跑的是
// 18 字节分支（sbus_to_rc），这台接收机其实是 DT7/DBUS，要用 RC_DT7。
#define __RC_TYPE RC_DT7          // 遥控器类型
#define __DEVELOP 0                // 关闭开发测试任务
#define __DEBUG 0                  // 调试模式
#define __TUNING 0                 // 调参模式
#if (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL)
#define __MUSIC_ON 1               // 上板开启蜂鸣器任务（用于灵足电机掉线报警）
#define __OLED_ON 1                // 上板开启 I2C2 OLED 显示发弹量与视觉→发射耗时
#else
#define __MUSIC_ON 0               // 下板默认关闭音乐
#define __OLED_ON 0                // 下板默认关闭 OLED
#endif
#define __TUNING_MODE TUNING_NONE  // 调参模式
#define __HEAT_IMU 1  // 加热IMU(防止Debug时因断点导致pid失效产生过热，烧坏IMU)
#define __IMU_CONTROL_TEMPERATURE 35 // (度)IMU目标控制温度

/* 安装矩阵在解算前把陀螺/加速度旋到机体轴，解算四元数不再另乘旋转。
 * 上板实测：原 Rz(+90°) 下 --mode 1 --pitch -0.9 实测 rx pitch=-0.443 且物理低头，
 * 说明 +X 反向（差 180°）。绕 Z 再转 180° 得到 Rz(-90°)，
 * 使 +X = 枪管前方、+Y = 左、+Z = 上，FLU ZYX 低头为正 pitch、抬头为负。下板航向不跟着转。 */
#if (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL)
#define __BOARD_INSTALL_SPIN_MATRIX    \
{0.0f, 1.0f, 0.0f},                     \
{-1.0f, 0.0f, 0.0f},                    \
{0.0f, 0.0f, 1.0f}
#else
#define __BOARD_INSTALL_SPIN_MATRIX    \
{-1.0f, 0.0f, 0.0f},                    \
{0.0f, -1.0f, 0.0f},                    \
{0.0f, 0.0f, 1.0f}
#endif

// USB通信的部分选项
#define __USB_SEND_DEBUG 1  // 发送DEBUG数据

#ifndef __VIRTUAL_GIMBAL_FROM
#define __VIRTUAL_GIMBAL_FROM VG_FROM_NONE // 虚拟云台数据来源（用于云台底盘分离控制）
#endif

// 本板id
#ifndef __SELF_BOARD_ID
#define __SELF_BOARD_ID C_BOARD_DEFAULT
#endif

// 控制链路选择
#ifndef __CONTROL_LINK_RC
#define __CONTROL_LINK_RC CL_RC_DIRECT
#endif

#ifndef __CONTROL_LINK_KM
#define __CONTROL_LINK_KM CL_KM_RC
#endif

#ifndef __CONTROL_LINK_PS2
#define __CONTROL_LINK_PS2 CL_PS2_NONE
#endif

// 模块检查
#ifndef CHASSIS_TYPE
#define CHASSIS_TYPE CHASSIS_NONE
#endif

#ifndef GIMBAL_TYPE
#define GIMBAL_TYPE GIMBAL_NONE
#endif

#ifndef SHOOT_TYPE
#define SHOOT_TYPE SHOOT_NONE
#endif

#ifndef MECHANICAL_ARM_TYPE
#define MECHANICAL_ARM_TYPE MECHANICAL_ARM_NONE
#endif

#ifndef CUSTOM_CONTROLLER_TYPE
#define CUSTOM_CONTROLLER_TYPE CUSTOM_CONTROLLER_NONE
#endif

#ifndef SUP_CAP_ENABLE
#define SUP_CAP_ENABLE 0
#endif

#ifndef CHASSIS_POWER_LIMIT_ENABLE
#define CHASSIS_POWER_LIMIT_ENABLE 1
#endif

#ifndef SUP_CAP_CAN
#define SUP_CAP_CAN 2U
#endif

#ifndef SUP_CAP_COMMAND_PERIOD_MS
#define SUP_CAP_COMMAND_PERIOD_MS 20U
#endif

#ifndef SUP_CAP_FEEDBACK_TIMEOUT_MS
#define SUP_CAP_FEEDBACK_TIMEOUT_MS 100U
#endif

#ifndef SUP_CAP_DEFAULT_POWER_LIMIT
#define SUP_CAP_DEFAULT_POWER_LIMIT 37U
#endif

#ifndef SUP_CAP_DEFAULT_ENERGY_BUFFER
#define SUP_CAP_DEFAULT_ENERGY_BUFFER 50U
#endif

#ifndef SUP_CAP_TX_FAILURE_LIMIT
#define SUP_CAP_TX_FAILURE_LIMIT 3U
#endif

#ifndef REFEREE_COMM_ENABLE
#define REFEREE_COMM_ENABLE 1
#endif

#ifndef REFEREE_POWER_LIMIT_ENABLE
#define REFEREE_POWER_LIMIT_ENABLE 1
#endif

/* 视觉控制默认保留遥控器三重联锁；上板联调配置可显式关闭。 */
#ifndef VISION_REMOTE_INTERLOCK_ENABLE
#define VISION_REMOTE_INTERLOCK_ENABLE 1
#endif

/* Pitch 默认在反馈超时后停机重连；上板联调配置可显式关闭。 */
#ifndef PITCH_OFFLINE_PROTECTION_ENABLE
#define PITCH_OFFLINE_PROTECTION_ENABLE 1
#endif

#endif /* ROBOT_PARAM_H */
