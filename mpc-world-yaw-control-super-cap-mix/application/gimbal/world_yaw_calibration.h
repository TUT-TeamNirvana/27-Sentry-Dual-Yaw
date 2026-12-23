#ifndef WORLD_YAW_CALIBRATION_H
#define WORLD_YAW_CALIBRATION_H
#include "world_yaw.h"
#include "world_pitch.h"
#include "robot_param.h"

/*
 * 视觉 MPC 前馈契约（VisionToGimbal mode 1/2）：
 *   单位 SI：angle rad / vel rad/s / acc rad/s²；pitch τ_ff = j_pitch * a_ff (N·m)
 *   符号同号：yaw 左+；pitch 下+上-；pitch vel/acc 与位置同走 SIGN，
 *            Lingzu 再统一 * IMU_TO_JOINT（电机抬头=+）
 *   世界系：小 Yaw IMU；断流 200 ms / mode0·3 清 vel·acc FF
 *   视觉 ADMM 标称 max_yaw_acc=8、max_pitch_acc=6；此处 world_accel_max 略留裕度兜底
 *
 * j_yaw / j_pitch 直接吃 robot_param 的 YAW/PITCH_ACC_FF_KA：
 *   j_yaw   — GM6020 电压单位/(rad/s²)（非 CAD kg·m²；CAD J_yaw≈0.041）
 *   j_pitch — N·m/(rad/s²)；CAD J_pitch≈0.022，实车 ka 可按 0.5·J 起调
 * yaw/pitch kv 在 ApplyVisionCommand 用 YAW/PITCH_VEL_FF_KV 分别缩放。
 */
#ifndef DOUBLE_YAW_WORLD_CONFIG
#define DOUBLE_YAW_WORLD_CONFIG                         \
    {                                                   \
        .calibrated = true,                             \
        .angle_kp = 20.0f,                              \
        .speed_kp = 3500.0f,                            \
        .speed_ki = 250.0f,                             \
        .integral_max = 2200.0f,                        \
        .voltage_max = 20000.0f,                        \
        .world_rate_max = 7.5f,                         \
        .world_accel_max = 60.0f,                       \
        .brake_accel = 20.0f,                           \
        .joint_limit = 1.22173048f,                     \
        .joint_margin = 0.10f,                          \
        .j_yaw = DOUBLE_YAW_VISION_YAW_ACC_FF_KA,       \
        .yaw_k = 0.0f,                                  \
    }
#endif
static const WorldYawConfig double_yaw_world_config = DOUBLE_YAW_WORLD_CONFIG;

/* Pitch：MPC 角/速/加速 → rate_cmd + j_pitch*accel 力矩前馈；重力在灵足 MIT 里另加。
 * 到硬限清出界 rate/acc FF。死区仅 quiet hold（world_pitch.c）。 */
#ifndef DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN
#define DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN (1.0f) /* 与 world_yaw.c 默认值一致 */
#endif
/* IMU 域俯仰硬限由关节软限位换算：IMU = SIGN·joint。
 * 关节范围不对称（如 [-0.599, +0.492]），IMU 域也必须不对称，否则一侧被截断。 */
#define DOUBLE_YAW_PITCH_IMU_MIN                                                    \
    ((DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN < 0.0f) ? -GIMBAL_UPPER_LIMIT_PITCH          \
                                                 : GIMBAL_LOWER_LIMIT_PITCH)
#define DOUBLE_YAW_PITCH_IMU_MAX                                                    \
    ((DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN < 0.0f) ? -GIMBAL_LOWER_LIMIT_PITCH          \
                                                 : GIMBAL_UPPER_LIMIT_PITCH)
#ifndef DOUBLE_YAW_WORLD_PITCH_CONFIG
#define DOUBLE_YAW_WORLD_PITCH_CONFIG                   \
    {                                                   \
        .calibrated = true,                             \
        .angle_kp = 12.0f,                              \
        .world_rate_max = 6.5f,                         \
        .world_accel_max = 30.0f,                       \
        .imu_min = DOUBLE_YAW_PITCH_IMU_MIN,            \
        .imu_max = DOUBLE_YAW_PITCH_IMU_MAX,            \
        .joint_margin = 0.080f,                         \
        .j_pitch = DOUBLE_YAW_VISION_PITCH_ACC_FF_KA,   \
    }
#endif
static const WorldPitchConfig double_yaw_world_pitch_config = DOUBLE_YAW_WORLD_PITCH_CONFIG;
#endif
