#ifndef WORLD_YAW_H
#define WORLD_YAW_H

#include <stdbool.h>
#include <stdint.h>
#include "pid.h"

/* World-frame yaw tracker for GM6020 voltage mode.
 *
 * Control law follows QDU-Robomaster/Gimbal Solve() (torque form adapted to
 * voltage units used by this board):
 *   target_omega = angle_kp * angle_error + mpc_rate
 *   output = rate_PID(target_omega, imu_rate)
 *          + j_yaw * mpc_accel
 *          + j_yaw * d(target_omega)/dt
 *          + yaw_k * motor_rate
 *
 * Same structure as Horizon IMU cascade (angle -> rate) with explicit
 * vision/MPC first- and second-derivative feedforward. */
#define WORLD_YAW_REFERENCE_MAX_AGE_MS 30U
#define WORLD_YAW_RECOVERY_FRAMES 3U
/* 惯性前馈电压上限，防止视觉异常 accel / 换向尖峰打满 6020。 */
#ifndef WORLD_YAW_INERTIA_FF_MAX
#define WORLD_YAW_INERTIA_FF_MAX 1500.0f
#endif
typedef struct {
    float yaw, yaw_rate, pitch, pitch_rate, platform_yaw, joint_jacobian;
    float pitch_yaw_offset;
} WorldYawPose;
typedef struct {
    bool calibrated;
    float angle_kp, speed_kp, speed_ki, integral_max, voltage_max;
    float world_rate_max, world_accel_max, brake_accel;
    float joint_limit, joint_margin;
    /* QDU-style: inertia gain (voltage units per rad/s^2) and motor-rate damping. */
    float j_yaw, yaw_k;
} WorldYawConfig;
typedef struct {
    uint32_t now_ms, received_ms, frame;
    float dt, angle, rate, accel, joint_angle, joint_rate;
    bool command_valid, feedback_valid;
    WorldYawPose pose;
} WorldYawInput;
typedef enum {
    WORLD_YAW_UNCALIBRATED, WORLD_YAW_BAD_FEEDBACK, WORLD_YAW_ACQUIRING,
    WORLD_YAW_TRACKING, WORLD_YAW_HOLDING, WORLD_YAW_LIMITED
} WorldYawStatus;
typedef struct {
    pid_type_def speed_pid;
    uint32_t last_frame, last_received_ms;
    unsigned good_frames;
    bool initialized, seen_frame, had_tracking, holding;
    float hold_angle, hold_rate, last_rate_target;
} WorldYawState;
typedef struct {
    bool valid, tracking, holding, limited, fire_allowed;
    WorldYawStatus status;
    float voltage, angle_reference, rate_reference, accel_reference;
    float world_rate_target, relative_rate_reference;
    float damping_ff, inertia_ff;
} WorldYawOutput;

bool WorldYawObserve(const float solver_q[4], const float solver_gyro[3],
                     float pitch_joint, float small_joint, WorldYawPose *out);
bool WorldYawConfigValid(const WorldYawConfig *config);
void WorldYawReset(WorldYawState *state);
void WorldYawStep(WorldYawState *state, const WorldYawConfig *config,
                  const WorldYawInput *input, WorldYawOutput *out);
#endif
