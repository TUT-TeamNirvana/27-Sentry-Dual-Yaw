#ifndef WORLD_PITCH_H
#define WORLD_PITCH_H

#include <stdbool.h>
#include <stdint.h>

/* World-frame pitch tracker for EL05 MIT actuation.
 *
 * Outer loop uses Quaternion-EKF pitch / pitch_rate (not motor encoder):
 *   theta_ref = mpc_pitch + mpc_rate * t + 0.5 * mpc_accel * t^2
 *   omega_ref = mpc_rate + mpc_accel * t
 *   rate_cmd  = omega_ref + angle_kp * (theta_ref - imu_pitch)  (IMU frame)
 *   torque_ff = j_pitch * accel_ref                             (IMU frame)
 *
 * Lingzu maps both rate_cmd and torque_ff by IMU_TO_JOINT into joint/motor frame.
 * MIT then tracks rate; encoder is only the drive inner loop. */
#define WORLD_PITCH_REFERENCE_MAX_AGE_MS 30U
#define WORLD_PITCH_RECOVERY_FRAMES 3U
/* 松杆 hold 时 IMU 噪声 ~数 mrad；小于此值不进 P，避免 rcmd 空抖。 */
#ifndef WORLD_PITCH_ERROR_DEADBAND_RAD
#define WORLD_PITCH_ERROR_DEADBAND_RAD 0.008f
#endif
/* 视觉偶发超大 pitch_acc（日志见 20 rad/s²）时限制力矩前馈，避免顶满 EL05。 */
#ifndef WORLD_PITCH_TORQUE_FF_MAX_NM
#define WORLD_PITCH_TORQUE_FF_MAX_NM 1.5f
#endif

typedef struct {
    bool calibrated;
    float angle_kp;
    float world_rate_max;
    float world_accel_max;
    float imu_min;      /* IMU 俯仰硬限下限（负，rad）：关节侧对应一端软限位 */
    float imu_max;      /* IMU 俯仰硬限上限（正，rad）：关节侧对应另一端软限位 */
    float joint_margin; /* approach band: outbound rate scales to 0 */
    float j_pitch;      /* torque units per rad/s^2; bring-up starts at 0 */
} WorldPitchConfig;

typedef struct {
    uint32_t now_ms, received_ms, frame;
    float dt;
    float angle, rate, accel; /* MPC command */
    float imu_pitch, imu_pitch_rate;
    bool command_valid, feedback_valid;
} WorldPitchInput;

typedef enum {
    WORLD_PITCH_UNCALIBRATED,
    WORLD_PITCH_BAD_FEEDBACK,
    WORLD_PITCH_ACQUIRING,
    WORLD_PITCH_TRACKING,
    WORLD_PITCH_HOLDING,
    WORLD_PITCH_LIMITED
} WorldPitchStatus;

typedef struct {
    uint32_t last_frame, last_received_ms;
    unsigned good_frames;
    bool initialized, seen_frame, had_tracking, holding;
    float hold_angle, hold_rate, last_rate_target;
} WorldPitchState;

typedef struct {
    bool valid, tracking, holding, limited;
    WorldPitchStatus status;
    float angle_reference, rate_reference, accel_reference;
    float imu_error;
    float rate_cmd;
    float torque_ff;
} WorldPitchOutput;

bool WorldPitchConfigValid(const WorldPitchConfig *config);
void WorldPitchReset(WorldPitchState *state);
void WorldPitchStep(WorldPitchState *state, const WorldPitchConfig *config,
                    const WorldPitchInput *input, WorldPitchOutput *out);

#endif /* WORLD_PITCH_H */
