#include "world_yaw.h"
#include "robot_param.h"
#include <math.h>
#include <string.h>

/* 上板在 robot_param_omni_gimbal.h 里标定；下板不跑 pitch 关节环，缺省与上板同号。 */
#ifndef DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN
#define DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN (1.0f)
#endif

static const float pi = 3.14159265358979323846f;
static float wrap(float x) { return remainderf(x, 2.0f * pi); }
static float clamp(float x, float lo, float hi) { return fmaxf(lo, fminf(x, hi)); }
static void multiply(const float a[4], const float b[4], float o[4])
{
    o[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    o[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    o[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    o[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}
static float heading(const float q[4])
{
    return atan2f(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}

/* QDU Gimbal::JFeedforward — J * d(target_omega)/dt */
static float j_feedforward(float target_omega, float last_omega, float dt, float j_yaw)
{
    if (!(dt > 0.0f) || !isfinite(j_yaw)) return 0.0f;
    return j_yaw * (target_omega - last_omega) / dt;
}

bool WorldYawObserve(const float q[4], const float gyro[3],
                     float pitch_joint, float small_joint, WorldYawPose *out)
{
    if (!q || !gyro || !out) return false;
    memset(out, 0, sizeof(*out));
    if (!isfinite(pitch_joint) || !isfinite(small_joint)) return false;
    float norm = 0;
    for (unsigned i = 0; i < 4; i++) {
        if (!isfinite(q[i])) return false;
        norm += q[i] * q[i];
    }
    for (unsigned i = 0; i < 3; i++)
        if (!isfinite(gyro[i]) || fabsf(gyro[i]) > 35) return false;
    if (norm < 0.25f || norm > 2.25f) return false;
    /*
     * INS.q / gyro 已在 IMU_task 内经 BMI088 矩阵 + __BOARD_INSTALL_SPIN_MATRIX
     * 转到机械 FLU；不再做解算后的虚拟坐标乘转。
     */
    float m[4];
    const float inv = 1.0f / sqrtf(norm);
    for (unsigned i = 0; i < 4; i++) m[i] = q[i] * inv;
    const float roll = atan2f(2 * (m[0] * m[1] + m[2] * m[3]), 1 - 2 * (m[1] * m[1] + m[2] * m[2]));
    const float pitch = asinf(clamp(2 * (m[0] * m[2] - m[3] * m[1]), -1, 1));
    const float cp = cosf(pitch);
    if (fabsf(cp) < 0.5f) return false;
    out->yaw = heading(m);
    out->pitch = pitch;
    /* ZYX：ω 已在机械系。 */
    out->yaw_rate = (sinf(roll) * gyro[1] + cosf(roll) * gyro[2]) / cp;
    out->pitch_rate = cosf(roll) * gyro[1] - sinf(roll) * gyro[2];
    const float flu_pitch_joint = DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN * pitch_joint;
    const float undo_pitch[4] = {cosf(flu_pitch_joint / 2), 0, sinf(flu_pitch_joint / 2), 0};
    const float undo_small[4] = {cosf(small_joint / 2), 0, 0, -sinf(small_joint / 2)};
    float unpitched[4], platform[4];
    multiply(m, undo_pitch, unpitched);
    multiply(unpitched, undo_small, platform);
    out->pitch_yaw_offset = wrap(out->yaw - heading(unpitched));
    out->platform_yaw = heading(platform);
    out->joint_jacobian = cosf(roll) * cosf(flu_pitch_joint) / cp;
    return isfinite(out->yaw_rate) && out->joint_jacobian >= 0.5f;
}

bool WorldYawConfigValid(const WorldYawConfig *c)
{
    if (!c || !c->calibrated) return false;
    const float positive[] = {c->angle_kp, c->speed_kp, c->integral_max, c->voltage_max,
                              c->world_rate_max, c->world_accel_max, c->brake_accel,
                              c->joint_limit, c->joint_margin};
    for (unsigned i = 0; i < sizeof(positive) / sizeof(*positive); i++)
        if (!isfinite(positive[i]) || positive[i] <= 0) return false;
    /* j_yaw / yaw_k may start at 0 like QDU defaults; only require finite. */
    return isfinite(c->speed_ki) && c->speed_ki >= 0 && isfinite(c->j_yaw) &&
           c->j_yaw >= 0 && isfinite(c->yaw_k) && c->joint_margin < c->joint_limit &&
           c->joint_limit < pi;
}

void WorldYawReset(WorldYawState *s)
{
    if (s) memset(s, 0, sizeof(*s));
}

static bool input_valid(const WorldYawInput *in)
{
    if (!in || !in->feedback_valid || !isfinite(in->dt) || in->dt <= 0 || in->dt > 0.03f)
        return false;
    const float values[] = {in->pose.yaw, in->pose.yaw_rate, in->pose.pitch,
                            in->pose.platform_yaw, in->pose.joint_jacobian,
                            in->joint_angle, in->joint_rate};
    for (unsigned i = 0; i < sizeof(values) / sizeof(*values); i++)
        if (!isfinite(values[i])) return false;
    return in->pose.joint_jacobian >= 0.5f;
}

void WorldYawStep(WorldYawState *s, const WorldYawConfig *c, const WorldYawInput *in,
                  WorldYawOutput *o)
{
    if (!o) return;
    memset(o, 0, sizeof(*o));
    o->status = WORLD_YAW_UNCALIBRATED;
    if (!s) return;
    if (!WorldYawConfigValid(c)) {
        WorldYawReset(s);
        return;
    }
    o->status = WORLD_YAW_BAD_FEEDBACK;
    if (!input_valid(in)) {
        WorldYawReset(s);
        return;
    }
    if (in->command_valid &&
        (!isfinite(in->angle) || !isfinite(in->rate) || !isfinite(in->accel))) {
        WorldYawReset(s);
        return;
    }
    if (!s->initialized) {
        const PID_Config_t p = {
            .mode = PID_POSITION,
            .Kp = c->speed_kp,
            .Ki = c->speed_ki,
            .max_out = c->voltage_max,
            .max_iout = c->integral_max,
            .integral_limit = c->integral_max,
            .improve = PID_INTEGRAL_LIMIT | PID_CLAMP_ANTI_WINDUP | PID_TRAPEZOID_INTEGRAL};
        PID_config(&s->speed_pid, &p);
        s->initialized = true;
        s->last_rate_target = in->pose.yaw_rate;
    }

    const uint32_t age = in->now_ms - in->received_ms;
    const bool fresh = in->command_valid && age < WORLD_YAW_REFERENCE_MAX_AGE_MS;
    if (fresh) {
        if (!s->seen_frame || in->frame != s->last_frame) {
            if (!s->seen_frame ||
                (uint32_t)(in->received_ms - s->last_received_ms) >= WORLD_YAW_REFERENCE_MAX_AGE_MS)
                s->good_frames = 0;
            if (s->good_frames < WORLD_YAW_RECOVERY_FRAMES) s->good_frames++;
            s->last_frame = in->frame;
            s->last_received_ms = in->received_ms;
            s->seen_frame = true;
        }
    } else {
        s->good_frames = 0;
    }
    o->tracking = fresh && s->good_frames >= WORLD_YAW_RECOVERY_FRAMES;
    if (o->tracking) {
        /* 仅外推最近 30ms（覆盖正常 64~100Hz 帧间隔与 1 帧抖动），避免上位机偶发卡顿时外推甩飞。 */
        const float t = clamp(age * 0.001f, 0.0f, 0.030f);
        o->angle_reference = wrap(in->angle + in->rate * t + 0.5f * in->accel * t * t);
        o->rate_reference = in->rate + in->accel * t;
        o->accel_reference = in->accel;
        s->had_tracking = true;
        s->holding = false;
    } else {
        o->status = WORLD_YAW_ACQUIRING;
        /* 未锁定前不要输出 0 电压：按当前姿态闭环，避免进自瞄时 0→满幅咔哒。 */
        if (!s->had_tracking) {
            o->angle_reference = in->pose.yaw;
            o->rate_reference = in->pose.yaw_rate;
            o->accel_reference = 0.0f;
            o->holding = true;
        } else {
            if (!s->holding) {
                s->hold_angle = in->pose.yaw;
                s->hold_rate = in->pose.yaw_rate;
                s->holding = true;
            }
            const float previous = s->hold_rate;
            s->hold_rate +=
                clamp(-s->hold_rate, -c->world_accel_max * in->dt, c->world_accel_max * in->dt);
            s->hold_angle = wrap(s->hold_angle + 0.5f * (previous + s->hold_rate) * in->dt);
            o->angle_reference = s->hold_angle;
            o->rate_reference = s->hold_rate;
            o->accel_reference = (s->hold_rate - previous) / in->dt;
            o->holding = true;
        }
    }

    o->rate_reference =
        clamp(o->rate_reference, -c->world_rate_max, c->world_rate_max);
    const bool accel_clipped =
        fabsf(o->accel_reference) > c->world_accel_max + 1e-5f;
    o->accel_reference =
        clamp(o->accel_reference, -c->world_accel_max, c->world_accel_max);

    /* QDU: target_omega = angle_loop + first_derivative */
    const float requested =
        o->rate_reference + c->angle_kp * wrap(o->angle_reference - in->pose.yaw);
    float target = clamp(requested, -c->world_rate_max, c->world_rate_max);
    o->limited = accel_clipped || fabsf(target - requested) > 1e-5f;
    float ramped = s->last_rate_target +
                   clamp(target - s->last_rate_target, -c->world_accel_max * in->dt,
                         c->world_accel_max * in->dt);
    const bool accel_ramped = fabsf(ramped - target) > 1e-5f;
    target = ramped;

    const float jac = in->pose.joint_jacobian;
    const float platform_rate = in->pose.yaw_rate - jac * in->joint_rate;
    float relative = (target - platform_rate) / jac;
    const float max_joint = c->joint_limit - c->joint_margin;
    const float delay_distance = fabsf(in->joint_rate) * in->dt;
    const float pos = fmaxf(0, max_joint - in->joint_angle - delay_distance);
    const float neg = fmaxf(0, max_joint + in->joint_angle - delay_distance);
    const float safe =
        clamp(relative, -sqrtf(2 * c->brake_accel * neg), sqrtf(2 * c->brake_accel * pos));
    if (fabsf(safe - relative) > 1e-5f) {
        relative = safe;
        target = platform_rate + jac * relative;
        o->limited = true;
    }
    if (o->limited || accel_ramped)
        o->accel_reference = clamp((target - s->last_rate_target) / in->dt, -c->world_accel_max,
                                   c->world_accel_max);

    o->world_rate_target = target;
    o->relative_rate_reference = relative;
    /* QDU: ff = J*d(omega)/dt + J*target_ddot ; damping = yaw_k * motor_omega */
    o->inertia_ff = clamp(
        c->j_yaw * o->accel_reference +
            j_feedforward(target, s->last_rate_target, in->dt, c->j_yaw),
        -WORLD_YAW_INERTIA_FF_MAX, WORLD_YAW_INERTIA_FF_MAX);
    o->damping_ff = c->yaw_k * in->joint_rate;
    const float ff = o->inertia_ff + o->damping_ff;
    if (!isfinite(ff) || !isfinite(target) || !isfinite(o->angle_reference)) {
        memset(o, 0, sizeof(*o));
        o->status = WORLD_YAW_BAD_FEEDBACK;
        WorldYawReset(s);
        return;
    }

    const float old_i = s->speed_pid.Iout;
    float fb = PID_calc_dt(&s->speed_pid, in->pose.yaw_rate, target, in->dt);
    float voltage = fb + ff;
    if (fabsf(voltage) > c->voltage_max) {
        o->limited = true;
        if (voltage * (target - in->pose.yaw_rate) > 0) {
            fb -= s->speed_pid.Iout - old_i;
            s->speed_pid.Iout = old_i;
            voltage = fb + ff;
        }
    }
    o->voltage = clamp(voltage, -c->voltage_max, c->voltage_max);
    if (in->joint_angle >= c->joint_limit) {
        if (o->voltage > 0.0f) o->voltage = 0.0f;
        if (s->speed_pid.Iout > 0.0f) s->speed_pid.Iout = 0.0f;
        o->limited = true;
    } else if (in->joint_angle <= -c->joint_limit) {
        if (o->voltage < 0.0f) o->voltage = 0.0f;
        if (s->speed_pid.Iout < 0.0f) s->speed_pid.Iout = 0.0f;
        o->limited = true;
    }
    s->last_rate_target = target;
    o->valid = true;
    o->fire_allowed = o->tracking && !o->limited;
    o->status = o->limited ? WORLD_YAW_LIMITED
                           : (o->tracking ? WORLD_YAW_TRACKING : WORLD_YAW_HOLDING);
}
