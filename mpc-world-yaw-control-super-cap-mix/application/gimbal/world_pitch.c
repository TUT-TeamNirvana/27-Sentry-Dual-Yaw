#include "world_pitch.h"

#include <math.h>
#include <string.h>

static float clamp(float x, float lo, float hi) { return fmaxf(lo, fminf(x, hi)); }

bool WorldPitchConfigValid(const WorldPitchConfig *c)
{
    if (!c || !c->calibrated) return false;
    if (!isfinite(c->angle_kp) || c->angle_kp <= 0) return false;
    if (!isfinite(c->world_rate_max) || c->world_rate_max <= 0) return false;
    if (!isfinite(c->world_accel_max) || c->world_accel_max <= 0) return false;
    if (!isfinite(c->imu_min) || !isfinite(c->imu_max) ||
        c->imu_min >= 0.0f || c->imu_max <= 0.0f)
        return false;
    if (!isfinite(c->joint_margin) || c->joint_margin <= 0 ||
        c->joint_margin >= fminf(-c->imu_min, c->imu_max))
        return false;
    return isfinite(c->j_pitch) && c->j_pitch >= 0;
}

void WorldPitchReset(WorldPitchState *s)
{
    if (s) memset(s, 0, sizeof(*s));
}

static bool input_valid(const WorldPitchInput *in)
{
    if (!in || !in->feedback_valid || !isfinite(in->dt) || in->dt <= 0 || in->dt > 0.03f)
        return false;
    return isfinite(in->imu_pitch) && isfinite(in->imu_pitch_rate);
}

void WorldPitchStep(WorldPitchState *s, const WorldPitchConfig *c,
                    const WorldPitchInput *in, WorldPitchOutput *o)
{
    if (!o) return;
    memset(o, 0, sizeof(*o));
    o->status = WORLD_PITCH_UNCALIBRATED;
    if (!s) return;
    if (!WorldPitchConfigValid(c)) {
        WorldPitchReset(s);
        return;
    }
    o->status = WORLD_PITCH_BAD_FEEDBACK;
    if (!input_valid(in)) {
        WorldPitchReset(s);
        return;
    }
    if (in->command_valid &&
        (!isfinite(in->angle) || !isfinite(in->rate) || !isfinite(in->accel))) {
        WorldPitchReset(s);
        return;
    }
    if (!s->initialized) {
        s->initialized = true;
        s->last_rate_target = in->imu_pitch_rate;
    }

    const uint32_t age = in->now_ms - in->received_ms;
    const bool fresh = in->command_valid && age < WORLD_PITCH_REFERENCE_MAX_AGE_MS;
    if (fresh) {
        if (!s->seen_frame || in->frame != s->last_frame) {
            if (!s->seen_frame ||
                (uint32_t)(in->received_ms - s->last_received_ms) >=
                    WORLD_PITCH_REFERENCE_MAX_AGE_MS)
                s->good_frames = 0;
            if (s->good_frames < WORLD_PITCH_RECOVERY_FRAMES) s->good_frames++;
            s->last_frame = in->frame;
            s->last_received_ms = in->received_ms;
            s->seen_frame = true;
        }
    } else {
        s->good_frames = 0;
    }
    o->tracking = fresh && s->good_frames >= WORLD_PITCH_RECOVERY_FRAMES;

    if (o->tracking) {
        /* 仅外推最近 30ms（覆盖正常 64~100Hz 帧间隔与 1 帧抖动），避免上位机偶发卡顿时外推甩飞。 */
        const float t = clamp(age * 0.001f, 0.0f, 0.030f);
        const float rate =
            clamp(in->rate, -c->world_rate_max, c->world_rate_max);
        const float accel =
            clamp(in->accel, -c->world_accel_max, c->world_accel_max);
        const float angle = clamp(in->angle, c->imu_min, c->imu_max);
        if (fabsf(in->rate - rate) > 1e-5f || fabsf(in->accel - accel) > 1e-5f ||
            fabsf(in->angle - angle) > 1e-5f)
            o->limited = true;
        /* 日志见视觉 pitch=-945 mrad（远超硬限）→ 必须先夹角再外推。 */
        o->angle_reference =
            clamp(angle + rate * t + 0.5f * accel * t * t,
                  c->imu_min, c->imu_max);
        o->rate_reference = rate + accel * t;
        o->accel_reference = accel;
        s->had_tracking = true;
        s->holding = false;
    } else {
        o->status = WORLD_PITCH_ACQUIRING;
        /* 未锁定前保持当前 IMU 姿态闭环，避免 valid=0 → 关节/IMU 模式硬切咔哒。 */
        if (!s->had_tracking) {
            o->angle_reference = in->imu_pitch;
            o->rate_reference = in->imu_pitch_rate;
            o->accel_reference = 0.0f;
            o->holding = true;
        } else {
            if (!s->holding) {
                s->hold_angle = in->imu_pitch;
                s->hold_rate = in->imu_pitch_rate;
                s->holding = true;
            }
            const float previous = s->hold_rate;
            s->hold_rate += clamp(-s->hold_rate, -c->world_accel_max * in->dt,
                                  c->world_accel_max * in->dt);
            s->hold_angle += 0.5f * (previous + s->hold_rate) * in->dt;
            o->angle_reference = s->hold_angle;
            o->rate_reference = s->hold_rate;
            o->accel_reference = (s->hold_rate - previous) / in->dt;
            o->holding = true;
        }
    }

    /* hold 路径也夹角；vel/acc 再夹一次进级联。 */
    o->angle_reference =
        clamp(o->angle_reference, c->imu_min, c->imu_max);
    o->rate_reference =
        clamp(o->rate_reference, -c->world_rate_max, c->world_rate_max);
    if (fabsf(o->accel_reference) > c->world_accel_max) {
        o->accel_reference =
            clamp(o->accel_reference, -c->world_accel_max, c->world_accel_max);
        o->limited = true;
    }

    /* 限位出界方向：清零 vel_ff/acc_ff（进而清 torque_ff），避免与限位打架。 */
    if (in->imu_pitch >= c->imu_max - 1e-5f) {
        if (o->rate_reference > 0.0f) o->rate_reference = 0.0f;
        if (o->accel_reference > 0.0f) o->accel_reference = 0.0f;
        o->limited = true;
    } else if (in->imu_pitch <= c->imu_min + 1e-5f) {
        if (o->rate_reference < 0.0f) o->rate_reference = 0.0f;
        if (o->accel_reference < 0.0f) o->accel_reference = 0.0f;
        o->limited = true;
    }

    o->imu_error = o->angle_reference - in->imu_pitch;
    /* 死区只用于松杆/准静止 hold，避免 AIM 小误差被吃掉（日志 err~9~15 却 rcmd≈0）。 */
    float err_cmd = o->imu_error;
    const bool quiet = fabsf(o->rate_reference) < 0.05f &&
                       fabsf(o->accel_reference) < 0.5f;
    if (quiet) {
        if (fabsf(err_cmd) <= WORLD_PITCH_ERROR_DEADBAND_RAD)
            err_cmd = 0.0f;
        else
            err_cmd -= (err_cmd > 0.0f ? WORLD_PITCH_ERROR_DEADBAND_RAD
                                       : -WORLD_PITCH_ERROR_DEADBAND_RAD);
    }
    const float requested =
        o->rate_reference + c->angle_kp * err_cmd;
    float target = clamp(requested, -c->world_rate_max, c->world_rate_max);
    if (fabsf(target - requested) > 1e-5f) o->limited = true;

    float ramped = s->last_rate_target +
                   clamp(target - s->last_rate_target, -c->world_accel_max * in->dt,
                         c->world_accel_max * in->dt);
    if (fabsf(ramped - target) > 1e-5f) o->limited = true;
    target = ramped;

    /* Soft approach then hard cut at |imu pitch| limit (high-rate safe). */
    if (target > 0.0f) {
        const float room = c->imu_max - in->imu_pitch;
        if (room <= 0.0f) {
            target = 0.0f;
            o->limited = true;
        } else if (room < c->joint_margin) {
            target *= room / c->joint_margin;
            o->limited = true;
        }
    } else if (target < 0.0f) {
        const float room = in->imu_pitch - c->imu_min;
        if (room <= 0.0f) {
            target = 0.0f;
            o->limited = true;
        } else if (room < c->joint_margin) {
            target *= room / c->joint_margin;
            o->limited = true;
        }
    }

    o->rate_cmd = target;
    o->torque_ff = clamp(c->j_pitch * o->accel_reference,
                          -WORLD_PITCH_TORQUE_FF_MAX_NM, WORLD_PITCH_TORQUE_FF_MAX_NM);
    if (!isfinite(o->rate_cmd) || !isfinite(o->torque_ff) || !isfinite(o->imu_error)) {
        memset(o, 0, sizeof(*o));
        o->status = WORLD_PITCH_BAD_FEEDBACK;
        WorldPitchReset(s);
        return;
    }
    s->last_rate_target = target;
    o->valid = true;
    o->status = o->limited ? WORLD_PITCH_LIMITED
                           : (o->tracking ? WORLD_PITCH_TRACKING : WORLD_PITCH_HOLDING);
}
