#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "world_pitch.h"

/* 不对称硬限：IMU 域 [-0.492, +0.599]，对应关节 [-0.599, +0.492]（IMU = -joint）。 */
static WorldPitchConfig asym_config(void)
{
    return (WorldPitchConfig){
        .calibrated = true,
        .angle_kp = 4.0f,
        .world_rate_max = 2.0f,
        .world_accel_max = 200.0f,
        .imu_min = -0.492f,
        .imu_max = 0.599f,
        .joint_margin = 0.08f,
        .j_pitch = 0.0f,
    };
}

static WorldPitchInput input_at(uint32_t now, float angle, float imu_pitch)
{
    return (WorldPitchInput){
        .now_ms = now,
        .received_ms = now,
        .frame = now,
        .dt = 0.01f,
        .angle = angle,
        .rate = 0.0f,
        .accel = 0.0f,
        .imu_pitch = imu_pitch,
        .imu_pitch_rate = 0.0f,
        .command_valid = true,
        .feedback_valid = true,
    };
}

static void step_tracking(WorldPitchState *state, const WorldPitchConfig *cfg,
                          float angle, float imu_pitch, WorldPitchOutput *out)
{
    for (unsigned i = 0; i < 3; i++) {
        WorldPitchInput in = input_at(100 + 10 * i, angle, imu_pitch);
        WorldPitchStep(state, cfg, &in, out);
    }
}

static void test_config_validity(void)
{
    WorldPitchConfig cfg = asym_config();
    assert(WorldPitchConfigValid(&cfg));
    cfg.imu_min = 0.1f;
    assert(!WorldPitchConfigValid(&cfg));
    cfg = asym_config();
    cfg.imu_max = -0.1f;
    assert(!WorldPitchConfigValid(&cfg));
    cfg = asym_config();
    cfg.joint_margin = 0.5f; /* 大于较小一侧限位（0.492） */
    assert(!WorldPitchConfigValid(&cfg));
}

/* 下压侧（IMU 正向）应可到 +0.599，而不是被对称的 0.492 截断。 */
static void test_positive_side_reaches_full_limit(void)
{
    WorldPitchConfig cfg = asym_config();
    WorldPitchState state = {0};
    WorldPitchOutput out;
    step_tracking(&state, &cfg, 0.58f, 0.55f, &out);
    assert(out.valid && out.tracking);
    assert(fabsf(out.angle_reference - 0.58f) < 1e-5f); /* 0.58 在 +0.599 之内，不能被截到 0.492 */
    assert(fabsf(out.rate_reference) < 1e-5f);
}

/* 上抬侧（IMU 负向）以 -0.492 为界。 */
static void test_negative_side_clamped_at_its_limit(void)
{
    WorldPitchConfig cfg = asym_config();
    WorldPitchState state = {0};
    WorldPitchOutput out;
    step_tracking(&state, &cfg, -0.6f, -0.2f, &out);
    assert(out.valid && out.limited);
    assert(fabsf(out.angle_reference - (-0.492f)) < 1e-5f);
}

/* 到正向硬限（+0.599）时，正向 rate/acc 必须清零。 */
static void test_positive_hard_stop_clears_outbound_ff(void)
{
    WorldPitchConfig cfg = asym_config();
    cfg.j_pitch = 0.25f;
    WorldPitchState state = {0};
    WorldPitchOutput out;
    WorldPitchInput in = input_at(100, cfg.imu_max, cfg.imu_max);
    in.rate = 1.0f;
    in.accel = 4.0f;
    for (unsigned i = 0; i < 3; i++) {
        in.now_ms = in.received_ms = in.frame = 100 + 10 * i;
        WorldPitchStep(&state, &cfg, &in, &out);
    }
    assert(out.limited && out.valid);
    assert(out.rate_reference <= 1e-6f);
    assert(out.accel_reference <= 1e-6f);
    assert(out.rate_cmd <= 1e-6f);
}

int main(void)
{
    test_config_validity();
    test_positive_side_reaches_full_limit();
    test_negative_side_clamped_at_its_limit();
    test_positive_hard_stop_clears_outbound_ff();
    puts("PASS world pitch limits: asymmetric IMU hard stops and config validity");
    return 0;
}
