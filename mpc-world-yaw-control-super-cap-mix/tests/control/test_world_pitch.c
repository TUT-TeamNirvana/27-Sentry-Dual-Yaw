#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "world_pitch.h"

static WorldPitchConfig config(void)
{
    return (WorldPitchConfig){
        .calibrated = true,
        .angle_kp = 4.0f,
        .world_rate_max = 2.0f,
        .world_accel_max = 200.0f,
        .imu_min = -0.45f,
        .imu_max = 0.45f,
        .joint_margin = 0.08f,
        .j_pitch = 0.0f,
    };
}

static WorldPitchInput input(uint32_t now)
{
    return (WorldPitchInput){
        .now_ms = now,
        .received_ms = now,
        .frame = now,
        .dt = 0.01f,
        .command_valid = true,
        .feedback_valid = true,
        .imu_pitch = 0.0f,
        .imu_pitch_rate = 0.0f,
        .angle = 0.0f,
        .rate = 0.0f,
        .accel = 0.0f,
    };
}

static void test_mpc_extrapolation_and_kp(void)
{
    WorldPitchConfig cfg = config();
    WorldPitchState state = {0};
    WorldPitchOutput out;
    WorldPitchInput in = input(100);
    in.rate = 1.0f;
    in.accel = 2.0f;
    for (unsigned i = 0; i < 3; i++) {
        in.now_ms = in.received_ms = in.frame = 100 + 10 * i;
        WorldPitchStep(&state, &cfg, &in, &out);
    }
    assert(out.tracking && out.valid);
    assert(fabsf(out.rate_reference - 1.0f) < 1e-5f);
    assert(fabsf(out.accel_reference - 2.0f) < 1e-5f);

    in.imu_pitch = -0.1f;
    in.now_ms = in.received_ms = in.frame = 140;
    WorldPitchStep(&state, &cfg, &in, &out);
    /* rate_cmd ≈ rate_ref + kp * (angle_ref - imu_pitch); angle_ref≈0 */
    assert(out.imu_error > 0.09f);
    assert(out.rate_cmd > 1.0f);
    assert(fabsf(out.torque_ff) < 1e-6f);

    in.now_ms = in.received_ms + 30;
    WorldPitchStep(&state, &cfg, &in, &out);
    assert(!out.tracking && out.holding);
}

static void test_rate_limit(void)
{
    WorldPitchConfig cfg = config();
    WorldPitchState state = {0};
    WorldPitchOutput out;
    WorldPitchInput in = input(100);
    in.angle = 0.5f;
    in.imu_pitch = -0.5f;
    for (unsigned i = 0; i < 3; i++) {
        in.now_ms = in.received_ms = in.frame = 100 + 10 * i;
        WorldPitchStep(&state, &cfg, &in, &out);
    }
    assert(out.limited);
    assert(fabsf(out.rate_cmd) <= cfg.world_rate_max + 1e-4f);
}

/* 低头硬限：出界 +rate/+acc 须清零，torque_ff 不得继续外推。 */
static void test_limit_clears_outbound_ff(void)
{
    WorldPitchConfig cfg = config();
    cfg.j_pitch = 0.25f;
    WorldPitchState state = {0};
    WorldPitchOutput out;
    WorldPitchInput in = input(100);
    in.angle = cfg.imu_max;
    in.rate = 1.0f;
    in.accel = 4.0f;
    in.imu_pitch = cfg.imu_max;
    for (unsigned i = 0; i < 3; i++) {
        in.now_ms = in.received_ms = in.frame = 100 + 10 * i;
        WorldPitchStep(&state, &cfg, &in, &out);
    }
    assert(out.limited && out.valid);
    assert(out.rate_reference <= 1e-6f);
    assert(out.accel_reference <= 1e-6f);
    assert(out.rate_cmd <= 1e-6f);
    assert(out.torque_ff <= 1e-6f);
}

int main(void)
{
    assert(WorldPitchConfigValid(&(WorldPitchConfig){0}) == false);
    test_mpc_extrapolation_and_kp();
    test_rate_limit();
    test_limit_clears_outbound_ff();
    puts("PASS world pitch: MPC extrapolate, IMU error cascade, rate/limit FF");
    return 0;
}
