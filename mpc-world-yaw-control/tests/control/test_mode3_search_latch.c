/* Mode 3 搜索防多相机叠加重锁 + 平方根制动防过冲单元测试（独立新建，不动既有测试与主干）。
 * 覆盖：
 *   1. 90° 大角度转向期间不断涌入其他副相机冲突帧（+40°、+25°、-60° 及带余速穿越 8°）：
 *      中途绝不重锁叠加到 search_world_goal，过冲 < 3.5°；
 *   2. 到位停稳后 < 120ms 窗口内忽略旧延迟帧；>= 120ms 停稳后可正常重锁新目标（含静止与 5 rad/s 小陀螺旋转场景）；
 *   3. 180° 大角度转向开启 KP=9.0 + 10.0 rad/s^2 平方根制动包络，过冲 < 3.5°，且小误差 (0.1 rad) 仍保持全额 KP=9.0；
 *   4. Mode 3 切回 Mode 1 时立即清零 search_latched / search_world_goal_valid / search_settle_timing，
 *      且 BigYawStepControl 对 NaN/Inf 输入安全拦截。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define PC_LINK_ENABLE 1
#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "world_yaw.h"
#include "world_pitch.h"
#define DOUBLE_YAW_WORLD_CONFIG {.calibrated=true,.angle_kp=5,.speed_kp=100,.speed_ki=10, \
    .integral_max=100,.voltage_max=1000,.world_rate_max=4,.world_accel_max=10, \
    .brake_accel=10,.joint_limit=1.22173048f,.joint_margin=0.08726646f,.j_yaw=20,.yaw_k=0}
#include "../../application/gimbal/double_yaw_control.c"
#include "../../application/gimbal/world_yaw.c"
#include "../../components/controller/pid.c"

uint32_t DWT_GetCycleCount(void) { return 0U; }
float DWT_GetDeltaT(uint32_t *value) { (void)value; return 0.002f; }
float LingzuPitchJointPosition(void) { return 0.0f; }
uint32_t HAL_GetTick(void) { return double_yaw.now; }
bool WorldPitchConfigValid(const WorldPitchConfig *c)
{
    return c && c->calibrated && c->angle_kp > 0.0f && c->joint_margin > 0.0f;
}
void WorldPitchReset(WorldPitchState *s)
{
    if (s != NULL) memset(s, 0, sizeof(*s));
}
void WorldPitchStep(WorldPitchState *s, const WorldPitchConfig *c,
                    const WorldPitchInput *in, WorldPitchOutput *o)
{
    (void)s;
    (void)c;
    (void)in;
    if (o != NULL) memset(o, 0, sizeof(*o));
}

static void ResetMode3Rig(float start_world_rad, float chassis_rate_rad_s)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    memset(&big_yaw, 0, sizeof(big_yaw));
    double_yaw.rc_online = true;
    double_yaw.init_complete = true;
    double_yaw.active = true;
    double_yaw.was_active = true;
    double_yaw.command_valid = true;
    double_yaw.timing_ok = true;
    double_yaw.dt = 0.002f;
    double_yaw.now = 1000U;
    double_yaw.rc.rc.s[RC_SW_LEFT] = RC_SW_MID;
    double_yaw.rc.mouse.press_r = 1;
    double_yaw.pc.online = true;
    double_yaw.pc.command_valid = true;
    double_yaw.pc.command.mode = SP_VISION_SEARCH;
    double_yaw.pc.command.big_yaw_pitch = 0.0f;
    double_yaw.world_pose_valid = true;
    double_yaw.world_pose.joint_jacobian = 1.0f;
    double_yaw.world_pose.platform_yaw = start_world_rad;
    big_yaw.debug.initialized = true;
    big_yaw.debug.ready = true;
    big_yaw.debug.relative_angle_rad = 0.0f;
    double_yaw.feedback.seen = true;
    double_yaw.feedback.flags = BIG_YAW_RATE_VALID;
    double_yaw.feedback.chassis_rate = chassis_rate_rad_s;
    double_yaw.feedback.relative_angle = 0.0f;
    double_yaw.navigation.mode = (fabsf(chassis_rate_rad_s) > 0.1f)
        ? BOARD_MODE_SPIN : BOARD_MODE_NORMAL;
    double_yaw.navigation.valid = true;
}

static void StepMode3Plant2ms(float *platform_yaw, float *rel_yaw,
                              float *joint_vel, float chassis_rate, float motor_tau_s)
{
    double_yaw.now += 2U;
    double_yaw.world_pose.platform_yaw = *platform_yaw;
    big_yaw.debug.relative_angle_rad = *rel_yaw;
    big_yaw.debug.joint_vel_rad_s = *joint_vel;
    double_yaw.feedback.chassis_rate = chassis_rate;
    double_yaw.feedback.seq++;
    double_yaw.feedback.received_ms = double_yaw.now;

    assert(ApplyVisionCommand());
    UpdateBigYawTarget(double_yaw.search_latched && !double_yaw.world_selected);
    GimbalConsole();

    const float cmd_joint = big_yaw.debug.joint_rate_target_rad_s;
    const float dt = 0.002f;
    *joint_vel += (dt / (motor_tau_s + dt)) * (cmd_joint - *joint_vel);
    const float world_vel = *joint_vel + chassis_rate;
    *rel_yaw = WrapAngle(*rel_yaw + (*joint_vel) * dt);
    *platform_yaw = WrapAngle(*platform_yaw + world_vel * dt);
}

static void TestMultiCameraMidTurnNoStackingAndSettledRelatch(void)
{
    const float goal_90 = 0.5f * DOUBLE_YAW_PI;
    ResetMode3Rig(0.0f, 0.0f);
    double_yaw.pc.command.big_yaw_yaw = goal_90;

    float platform_yaw = 0.0f;
    float rel_yaw = 0.0f;
    float joint_vel = 0.0f;
    float max_yaw = 0.0f;
    const float conflicting_cams[3] = {0.70f, 0.44f, -1.05f}; /* +40°, +25°, -60° */

    /* 第 1 拍锁存初始世界目标 = +90° */
    StepMode3Plant2ms(&platform_yaw, &rel_yaw, &joint_vel, 0.0f, 0.05f);
    assert(double_yaw.search_latched && double_yaw.search_world_goal_valid);
    const float initial_goal = double_yaw.search_world_goal;
    assert(fabsf(WrapAngle(initial_goal - goal_90)) < 1e-4f);

    /* 接下来 1.5s 转向及停稳窗口：持续喂其他副相机冲突偏移帧 */
    bool entered_hold = false;
    bool ignored_before_120ms = false;
    for (int k = 1; k < 750; ++k) {
        if (k % 17 == 0) {
            double_yaw.pc.command.big_yaw_yaw = conflicting_cams[(k / 17) % 3];
        }
        StepMode3Plant2ms(&platform_yaw, &rel_yaw, &joint_vel, 0.0f, 0.05f);
        if (platform_yaw > max_yaw) max_yaw = platform_yaw;

        if (!entered_hold) {
            if (!double_yaw.search_settle_timing) {
                /* 尚未停稳：锁存世界目标绝不能被多相机帧叠改 */
                assert(fabsf(WrapAngle(double_yaw.search_world_goal - initial_goal)) < 1e-5f);
            } else {
                entered_hold = true;
                assert(fabsf(WrapAngle(double_yaw.search_world_goal - initial_goal)) < 1e-5f);
            }
        } else if (double_yaw.search_settle_timing) {
            const uint32_t held_ms = double_yaw.now - double_yaw.search_settled_ms;
            assert(held_ms < BIG_YAW_SEARCH_RELATCH_HOLD_MS);
            assert(fabsf(WrapAngle(double_yaw.search_world_goal - initial_goal)) < 1e-5f);
            ignored_before_120ms = true;
        } else {
            /* search_settle_timing 在 entered_hold 后变为 false：只能是因为满 120ms 触发了合法重锁 */
            assert(ignored_before_120ms);
            assert(fabsf(WrapAngle(double_yaw.search_world_goal - initial_goal)) > 0.05f);
            break;
        }
    }

    const float overshoot_deg = (max_yaw - goal_90) * 57.29578f;
    assert(entered_hold && ignored_before_120ms);
    assert(overshoot_deg < 3.5f);

    /* 验证停稳满 120ms 后再给清晰新目标 (+45°) 能正常重锁 */
    ResetMode3Rig(goal_90, 0.0f);
    double_yaw.pc.command.big_yaw_yaw = 0.0f;
    platform_yaw = goal_90;
    rel_yaw = 0.0f;
    joint_vel = 0.0f;
    StepMode3Plant2ms(&platform_yaw, &rel_yaw, &joint_vel, 0.0f, 0.05f);
    for (int k = 0; k < 65; ++k) {
        StepMode3Plant2ms(&platform_yaw, &rel_yaw, &joint_vel, 0.0f, 0.05f);
    }
    assert(double_yaw.search_settle_timing);
    assert((uint32_t)(double_yaw.now - double_yaw.search_settled_ms) >=
           BIG_YAW_SEARCH_RELATCH_HOLD_MS);
    double_yaw.pc.command.big_yaw_yaw = 0.78539816f; /* +45° */
    StepMode3Plant2ms(&platform_yaw, &rel_yaw, &joint_vel, 0.0f, 0.05f);
    assert(fabsf(WrapAngle(double_yaw.search_world_goal - (goal_90 + 0.78539816f))) < 0.02f);

    printf("PASS multi-camera 90deg turn: overshoot=%.2f deg, relatch guarded <120ms & enabled >=120ms\n",
           overshoot_deg);
}

static void TestSettledRelatchUnderChassisSpin(void)
{
    /* 小陀螺以 +5.0 rad/s 旋转，大 Yaw 以 -5.0 rad/s 反向保持世界静止：
     * 世界系角速度接近 0，应同样允许在停稳 120ms 后重锁新目标（不能被关节转速挡死）。 */
    const float spin_rate = 5.0f;
    ResetMode3Rig(0.0f, spin_rate);
    double_yaw.pc.command.big_yaw_yaw = 0.0f;
    float platform_yaw = 0.0f;
    float rel_yaw = 0.0f;
    float joint_vel = -spin_rate;
    big_yaw.ctrl.last_rate_cmd_rad_s = -spin_rate;
    double_yaw.chassis_rate_ff = -spin_rate;
    big_yaw.debug.joint_rate_target_rad_s = -spin_rate;

    for (int k = 0; k < 70; ++k) {
        StepMode3Plant2ms(&platform_yaw, &rel_yaw, &joint_vel, spin_rate, 0.05f);
    }
    assert(double_yaw.search_settle_timing);
    assert((uint32_t)(double_yaw.now - double_yaw.search_settled_ms) >=
           BIG_YAW_SEARCH_RELATCH_HOLD_MS);

    const float prev_plat = platform_yaw;
    double_yaw.pc.command.big_yaw_yaw = 0.5f;
    StepMode3Plant2ms(&platform_yaw, &rel_yaw, &joint_vel, spin_rate, 0.05f);
    assert(fabsf(WrapAngle(double_yaw.search_world_goal - (prev_plat + 0.5f))) < 0.02f);
    printf("PASS settled relatch under 5.0 rad/s chassis spin\n");
}

static void Test180TurnBrakeEnvelopeAndSmallAngleKp(void)
{
    /* 180° 大角度转身：KP=9.0 + 平方根制动包络应把过冲压在 3.5° 以内；
     * 同时 0.1 rad 小误差仍保持满额 KP=9.0（p_term = 0.9 rad/s）。 */
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    (void)BigYawStepControl(&st, 0.1f, 0.0f, 0.0f, 0.002f, false, &dbg);
    assert(fabsf(dbg.p_term_rad_s - 0.9f) < 1e-4f);

    /* NaN / Inf 输入隔离 */
    const float guarded = BigYawStepControl(&st, NAN, INFINITY, -INFINITY, 0.002f, false, &dbg);
    assert(isfinite(guarded));

    /* 180° 闭环仿真（用 179° 避免 ±pi 最短角绕反侧跳变） */
    const float goal_179 = 179.0f * (DOUBLE_YAW_PI / 180.0f);
    ResetMode3Rig(0.0f, 0.0f);
    double_yaw.pc.command.big_yaw_yaw = goal_179;
    float platform_yaw = 0.0f;
    float rel_yaw = 0.0f;
    float joint_vel = 0.0f;
    float max_unwrapped = 0.0f;
    for (int k = 0; k < 1000; ++k) {
        StepMode3Plant2ms(&platform_yaw, &rel_yaw, &joint_vel, 0.0f, 0.05f);
        float unwrapped = platform_yaw;
        if (unwrapped < -0.5f) unwrapped += 2.0f * DOUBLE_YAW_PI;
        if (unwrapped > max_unwrapped) max_unwrapped = unwrapped;
    }
    const float overshoot_deg = (max_unwrapped - goal_179) * 57.29578f;
    assert(overshoot_deg < 3.5f);
    assert(fabsf(WrapAngle(platform_yaw - goal_179)) < 0.02f);

    /* 切回 Mode 1 立即清零锁存与计时状态 */
    double_yaw.pc.command.mode = SP_VISION_AIM;
    assert(ApplyVisionCommand());
    assert(!double_yaw.search_latched);
    assert(!double_yaw.search_world_goal_valid);
    assert(!double_yaw.search_settle_timing);

    printf("PASS 180deg brake envelope (overshoot=%.2f deg) & Mode3->Mode1 cleanup\n",
           overshoot_deg);
}

int main(void)
{
    TestMultiCameraMidTurnNoStackingAndSettledRelatch();
    TestSettledRelatchUnderChassisSpin();
    Test180TurnBrakeEnvelopeAndSmallAngleKp();
    puts("ALL MODE3 SEARCH LATCH TESTS PASSED");
    return 0;
}
