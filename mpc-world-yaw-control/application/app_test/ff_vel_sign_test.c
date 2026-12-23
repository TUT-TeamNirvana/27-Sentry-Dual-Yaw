#include "ff_vel_sign_test.h"

#include <math.h>

#include "CAN_cmd_lingzu.h"
#include "IMU.h"
#include "bsp_log.h"
#include "gimbal.h"
#include "macro_typedef.h"
#include "remote_control.h"
#include "robot_param.h"

#if FF_VEL_SIGN_TEST_ENABLE && (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL)

#ifndef DOUBLE_YAW_RC_DEADBAND
#define DOUBLE_YAW_RC_DEADBAND 30.0f
#endif
#ifndef DOUBLE_YAW_RC_MAX
#define DOUBLE_YAW_RC_MAX 660.0f
#endif

static struct {
    bool was_armed;
    bool legend;
    float last_pitch_rate;
    float last_yaw_rate;
    float last_joint;
    uint32_t last_log_ms;
} g_ff;

static float Clamp(float v, float lo, float hi)
{
    return fmaxf(lo, fminf(hi, v));
}

static float Axis(const RC_ctrl_t *rc, uint8_t ch)
{
    float value = (float)rc->rc.ch[ch];
    if (fabsf(value) <= DOUBLE_YAW_RC_DEADBAND) return 0.0f;
    value += value > 0.0f ? -DOUBLE_YAW_RC_DEADBAND : DOUBLE_YAW_RC_DEADBAND;
    return Clamp(value / (DOUBLE_YAW_RC_MAX - DOUBLE_YAW_RC_DEADBAND), -1.0f, 1.0f);
}

static const char *Verdict(float cmd, float response, float cmd_gate, float resp_gate)
{
    if (fabsf(cmd) < cmd_gate || fabsf(response) < resp_gate) return "n/a";
    return (cmd * response > 0.0f) ? "SAME" : "OPP";
}

bool FfVelSignTestControlStep(int16_t *yaw_slot_out)
{
    if (yaw_slot_out) *yaw_slot_out = 0;

    RC_ctrl_t rc;
    const bool rc_ok = RC_ReadSnapshot(&rc);
    const bool armed = rc_ok && switch_is_up(rc.rc.s[RC_SW_LEFT]) &&
                       switch_is_down(rc.rc.s[RC_SW_RIGHT]) &&
                       GetGimbalInitJudgeReturn() && LingzuPitchMitReady();

    if (!armed) {
        if (g_ff.was_armed) {
            g_ff.was_armed = false;
            LingzuPitchClearImuTrack();
            LOGINFO("[ff-vel] exit -> normal control");
        }
        return false;
    }

    const float pitch_ax = Axis(&rc, DOUBLE_YAW_PITCH_RC_CHANNEL);
    const float yaw_ax = Axis(&rc, DOUBLE_YAW_RC_CHANNEL);
    float rate_cmd = 0.0f; /* IMU 系，与视觉 pitch_vel→rate_cmd 同 */
    float yaw_cmd = 0.0f;  /* 世界 yaw 角速度 */
    if (fabsf(pitch_ax) >= FF_VEL_SIGN_TEST_STICK_GATE)
        rate_cmd = pitch_ax * FF_VEL_SIGN_TEST_PITCH_RATE;
    if (fabsf(yaw_ax) >= FF_VEL_SIGN_TEST_STICK_GATE)
        yaw_cmd = yaw_ax * FF_VEL_SIGN_TEST_YAW_RATE;

    const float joint = LingzuPitchJointPosition();
    const float margin = GIMBAL_PITCH_LIMIT_MARGIN;
    const float pitch_rate = GetImuVelocity(AX_PITCH);
    const float yaw_rate = DOUBLE_YAW_IMU_YAW_SIGN * GetImuVelocity(AX_YAW);

    /* 近软限位：禁止出界方向的 rate_cmd（关节系：抬头=joint+）。 */
    const float joint_rate_cmd = DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN * rate_cmd;
    if ((joint >= GIMBAL_UPPER_LIMIT_PITCH - margin && joint_rate_cmd > 0.0f) ||
        (joint <= GIMBAL_LOWER_LIMIT_PITCH + margin && joint_rate_cmd < 0.0f))
        rate_cmd = 0.0f;

    if (!g_ff.was_armed) {
        g_ff.was_armed = true;
        g_ff.last_log_ms = HAL_GetTick();
        g_ff.last_pitch_rate = pitch_rate;
        g_ff.last_yaw_rate = yaw_rate;
        g_ff.last_joint = joint;
        if (!g_ff.legend) {
            g_ff.legend = true;
            LOGINFO("[ff-vel] ARM: L-UP + R-DOWN; R-stick UD=pitch rate_cmd LR=yaw w_cmd");
            LOGINFO("[ff-vel] +rate_cmd = vision +pitch_vel path (IMU frame -> Lingzu *IMU_TO_JOINT)");
            LOGINFO("[ff-vel] expect_p: +rate_cmd -> pitch_rate+ (look_down), joint-");
            LOGINFO("[ff-vel] +w_cmd = vision +yaw_vel path; expect +w_cmd -> yaw_rate+");
            LOGINFO("[ff-vel] verdict SAME=follows cmd, OPP=reversed, n/a=too small");
        }
        LOGINFO("[ff-vel] entered joint=%d mrad", (int)(joint * 1000.0f));
    }

    /* tff=0：只测速度前馈通道。 */
    LingzuPitchSetLinkOnline(true);
    LingzuPitchSetImuTrack(0.0f, rate_cmd, 0.0f);
    LingzuPitchStep(true, true, 0);

    /* 速度环 P：把世界 yaw 角速度打到指令，对应视觉 vel FF 进入 ω_tgt 的符号。 */
    float yaw_out = FF_VEL_SIGN_TEST_YAW_RATE_KP * (yaw_cmd - yaw_rate);
    yaw_out = Clamp(yaw_out, -DOUBLE_YAW_VOLTAGE_MAX, DOUBLE_YAW_VOLTAGE_MAX);
    if (yaw_slot_out)
        *yaw_slot_out = (int16_t)(DOUBLE_YAW_SMALL_DIRECTION * yaw_out);

    const uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - g_ff.last_log_ms) >= FF_VEL_SIGN_TEST_LOG_MS) {
        const float d_pr = pitch_rate - g_ff.last_pitch_rate;
        const float d_yr = yaw_rate - g_ff.last_yaw_rate;
        const float d_j = joint - g_ff.last_joint;
        /* 有指令时直接用测量角速度判号，比差分更稳。 */
        LOGINFO(
            "[ff-vel] p_ax=%d rcmd=%d pr=%d d_j=%d v_pr=%s v_janti=%s | "
            "y_ax=%d wcmd=%d yr=%d v_yaw=%s",
            (int)(pitch_ax * 1000.0f), (int)(rate_cmd * 1000.0f),
            (int)(pitch_rate * 1000.0f), (int)(d_j * 1000.0f),
            Verdict(rate_cmd, pitch_rate, 0.20f, 0.15f),
            Verdict(rate_cmd, -d_j, 0.20f, 0.008f),
            (int)(yaw_ax * 1000.0f), (int)(yaw_cmd * 1000.0f),
            (int)(yaw_rate * 1000.0f),
            Verdict(yaw_cmd, yaw_rate, 0.20f, 0.15f));
        (void)d_pr;
        (void)d_yr;
        g_ff.last_log_ms = now;
        g_ff.last_pitch_rate = pitch_rate;
        g_ff.last_yaw_rate = yaw_rate;
        g_ff.last_joint = joint;
    }
    return true;
}

#else

bool FfVelSignTestControlStep(int16_t *yaw_slot_out)
{
    if (yaw_slot_out) *yaw_slot_out = 0;
    return false;
}

#endif
