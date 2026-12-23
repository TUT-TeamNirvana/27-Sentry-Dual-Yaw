#include "ff_acc_sign_test.h"

#include <math.h>

#include "CAN_cmd_lingzu.h"
#include "IMU.h"
#include "bsp_log.h"
#include "gimbal.h"
#include "macro_typedef.h"
#include "remote_control.h"
#include "robot_param.h"

#if FF_ACC_SIGN_TEST_ENABLE && (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL)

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

bool FfAccSignTestControlStep(int16_t *yaw_slot_out)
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
            LOGINFO("[ff-acc] exit -> normal control");
        }
        return false;
    }

    const float pitch_ax = Axis(&rc, DOUBLE_YAW_PITCH_RC_CHANNEL);
    const float yaw_ax = Axis(&rc, DOUBLE_YAW_RC_CHANNEL);
    float tff = 0.0f;
    float iff = 0.0f;
    if (fabsf(pitch_ax) >= FF_ACC_SIGN_TEST_STICK_GATE)
        tff = pitch_ax * FF_ACC_SIGN_TEST_PITCH_TFF_NM;
    if (fabsf(yaw_ax) >= FF_ACC_SIGN_TEST_STICK_GATE)
        iff = yaw_ax * FF_ACC_SIGN_TEST_YAW_IFF;

    const float joint = LingzuPitchJointPosition();
    const float margin = GIMBAL_PITCH_LIMIT_MARGIN;
    if (joint >= GIMBAL_UPPER_LIMIT_PITCH - margin ||
        joint <= GIMBAL_LOWER_LIMIT_PITCH + margin)
        tff = 0.0f;

    if (!g_ff.was_armed) {
        g_ff.was_armed = true;
        g_ff.last_log_ms = HAL_GetTick();
        g_ff.last_pitch_rate = GetImuVelocity(AX_PITCH);
        g_ff.last_yaw_rate = DOUBLE_YAW_IMU_YAW_SIGN * GetImuVelocity(AX_YAW);
        g_ff.last_joint = joint;
        if (!g_ff.legend) {
            g_ff.legend = true;
            LOGINFO("[ff-acc] ARM: L-UP + R-DOWN; R-stick UD=pitch tff LR=yaw iff");
            LOGINFO("[ff-acc] +tff = vision +pitch_acc path (ka*acc -> MIT tau, no joint remap)");
            LOGINFO("[ff-acc] expect_p IMU-correct: +tff -> pitch_rate+ (look_down), joint-");
            LOGINFO("[ff-acc] if +tff -> pitch_rate- / joint+ : tff acts RAISE (need *IMU_TO_JOINT)");
            LOGINFO("[ff-acc] +iff = vision +yaw_acc path; expect +iff -> yaw_rate+");
            LOGINFO("[ff-acc] verdict SAME=follows cmd, OPP=reversed, n/a=too small");
        }
        LOGINFO("[ff-acc] entered joint=%d mrad", (int)(joint * 1000.0f));
    }

    /* 与主干视觉 ka 同入口：rate_cmd=0，只推 torque_ff。 */
    LingzuPitchSetLinkOnline(true);
    LingzuPitchSetImuTrack(0.0f, 0.0f, tff);
    LingzuPitchStep(true, true, 0);

    if (yaw_slot_out)
        *yaw_slot_out = (int16_t)(DOUBLE_YAW_SMALL_DIRECTION * iff);

    const uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - g_ff.last_log_ms) >= FF_ACC_SIGN_TEST_LOG_MS) {
        const float pitch_rate = GetImuVelocity(AX_PITCH);
        const float yaw_rate = DOUBLE_YAW_IMU_YAW_SIGN * GetImuVelocity(AX_YAW);
        const float d_pr = pitch_rate - g_ff.last_pitch_rate;
        const float d_yr = yaw_rate - g_ff.last_yaw_rate;
        const float d_j = joint - g_ff.last_joint;
        LOGINFO(
            "[ff-acc] p_ax=%d tff=%d d_pr=%d d_j=%d v_pr=%s v_janti=%s | "
            "y_ax=%d iff=%d d_yr=%d v_yaw=%s",
            (int)(pitch_ax * 1000.0f), (int)(tff * 1000.0f),
            (int)(d_pr * 1000.0f), (int)(d_j * 1000.0f),
            Verdict(tff, d_pr, 0.15f, 0.02f),
            Verdict(tff, -d_j, 0.15f, 0.005f),
            (int)(yaw_ax * 1000.0f), (int)iff,
            (int)(d_yr * 1000.0f),
            Verdict(iff, d_yr, 200.0f, 0.02f));
        g_ff.last_log_ms = now;
        g_ff.last_pitch_rate = pitch_rate;
        g_ff.last_yaw_rate = yaw_rate;
        g_ff.last_joint = joint;
    }
    return true;
}

#else /* !enable or not gimbal */

bool FfAccSignTestControlStep(int16_t *yaw_slot_out)
{
    if (yaw_slot_out) *yaw_slot_out = 0;
    return false;
}

#endif
