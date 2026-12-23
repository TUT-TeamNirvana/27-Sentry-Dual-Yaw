#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "hardware.h"
#include "../../application/shoot/shoot_fric_trigger.c"

static bool referee_valid, peer_online = true;
static BoardRefereeState_t referee;
static RC_ctrl_t rc;
static uint32_t tick = 1000U;
uint32_t HAL_GetTick(void) { return tick; }
uint8_t toe_is_error(uint8_t index) { (void)index; return 0U; }
bool BoardLinkPeerOnline(void) { return peer_online; }
bool BoardLinkGetRefereeState(BoardRefereeState_t *out)
{ *out = referee; return referee_valid; }
void PID_clear(pid_type_def *pid) { memset(pid, 0, sizeof(*pid)); }
float PID_calc(pid_type_def *pid, float measure, float target)
{
    (void)pid;
    return target - measure;
}
float theta_format(float value) { return remainderf(value, 2.0f * SHOOT_PI); }

static void RunShootStep(void)
{
    ShootHandleException();
    ShootReference();
    ShootConsole();
}

int main(void)
{
    assert(TRIGGER_SPEED_PID_MAX_OUT == 9000.0f);
    assert(SHOOT_JAM_LOAD_RAW == 8800.0f);
    rc.rc.s[SHOOT_MODE_CHANNEL] = RC_SW_MID;
    SHOOT.rc = &rc;
    ShootEnable(true);
    ShootHandleException();
    assert(SHOOT.runtime.enabled && SHOOT.runtime.heat_allowed && !SHOOT.runtime.referee_seen);
    peer_online = false;
    ShootHandleException();
    assert(!SHOOT.runtime.enabled && SHOOT.runtime.mode == LOAD_STOP);
    peer_online = true;
    ShootEnable(true);
    referee_valid = true;
    referee.shooter_heat_limit = 200.0f;
    referee.shooter_heat = 190.0f;
    ShootHandleException();
    assert(SHOOT.runtime.referee_seen && !SHOOT.runtime.heat_allowed);
    referee.shooter_heat = 0.0f;
    ShootHandleException();
    assert(SHOOT.runtime.heat_allowed);
    referee_valid = false;
    ShootHandleException();
    assert(!SHOOT.runtime.heat_allowed);

    /* M2006 + C610 退弹保护验证：反馈电流 > 8800 触发 45° 反转退弹，重试超限冷却自动恢复 */
    referee_valid = true;
    referee.shooter_heat = 0.0f;
    SHOOT.fric_motor[0].offline = false;
    SHOOT.fric_motor[1].offline = false;
    SHOOT.trigger_motor.offline = false;
    SHOOT.feedback.fric_speed_right = FRIC_R_SPEED;
    SHOOT.feedback.fric_speed_left = FRIC_L_SPEED;
    ShootSetFrequency(SHOOT_DEFAULT_FREQUENCY);
    ShootEnable(true);
    ShootArm(true);
    ShootRequestContinuous(true);
    RunShootStep();
    assert(SHOOT.runtime.mode == LOAD_CONTINUOUS);

    /* 电流 ≤ 8800 不触发退弹 */
    SHOOT.trigger_motor.fdb.curr = 8800.0f;
    tick += SHOOT_JAM_START_GRACE_MS + SHOOT_JAM_CONFIRM_MS + 10U;
    RunShootStep();
    assert(SHOOT.runtime.jam_state == SHOOT_JAM_NORMAL && SHOOT.runtime.mode == LOAD_CONTINUOUS);

    /* 反馈转矩电流 > 8800 持续确认后启动 45° 反转退弹 */
    SHOOT.trigger_motor.fdb.curr = 8850.0f;
    RunShootStep();
    assert(SHOOT.runtime.block_tracking);
    tick += SHOOT_JAM_CONFIRM_MS;
    RunShootStep();
    assert(SHOOT.runtime.jam_state == SHOOT_JAM_BACKOFF && SHOOT.runtime.mode == LOAD_REVERSE);
    assert(SHOOT.runtime.recovery_attempts == 1U);

    /* 退弹完成 45° 后经短停恢复正转 */
    SHOOT.feedback.trigger_angle = theta_format(
        SHOOT.runtime.backoff_start_angle - SHOOT_JAM_BACKOFF_ANGLE_RAD);
    RunShootStep();
    assert(SHOOT.runtime.jam_state == SHOOT_JAM_SETTLING && SHOOT.runtime.mode == LOAD_STOP);
    tick += SHOOT_JAM_SETTLE_MS;
    RunShootStep();
    assert(SHOOT.runtime.jam_state == SHOOT_JAM_NORMAL);
    tick += 2U;
    RunShootStep();
    assert(SHOOT.runtime.mode == LOAD_CONTINUOUS);

    /* 反转超时不会首次锁死，而是短停重试直至达到最大次数才进入冷却锁定，冷却后自动恢复 */
    for (unsigned attempt = 1U; attempt < SHOOT_JAM_MAX_RETRIES; ++attempt) {
        SHOOT.trigger_motor.fdb.curr = 8850.0f;
        tick += SHOOT_JAM_START_GRACE_MS + 10U;
        RunShootStep();
        tick += SHOOT_JAM_CONFIRM_MS;
        RunShootStep();
        assert(SHOOT.runtime.jam_state == SHOOT_JAM_BACKOFF);
        tick += SHOOT_JAM_BACKOFF_TIMEOUT_MS;
        RunShootStep();
        assert(SHOOT.runtime.jam_state == SHOOT_JAM_SETTLING);
        tick += SHOOT_JAM_SETTLE_MS;
        RunShootStep();
        assert(SHOOT.runtime.jam_state == SHOOT_JAM_NORMAL);
        tick += 2U;
        RunShootStep();
        assert(SHOOT.runtime.mode == LOAD_CONTINUOUS);
    }
    tick += SHOOT_JAM_START_GRACE_MS + 10U;
    RunShootStep();
    tick += SHOOT_JAM_CONFIRM_MS;
    RunShootStep();
    assert(SHOOT.runtime.jam_state == SHOOT_JAM_FAULT && SHOOT.runtime.mode == LOAD_STOP);
    tick += SHOOT_JAM_FAULT_COOLDOWN_MS;
    RunShootStep();
    assert(SHOOT.runtime.jam_state == SHOOT_JAM_NORMAL && SHOOT.runtime.recovery_attempts == 0U);
    tick += 2U;
    RunShootStep();
    assert(SHOOT.runtime.mode == LOAD_CONTINUOUS);
    puts("PASS shooter: no-referee manual mode, board-link stop, remote heat, stale-data protection and C610 >8800 anti-jam backoff");
    return 0;
}
