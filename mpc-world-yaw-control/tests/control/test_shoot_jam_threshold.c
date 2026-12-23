/* M2006 + C610 拨弹盘防误判卡弹阈值单元测试（独立新建，不动既有测试）。
 * 覆盖：
 *   1. 新阈值生效：TRIGGER_SPEED_PID_MAX_OUT=10000、SHOOT_JAM_LOAD_RAW=9600、
 *      SHOOT_JAM_START_GRACE_MS=120、SHOOT_JAM_CONFIRM_MS=180；
 *   2. 反馈电流 <= 9600（包含旧阈值 8850、9600）不触发卡弹退弹；
 *   3. 反馈电流 > 9600（如 9800）但编码器仍在持续转动推进（> SHOOT_JAM_MAX_MOTION_RAD）时不误判卡弹；
 *   4. 起步宽限期（<120 ms）与未满确认时长（100 ms < 180 ms）不触发，
 *      编码器卡住不动且电流 > 9600 持续满 180 ms 后可靠触发反转退弹。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define SHOOT_DIAG_LOG 0
#include "hardware.h"
#include "../../application/shoot/shoot_fric_trigger.c"

static bool referee_valid = true, peer_online = true;
static BoardRefereeState_t referee = {.shooter_heat_limit = 240.0f, .shooter_heat = 0.0f};
static RC_ctrl_t rc;
static uint32_t tick = 1000U;

uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }
uint8_t toe_is_error(uint8_t index) { (void)index; return 0U; }
bool BoardLinkPeerOnline(void) { return peer_online; }
bool BoardLinkGetRefereeState(BoardRefereeState_t *out)
{
    *out = referee;
    return referee_valid;
}
void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout)
{
    memset(pid, 0, sizeof(*pid));
    pid->mode = mode;
    pid->Kp = PID[0];
    pid->Ki = PID[1];
    pid->Kd = PID[2];
    pid->max_out = max_out;
    pid->max_iout = max_iout;
}
void PID_clear(pid_type_def *pid) { memset(pid, 0, sizeof(*pid)); }
float PID_calc(pid_type_def *pid, float measure, float target)
{
    (void)pid;
    return target - measure;
}
void MotorInit(Motor_s *p_motor, uint8_t id, uint8_t can, MotorType_e motor_type,
               int8_t direction, float reduction_ratio, uint16_t mode)
{
    memset(p_motor, 0, sizeof(*p_motor));
    p_motor->id = id;
    p_motor->can = can;
    p_motor->type = motor_type;
    p_motor->direction = direction;
    p_motor->reduction_ratio = reduction_ratio;
    p_motor->mode = mode;
}
void GetMotorMeasure(Motor_s *motor) { (void)motor; }
void CanCmdDjiMotor(uint8_t can, uint16_t std_id, int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    (void)can; (void)std_id; (void)m1; (void)m2; (void)m3; (void)m4;
}
void DmEnable(Motor_s *motor) { (void)motor; }
void DmMitCtrlVelocity(Motor_s *motor, float kd) { (void)motor; (void)kd; }
bool RC_ReadSnapshot(RC_ctrl_t *out)
{
    *out = rc;
    return true;
}
const RC_ctrl_t *get_remote_control_point(void) { return &rc; }
bool GetScCmdFire(void) { return false; }
#if PC_LINK_ENABLE
void PcUsbRead(PcUsbSnapshot *out) { if (out != NULL) memset(out, 0, sizeof(*out)); }
#endif
float theta_format(float value) { return remainderf(value, 2.0f * SHOOT_PI); }
bool GimbalVisionFireAllowed(void) { return true; }

static void RunShootStep(void)
{
    ShootHandleException();
    ShootReference();
    ShootConsole();
}

int main(void)
{
    assert(TRIGGER_SPEED_PID_MAX_OUT == 10000.0f);
    assert(SHOOT_JAM_LOAD_RAW == 9600.0f);
    assert(SHOOT_JAM_START_GRACE_MS == 120U);
    assert(SHOOT_JAM_CONFIRM_MS == 180U);

    memset(&rc, 0, sizeof(rc));
    rc.rc.s[SHOOT_MODE_CHANNEL] = RC_SW_UP;
    SHOOT.rc = &rc;
    SHOOT.fric_motor[0].offline = false;
    SHOOT.fric_motor[1].offline = false;
    SHOOT.trigger_motor.offline = false;
    SHOOT.feedback.fric_speed_right = FRIC_R_SPEED;
    SHOOT.feedback.fric_speed_left = FRIC_L_SPEED;
    SHOOT.feedback.trigger_angle = 0.0f;

    ShootSetFrequency(SHOOT_DEFAULT_FREQUENCY);
    ShootEnable(true);
    ShootArm(true);
    ShootRequestContinuous(true);
    RunShootStep();
    assert(SHOOT.runtime.mode == LOAD_CONTINUOUS);

    /* 1. 起步宽限期 120 ms 内，即使电流达到 9800 也不判定卡弹 */
    SHOOT.trigger_motor.fdb.curr = 9800.0f;
    tick += 100U; /* < SHOOT_JAM_START_GRACE_MS (120) */
    RunShootStep();
    assert(!SHOOT.runtime.block_tracking);
    assert(SHOOT.runtime.jam_state == SHOOT_JAM_NORMAL);

    /* 2. 超过起步宽限期后，旧阈值 8850 与新阈值边界 9600 均不触发卡弹 */
    tick += 30U; /* 130 ms >= 120 ms */
    SHOOT.trigger_motor.fdb.curr = 8850.0f;
    RunShootStep();
    assert(!SHOOT.runtime.block_tracking);
    SHOOT.trigger_motor.fdb.curr = 9600.0f;
    tick += SHOOT_JAM_CONFIRM_MS + 50U;
    RunShootStep();
    assert(!SHOOT.runtime.block_tracking);
    assert(SHOOT.runtime.jam_state == SHOOT_JAM_NORMAL && SHOOT.runtime.mode == LOAD_CONTINUOUS);

    /* 3. 高负载正常推弹：电流 9800 > 9600，但编码器每隔 50 ms 前进一次（> SHOOT_JAM_MAX_MOTION_RAD） */
    SHOOT.trigger_motor.fdb.curr = 9800.0f;
    for (int i = 0; i < 6; ++i) {
        RunShootStep();
        assert(SHOOT.runtime.jam_state == SHOOT_JAM_NORMAL);
        tick += 50U;
        SHOOT.feedback.trigger_angle = theta_format(
            SHOOT.feedback.trigger_angle + SHOOT_JAM_MAX_MOTION_RAD * 2.0f);
    }
    assert(SHOOT.runtime.jam_state == SHOOT_JAM_NORMAL && SHOOT.runtime.mode == LOAD_CONTINUOUS);

    /* 4. 真堵转：电流 9800 且编码器不动，100 ms (< 180 ms) 不触发，满 180 ms 后触发反转退弹 */
    tick += 10U;
    RunShootStep(); /* 建立或重置 block_started_ms */
    assert(SHOOT.runtime.block_tracking);
    tick += 100U;
    RunShootStep();
    assert(SHOOT.runtime.jam_state == SHOOT_JAM_NORMAL && SHOOT.runtime.mode == LOAD_CONTINUOUS);

    tick += 80U; /* 累计 180 ms == SHOOT_JAM_CONFIRM_MS */
    RunShootStep();
    assert(SHOOT.runtime.jam_state == SHOOT_JAM_BACKOFF && SHOOT.runtime.mode == LOAD_REVERSE);

    printf("PASS trigger jam threshold: raw>%.0f, grace=%ums, confirm=%ums, moving-under-load guarded\n",
           SHOOT_JAM_LOAD_RAW, SHOOT_JAM_START_GRACE_MS, SHOOT_JAM_CONFIRM_MS);
    return 0;
}
