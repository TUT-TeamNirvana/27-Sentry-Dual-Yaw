/* DM-J4310 PMAX = 4π (12.5663706f) 与直接单圈 WrapAngle 解算永久零漂移单元测试。
 * 独立新建，不动既有测试。
 * 覆盖：
 *   1. 验证 DM_P_MAX - DM_P_MIN == 8π；
 *   2. 模拟 16 位 p_int 编码打包/解码，连续旋转 100 整圈（穿越 ±4π 25 次），每圈回零点漂移 < 0.001 rad；
 *   3. 模拟旋转中途 CAN 断流跨越多圈后恢复，任意目标角误差仍 < 0.001 rad（无累积丢失）。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static uint32_t sim_tick = 1000U;
static bool mock_dm_offline = false;
static float mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD;

uint32_t HAL_GetTick(void) { return sim_tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }

bool RC_ReadSnapshot(RC_ctrl_t *out)
{
    memset(out, 0, sizeof(*out));
    out->rc.s[RC_SW_LEFT] = RC_SW_DOWN;
    out->rc.s[RC_SW_RIGHT] = RC_SW_MID;
    return true;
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
    return pid->Kp * (target - measure);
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
void GetMotorMeasure(Motor_s *motor)
{
    if (motor->type == DM_4310) {
        motor->offline = mock_dm_offline;
        motor->fdb.state = DM_STATE_ENABLE;
        motor->fdb.pos = mock_dm_pos;
        motor->fdb.vel = 0.0f;
    } else {
        motor->offline = false;
        motor->fdb.ecd = DOUBLE_YAW_SMALL_MID_ECD;
        motor->fdb.vel = 0.0f;
    }
}
HAL_StatusTypeDef CanCmdDjiMotorChecked(uint8_t can, uint16_t std_id,
                                        int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    (void)can; (void)std_id; (void)m1; (void)m2; (void)m3; (void)m4;
    return HAL_OK;
}
HAL_StatusTypeDef DmSpeedCtrlChecked(Motor_s *motor) { (void)motor; return HAL_OK; }
HAL_StatusTypeDef DmEnableChecked(Motor_s *motor) { (void)motor; return HAL_OK; }
HAL_StatusTypeDef DmDisableChecked(Motor_s *motor) { (void)motor; return HAL_OK; }
HAL_StatusTypeDef DmClearErrChecked(Motor_s *motor) { (void)motor; return HAL_OK; }
void LingzuPitchInit(void) {}
bool LingzuPitchOnline(void) { return true; }
bool LingzuPitchMitReady(void) { return true; }
float LingzuPitchJointPosition(void) { return 0.0f; }
float LingzuPitchMotorPosition(void) { return 0.0f; }
void LingzuPitchSetLinkOnline(bool online) { (void)online; }
void LingzuPitchClearImuTrack(void) {}
void LingzuPitchSetJointTarget(float target) { (void)target; }
void LingzuPitchSetJointVelocity(float vel) { (void)vel; }
void LingzuPitchSetTorqueFeedforward(float tff) { (void)tff; }
void LingzuPitchStep(bool en, bool ok, int16_t ch) { (void)en; (void)ok; (void)ch; }
bool BoardLinkGetStatus(BoardControlStatus_t *out)
{
    memset(out, 0, sizeof(*out));
    return true;
}
bool BoardLinkGetBigYawFeedback(BigYawFeedback_t *out)
{
    memset(out, 0, sizeof(*out));
    out->flags = BIG_YAW_RATE_VALID;
    out->sample_ms = sim_tick;
    return true;
}
bool BoardLinkGetChassisReadiness(BoardChassisReadiness_t *out)
{
    memset(out, 0, sizeof(*out));
    out->flags = CHASSIS_READY_INITIALIZED | CHASSIS_READY_MOTORS_ONLINE | CHASSIS_READY_IMU;
    return true;
}
void BoardLinkPublishNavigation(const BoardNavigation_t *v) { (void)v; }
float GetImuAngle(uint8_t axis) { (void)axis; return 0.0f; }
float GetImuVelocity(uint8_t axis) { (void)axis; return 0.0f; }
int SEGGER_RTT_printf(unsigned idx, const char *fmt, ...) { (void)idx; (void)fmt; return 0; }

/* 模拟 DM4310（PMAX = 4π）16位 p_int 编码后回传解码位置 */
static float SimulateDm16BitFeedback(double true_motor_angle_rad)
{
    const double span = (double)(DM_P_MAX - DM_P_MIN); /* 8π */
    double wrapped = fmod(true_motor_angle_rad - (double)DM_P_MIN, span);
    if (wrapped < 0.0) wrapped += span;
    wrapped += (double)DM_P_MIN;
    int p_int = (int)llround((wrapped - (double)DM_P_MIN) * 65535.0 / span);
    if (p_int < 0) p_int = 0;
    if (p_int > 65535) p_int = 65535;
    return (float)((double)p_int * span / 65535.0 + (double)DM_P_MIN);
}

static void TestDmPmaxIsFourPiAndZeroDrift100Turns(void)
{
    assert(fabsf((DM_P_MAX - DM_P_MIN) - 8.0f * DOUBLE_YAW_PI) < 1e-4f);

    sim_tick = 1000U;
    mock_dm_offline = false;
    const double zero_pos = (double)BIG_YAW_MECHANICAL_ZERO_XOUT_RAD;
    mock_dm_pos = SimulateDm16BitFeedback(zero_pos);

    BigYawLocalInit(sim_tick);
    BigYawLocalObserve(sim_tick);
    assert(fabsf(big_yaw.debug.relative_angle_rad) < 0.001f);

    double max_zero_drift = 0.0;
    const int steps_per_turn = 16;
    /* 连续正转 100 圈，穿越 ±4π 回绕 25 次，检查每圈零位漂移 */
    for (int turn = 1; turn <= 100; ++turn) {
        for (int s = 1; s <= steps_per_turn; ++s) {
            sim_tick += 2U;
            double motor_angle = zero_pos +
                ((double)(turn - 1) + (double)s / (double)steps_per_turn) * (2.0 * M_PI);
            /* 第 40~43 圈模拟短暂 CAN 断流跨过回绕边沿 */
            if (turn >= 40 && turn <= 43 && s < steps_per_turn) {
                mock_dm_offline = true;
                sim_tick += 60U;
            } else {
                mock_dm_offline = false;
                mock_dm_pos = SimulateDm16BitFeedback(motor_angle);
            }
            BigYawLocalObserve(sim_tick);
        }
        double drift = fabs((double)big_yaw.debug.relative_angle_rad);
        if (drift > max_zero_drift) max_zero_drift = drift;
        assert(drift < 0.001);
    }

    /* 任意目标角（+1.234 rad）在 10 圈回绕 + CAN 瞬断恢复后的精度 */
    mock_dm_offline = true;
    sim_tick += 100U;
    BigYawLocalObserve(sim_tick);
    mock_dm_offline = false;
    sim_tick += 2U;
    double target_joint = 1.234;
    double motor_angle_at_target =
        zero_pos + (double)BIG_YAW_MOTOR_SIGN * (target_joint + 10.0 * 2.0 * M_PI);
    mock_dm_pos = SimulateDm16BitFeedback(motor_angle_at_target);
    BigYawLocalObserve(sim_tick);
    float target_err = fabsf(WrapAngle(big_yaw.debug.relative_angle_rad - (float)target_joint));
    assert(target_err < 0.001f);

    printf("PASS 100-turn zero drift: max_zero_drift=%.6f rad (%.4f deg), arbitrary_err=%.6f rad\n",
           max_zero_drift, max_zero_drift * 57.2958, target_err);
}

int main(void)
{
    TestDmPmaxIsFourPiAndZeroDrift100Turns();
    printf("ALL BIG YAW ZERO DRIFT TESTS PASSED\n");
    return 0;
}
