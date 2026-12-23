/* 大 Yaw 非对称加减速防过冲 + DM4310 通讯丢失自动清错与诊断计数单元测试。
 * 独立新建，不改动既有测试文件。
 * 覆盖：
 *   1. 起步加速严格受 BIG_YAW_ACCEL_MAX_RAD_S2 约束，减速/反向刹车受 BIG_YAW_DECEL_MAX_RAD_S2 约束；
 *   2. 高速甩杆松杆瞬间（载弹大惯量模型），刹车距离显著缩短、不冲穿死区来回震荡；
 *   3. DM4310 报通讯丢失（0x0D）时限频自动发送 DmClearErrChecked，恢复 DISABLE 后自动重新使能；
 *   4. DM4310 报过温/过流等硬件保护故障时绝不自动清错，持续保持失能；
 *   5. tx_fail_count / offline_count / last_fault_state 诊断计数准确；
 *   6. NaN/Inf 拦截与上下限钳位。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static uint32_t sim_tick = 1000U;
static int16_t yaw_stick = 0;
static uint8_t left_switch = RC_SW_DOWN, right_switch = RC_SW_MID;
static bool mock_rc_online = true;
static bool mock_dm_offline = false;
static uint8_t mock_dm_state = DM_STATE_ENABLE;
static float mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD;
static float mock_dm_vel = 0.0f;
static HAL_StatusTypeDef mock_dm_tx_status = HAL_OK;
static int dm_speed_tx_count = 0;
static int dm_enable_tx_count = 0;
static int dm_disable_tx_count = 0;
static int dm_clear_err_tx_count = 0;

uint32_t HAL_GetTick(void) { return sim_tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }

bool RC_ReadSnapshot(RC_ctrl_t *out)
{
    memset(out, 0, sizeof(*out));
    out->rc.s[RC_SW_LEFT] = left_switch;
    out->rc.s[RC_SW_RIGHT] = right_switch;
    out->rc.ch[DOUBLE_YAW_RC_CHANNEL] = yaw_stick;
    return mock_rc_online;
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
        motor->fdb.state = mock_dm_state;
        motor->fdb.pos = mock_dm_pos;
        motor->fdb.vel = mock_dm_vel;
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
HAL_StatusTypeDef DmSpeedCtrlChecked(Motor_s *motor)
{
    (void)motor;
    dm_speed_tx_count++;
    return mock_dm_tx_status;
}
HAL_StatusTypeDef DmEnableChecked(Motor_s *motor)
{
    (void)motor;
    dm_enable_tx_count++;
    return mock_dm_tx_status;
}
HAL_StatusTypeDef DmDisableChecked(Motor_s *motor)
{
    (void)motor;
    dm_disable_tx_count++;
    return mock_dm_tx_status;
}
HAL_StatusTypeDef DmClearErrChecked(Motor_s *motor)
{
    (void)motor;
    dm_clear_err_tx_count++;
    return mock_dm_tx_status;
}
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

static void TestAsymmetricAccelDecel(void)
{
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    const float dt = 0.002f;
    float prev = 0.0f;

    /* 起步加速：每拍增幅 <= BIG_YAW_ACCEL_MAX_RAD_S2 * dt */
    for (int i = 0; i < 250; ++i) {
        float v = BigYawStepControl(&st, 1.0f, 6.0f, 0.0f, dt, true, &dbg);
        assert(v >= prev - 1e-5f);
        assert((v - prev) <= BIG_YAW_ACCEL_MAX_RAD_S2 * dt + 1e-4f);
        assert(fabsf(v) <= BIG_YAW_SPEED_MAX_RAD_S + 1e-4f);
        prev = v;
    }
    assert(prev > 4.0f);

    /* 松杆减速：每拍降幅 <= BIG_YAW_DECEL_MAX_RAD_S2 * dt，且确实比 ACCEL_MAX 更快刹车 */
    float max_decel_step = 0.0f;
    for (int i = 0; i < 300; ++i) {
        float v = BigYawStepControl(&st, 0.0f, 0.0f, 0.0f, dt, true, &dbg);
        float drop = prev - v;
        if (drop > max_decel_step) max_decel_step = drop;
        assert(drop <= BIG_YAW_DECEL_MAX_RAD_S2 * dt + 1e-4f);
        assert(v >= -1e-5f); /* 死区内松杆绝不反向超调 */
        prev = v;
    }
    assert(max_decel_step > BIG_YAW_ACCEL_MAX_RAD_S2 * dt * 1.2f);
    assert(fabsf(prev) < 0.01f);

    /* NaN/Inf 拦截与非法 dt 保护 */
    float guarded = BigYawStepControl(&st, NAN, INFINITY, -INFINITY, dt, true, &dbg);
    assert(isfinite(guarded));
    assert(BigYawStepControl(&st, 1.0f, 1.0f, 0.0f, 0.0f, true, &dbg) == 0.0f);
    printf("PASS asymmetric accel/decel: max_decel_rate=%.1f rad/s^2\n",
           max_decel_step / dt);
}

static void TestStickReleaseCoastOvershoot(void)
{
    /* 模拟以 4 rad/s 持续转头后突然松杆，检查大 Yaw 滑行角不会大幅冲穿 ±8° 死区 */
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    const float dt = 0.002f;
    const float motor_tau_s = 0.06f;
    float vel_big = 0.0f;
    float theta_big = 0.0f;

    /* 先加速到稳态跟踪 */
    for (int k = 0; k < 300; ++k) {
        float v_cmd = BigYawStepControl(&st, 0.15f, 4.0f, 0.0f, dt, true, &dbg);
        vel_big += (dt / (motor_tau_s + dt)) * (v_cmd - vel_big);
    }
    assert(vel_big > 2.5f);

    /* 松杆：目标角冻结在当前位置，small_rate_ff 归 0 */
    const float stop_target = theta_big;
    float max_overshoot = 0.0f;
    int sign_flips = 0;
    float prev_vel = vel_big;
    for (int k = 0; k < 1000; ++k) {
        const float err = stop_target - theta_big;
        float v_cmd = BigYawStepControl(&st, err, 0.0f, 0.0f, dt, true, &dbg);
        vel_big += (dt / (motor_tau_s + dt)) * (v_cmd - vel_big);
        theta_big += vel_big * dt;
        float os = theta_big - stop_target;
        if (os > max_overshoot) max_overshoot = os;
        if (k > 100 && prev_vel * vel_big < -1e-4f) sign_flips++;
        prev_vel = vel_big;
    }
    /* 允许小幅载弹惯性滑行（小于小 Yaw ±70° 吸收行程），但不应出现剧烈过冲或反复来回震荡 */
    assert(max_overshoot < 0.65f);
    assert(sign_flips <= 1);
    assert(fabsf(vel_big) < 0.05f);
    printf("PASS stick-release coast: max_overshoot=%.3f rad (%.1f deg), sign_flips=%d\n",
           max_overshoot, max_overshoot * 57.2958f, sign_flips);
}

static void TestDmFaultAutoClearAndDiagCounters(void)
{
    sim_tick = 2000U;
    mock_rc_online = true;
    mock_dm_offline = false;
    mock_dm_state = DM_STATE_ENABLE;
    mock_dm_tx_status = HAL_OK;
    dm_speed_tx_count = dm_enable_tx_count = dm_disable_tx_count = dm_clear_err_tx_count = 0;

    BigYawLocalInit(sim_tick);
    double_yaw.rc_online = true;
    double_yaw.timing_ok = true;

    /* 1. 正常在线 */
    BigYawLocalObserve(sim_tick);
    assert(big_yaw.debug.motor_online && big_yaw.debug.offline_count == 0U);

    /* 2. DM4310 报 0x0D 通讯丢失：自动发 ClearErr，不发 Disable，且 200ms 限频 */
    mock_dm_state = DM_STATE_COMMUNICATION_LOSS;
    BigYawLocalObserve(sim_tick);
    BigYawLocalSendCmd(sim_tick);
    assert(dm_clear_err_tx_count == 1 && dm_disable_tx_count == 0);
    assert(big_yaw.debug.last_fault_state == DM_STATE_COMMUNICATION_LOSS);

    sim_tick += 50U;
    BigYawLocalObserve(sim_tick);
    BigYawLocalSendCmd(sim_tick);
    assert(dm_clear_err_tx_count == 1); /* 限频内不重复发 */

    sim_tick += BIG_YAW_FAULT_CLEAR_PERIOD_MS;
    BigYawLocalObserve(sim_tick);
    BigYawLocalSendCmd(sim_tick);
    assert(dm_clear_err_tx_count == 2);

    /* 3. 清错后进入 DISABLE：自动发 Enable 恢复 */
    mock_dm_state = DM_STATE_DISABLE;
    sim_tick += BIG_YAW_STATE_COMMAND_PERIOD_MS;
    BigYawLocalObserve(sim_tick);
    BigYawLocalSendCmd(sim_tick);
    assert(dm_enable_tx_count == 1);

    /* 4. 硬件过温故障（0x0B）：绝不自动 ClearErr，必须发 Disable 保护 */
    mock_dm_state = DM_STATE_MOS_OVER_TEMPERATURE;
    sim_tick += BIG_YAW_FAULT_CLEAR_PERIOD_MS;
    BigYawLocalObserve(sim_tick);
    BigYawLocalSendCmd(sim_tick);
    assert(dm_clear_err_tx_count == 2);
    assert(dm_disable_tx_count >= 1);
    assert(big_yaw.debug.last_fault_state == DM_STATE_MOS_OVER_TEMPERATURE);

    /* 5. CAN 发送失败（HAL_BUSY）累计 tx_fail_count */
    mock_dm_state = DM_STATE_ENABLE;
    mock_dm_tx_status = HAL_BUSY;
    sim_tick += 2U;
    BigYawLocalObserve(sim_tick);
    BigYawLocalSendCmd(sim_tick);
    assert(!big_yaw.debug.tx_ok && big_yaw.debug.tx_fail_count == 1U);

    /* 6. 持续离线超过 50ms 去抖门限：offline_count 在下降沿自增 1 次 */
    mock_dm_tx_status = HAL_OK;
    mock_dm_offline = true;
    sim_tick += 30U;
    BigYawLocalObserve(sim_tick);
    assert(big_yaw.debug.motor_online && big_yaw.debug.offline_count == 0U);
    sim_tick += 30U;
    BigYawLocalObserve(sim_tick);
    assert(!big_yaw.debug.motor_online && big_yaw.debug.offline_count == 1U);
    sim_tick += 10U;
    BigYawLocalObserve(sim_tick);
    assert(big_yaw.debug.offline_count == 1U); /* 不重复累加 */

    printf("PASS DM fault auto-clear & diag counters (clear=%d, en=%d, dis=%d, tf=%lu, off=%lu)\n",
           dm_clear_err_tx_count, dm_enable_tx_count, dm_disable_tx_count,
           (unsigned long)big_yaw.debug.tx_fail_count,
           (unsigned long)big_yaw.debug.offline_count);
}

static void TestBigYawHomeRampNotClobberedByReset(void)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    memset(&big_yaw, 0, sizeof(big_yaw));
    double_yaw.home_state = DOUBLE_YAW_HOME_READY;
    big_yaw.debug.home_state = BIG_YAW_HOME_CENTER;
    big_yaw.debug.relative_angle_rad = -0.8f;
    double_yaw.dt = 0.002f;

    /* 小 Yaw 已 READY 而大 Yaw 仍在回中时，ResetControl 不得清零 big_yaw.ctrl.last_rate_cmd_rad_s */
    for (int k = 0; k < 80; ++k) {
        ResetControl();
        GimbalConsole();
    }
    assert(big_yaw.debug.joint_rate_target_rad_s >= 0.99f);
    printf("PASS big yaw home ramp preserved across ResetControl: rate=%.3f rad/s\n",
           big_yaw.debug.joint_rate_target_rad_s);
}

int main(void)
{
    TestAsymmetricAccelDecel();
    TestStickReleaseCoastOvershoot();
    TestDmFaultAutoClearAndDiagCounters();
    TestBigYawHomeRampNotClobberedByReset();
    printf("ALL BIG YAW DECEL & FAULT TESTS PASSED\n");
    return 0;
}
