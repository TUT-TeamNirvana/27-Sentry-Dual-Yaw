/* 小 Yaw 回零平滑积分克服静摩擦 + 抗 1 RPM 量化高频抖动单元测试（独立新建）。
 * 覆盖：
 *   1. enc=0.088 rad (5.0°)、motor_speed=0、dt=0.002s 时，约 0.3s 内输出平滑爬升超过 -2500（突破静摩擦），
 *      且每拍电压变化量受 DOUBLE_YAW_HOME_OUTPUT_SLEW * dt 限制；
 *   2. motor_speed 在 ±1 RPM (±0.105 rad/s) 量化跳变时，单拍输出跳变 <= 126 且平滑；
 *   3. 进入容差 |enc| <= DOUBLE_YAW_HOME_TOLERANCE_RAD 或 encoder_angle 过零换向时，speed_pid.Iout 立即清零。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static uint32_t sim_tick = 1000U;
static bool mock_rc_online = true;

uint32_t HAL_GetTick(void) { return sim_tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }

bool RC_ReadSnapshot(RC_ctrl_t *out)
{
    memset(out, 0, sizeof(*out));
    out->rc.s[RC_SW_LEFT] = RC_SW_DOWN;
    out->rc.s[RC_SW_RIGHT] = RC_SW_MID;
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
        motor->offline = false;
        motor->fdb.state = DM_STATE_ENABLE;
        motor->fdb.pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD;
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

static void TestSmallYawHomeBreaksStictionSmoothly(void)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    memset(&big_yaw, 0, sizeof(big_yaw));
    double_yaw.home_state = DOUBLE_YAW_HOME_CENTER;
    double_yaw.encoder_angle = 0.088f; /* 5.0° 静摩擦卡滞场景 */
    double_yaw.motor_speed = 0.0f;
    double_yaw.dt = 0.002f;
    big_yaw.debug.home_state = BIG_YAW_HOME_READY;

    const float max_dv = DOUBLE_YAW_HOME_OUTPUT_SLEW * double_yaw.dt;
    float prev_out = double_yaw.output;
    for (int k = 0; k < 150; ++k) { /* 0.30 s */
        GimbalConsole();
        assert(fabsf(double_yaw.output - prev_out) <= max_dv + 1e-3f);
        prev_out = double_yaw.output;
    }
    assert(double_yaw.output < -2500.0f);
    assert(fabsf(double_yaw.speed_pid.Iout) <= DOUBLE_YAW_HOME_SPEED_IOUT_MAX + 1e-3f);
    printf("PASS small yaw home stiction ramp: out@0.3s=%.1f, iout=%.1f\n",
           double_yaw.output, double_yaw.speed_pid.Iout);
}

static void TestSmallYawHomeRpmQuantizationSmooth(void)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    memset(&big_yaw, 0, sizeof(big_yaw));
    double_yaw.home_state = DOUBLE_YAW_HOME_CENTER;
    double_yaw.encoder_angle = 0.0f; /* 容差内无积分扰动，孤立验证 ±1 RPM 跳变影响 */
    double_yaw.dt = 0.002f;
    big_yaw.debug.home_state = BIG_YAW_HOME_READY;

    const float one_rpm_rad_s = 0.105f;
    const float max_dv = DOUBLE_YAW_HOME_OUTPUT_SLEW * double_yaw.dt;
    float max_step = 0.0f;
    float prev_out = 0.0f;
    for (int k = 0; k < 40; ++k) {
        double_yaw.motor_speed = (k % 2 == 0) ? one_rpm_rad_s : -one_rpm_rad_s;
        GimbalConsole();
        float step = fabsf(double_yaw.output - prev_out);
        if (step > max_step) max_step = step;
        assert(step <= max_dv + 1e-3f);
        assert(step <= 126.0f + 1e-3f);
        prev_out = double_yaw.output;
    }
    printf("PASS 1 RPM quantization damping: max_step=%.1f <= 126\n", max_step);
}

static void TestSmallYawHomeIntegralResetOnSettleAndZeroCross(void)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    memset(&big_yaw, 0, sizeof(big_yaw));
    double_yaw.home_state = DOUBLE_YAW_HOME_CENTER;
    double_yaw.encoder_angle = 0.088f;
    double_yaw.motor_speed = 0.0f;
    double_yaw.dt = 0.002f;
    big_yaw.debug.home_state = BIG_YAW_HOME_READY;

    for (int k = 0; k < 50; ++k) GimbalConsole();
    assert(double_yaw.speed_pid.Iout < -500.0f);

    /* 越过中位（encoder_angle 反向且超出容差）：Iout 立即清零防反冲 */
    double_yaw.encoder_angle = -0.07f;
    GimbalConsole();
    assert(double_yaw.speed_pid.Iout == 0.0f);

    /* 再次累积后进入 ±3° 容差内：Iout 立即清零 */
    for (int k = 0; k < 50; ++k) GimbalConsole();
    assert(double_yaw.speed_pid.Iout > 500.0f);
    double_yaw.encoder_angle = 0.5f * DOUBLE_YAW_HOME_TOLERANCE_RAD;
    GimbalConsole();
    assert(double_yaw.speed_pid.Iout == 0.0f);
    printf("PASS small yaw home integral reset on zero-cross & tolerance\n");
}

int main(void)
{
    TestSmallYawHomeBreaksStictionSmoothly();
    TestSmallYawHomeRpmQuantizationSmooth();
    TestSmallYawHomeIntegralResetOnSettleAndZeroCross();
    printf("ALL SMALL YAW HOME STICTION TESTS PASSED\n");
    return 0;
}
