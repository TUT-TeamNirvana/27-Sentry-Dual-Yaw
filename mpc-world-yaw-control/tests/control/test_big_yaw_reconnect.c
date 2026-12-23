#include <assert.h>
#include <stdio.h>
#define BIG_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static uint32_t tick = 1000U;
static bool peer = true, command_valid = true;
static float command_target = 1.1f; /* >10° 退出阈值，应跟随 */
static uint8_t command_request = BIG_YAW_REQUEST_AIM;
static float imu_yaw, imu_rate;
static BigYawFeedback_t last_feedback;
uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }
void GetMotorMeasure(Motor_s *motor) { (void)motor; }
bool IMU_ReadHeading(IMUHeading_t *out)
{ *out = (IMUHeading_t){.ready = 1, .yaw_rad = imu_yaw, .yaw_rate_rad_s = imu_rate}; return true; }
bool BoardLinkPeerOnline(void) { return peer; }
bool ChassisReadYawRateEstimate(ChassisYawRateEstimate_t *out)
{
    *out = (ChassisYawRateEstimate_t){.yaw_rate_rad_s = imu_rate,
        .wheel_yaw_rate_rad_s = imu_rate, .sample_ms = tick,
        .flags = CHASSIS_YAW_RATE_VALID};
    return true;
}
void BoardLinkPublishBigYawFeedback(const BigYawFeedback_t *feedback) { last_feedback = *feedback; }
bool BoardLinkGetBigYawCommand(BigYawCommand_t *out)
{ *out = (BigYawCommand_t){.relative_target_rad = command_target, .request = command_request, .valid = command_valid}; return command_valid; }

int main(void)
{
    big_yaw_motor.offline = false;
    big_yaw_motor.fdb.state = DM_STATE_ENABLE;
    big_yaw_motor.fdb.pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD;
    debug.initialized = debug.configured = true;
    debug.home_state = BIG_YAW_HOME_READY;
    last_control_ms = tick - 10U;
    GimbalObserver(); GimbalConsole();
    assert(debug.armed && debug.home_state == BIG_YAW_HOME_READY);
    assert((last_feedback.flags & BIG_YAW_RATE_VALID) != 0U);
    peer = command_valid = false;
    tick += 10U;
    GimbalObserver(); GimbalConsole();
    assert(!debug.armed && big_yaw_motor.set.vel == 0.0f);
    assert(debug.home_state == BIG_YAW_HOME_READY);
    peer = command_valid = true;
    tick += 10U;
    GimbalObserver(); GimbalConsole();
    assert(debug.armed && debug.home_state == BIG_YAW_HOME_READY);
    assert(fabsf(debug.reference_rad - debug.accumulated_angle_rad - 1.1f) < 0.0001f);
    assert(BIG_YAW_MOTOR_SIGN * big_yaw_motor.set.vel > 0.0f);

    /* 死区内（≤DEADBAND）：大 Yaw 停输出并粘住 */
    command_target = 0.5f * BIG_YAW_FOLLOW_DEADBAND_RAD;
    tick += 10U;
    GimbalObserver(); GimbalConsole();
    assert(big_yaw_cmd_hold);
    assert(big_yaw_motor.set.vel == 0.0f);

    /* 全向搜寻（SCAN）不受小死区阻挡：立即退出死区并转向目标 */
    command_request = BIG_YAW_REQUEST_SCAN;
    tick += 10U;
    GimbalObserver(); GimbalConsole();
    assert(!big_yaw_cmd_hold);
    assert(BIG_YAW_MOTOR_SIGN * big_yaw_motor.set.vel > 0.0f);
    command_request = BIG_YAW_REQUEST_AIM;
    tick += 10U;
    GimbalObserver(); GimbalConsole();
    assert(big_yaw_cmd_hold);
    assert(big_yaw_motor.set.vel == 0.0f);

    /* 仍不超过退出阈（DEADBAND_OUT）：保持停 */
    command_target = 0.5f * (BIG_YAW_FOLLOW_DEADBAND_RAD +
                             BIG_YAW_FOLLOW_DEADBAND_OUT_RAD);
    tick += 10U;
    GimbalObserver(); GimbalConsole();
    assert(big_yaw_cmd_hold);
    assert(big_yaw_motor.set.vel == 0.0f);

    /* 超过退出阈：恢复跟随 */
    command_target = 1.5f * BIG_YAW_FOLLOW_DEADBAND_OUT_RAD;
    tick += 10U;
    GimbalObserver(); GimbalConsole();
    assert(!big_yaw_cmd_hold);
    assert(BIG_YAW_MOTOR_SIGN * big_yaw_motor.set.vel > 0.0f);

    for (unsigned i = 0; i < 20U; ++i) {
        tick += 10U;
        GimbalObserver(); GimbalConsole();
    }
    const float encoder_only_output = big_yaw_motor.set.vel;
    assert(BIG_YAW_MOTOR_SIGN * encoder_only_output > 0.0f);

    imu_yaw = 2.2f;
    imu_rate = -1.4f;
    debug.reference_rad = debug.accumulated_angle_rad;
    tick += 10U;
    GimbalObserver(); GimbalConsole();
    assert(fabsf(big_yaw_motor.set.vel - encoder_only_output) < 0.0001f);

    command_target = -1.1f;
    for (unsigned i = 0; i < 5U; ++i) {
        tick += 10U;
        GimbalObserver(); GimbalConsole();
    }
    assert(BIG_YAW_MOTOR_SIGN * big_yaw_motor.set.vel < 0.0f);
    puts("PASS big yaw: sticky ±5/10 deg deadband, reconnect and IMU independence");
    return 0;
}
