/* 大 Yaw 迁上板后：下板反馈仅为角速度遥测。
 * status.seen=1 且 feedback.seen=0 时，init_complete 仍应成立；
 * 旧 MOTOR_ONLINE / feedback.seen 门槛不得再卡遥控。独立新文件。 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static bool mock_mit_ready = true;
static uint8_t mock_chassis_flags =
    CHASSIS_READY_INITIALIZED | CHASSIS_READY_MOTORS_ONLINE | CHASSIS_READY_IMU;
#if PC_LINK_ENABLE
static PcUsbSnapshot mock_pc;
static fp32 mock_ins_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
#endif

bool RC_ReadSnapshot(RC_ctrl_t *out)
{
    memset(out, 0, sizeof(*out));
    out->rc.s[RC_SW_LEFT] = RC_SW_MID;
    out->rc.s[RC_SW_RIGHT] = RC_SW_MID;
    return true;
}
void PID_clear(pid_type_def *pid) { memset(pid, 0, sizeof(*pid)); }
float PID_calc(pid_type_def *pid, float measure, float target)
{
    (void)pid;
    return target - measure;
}
void GetMotorMeasure(Motor_s *motor) { (void)motor; }
bool BoardLinkGetStatus(BoardControlStatus_t *out)
{
    memset(out, 0, sizeof(*out));
    return false;
}
bool BoardLinkGetBigYawFeedback(BigYawFeedback_t *out)
{
    memset(out, 0, sizeof(*out));
    return false;
}
bool BoardLinkGetChassisReadiness(BoardChassisReadiness_t *out)
{
    memset(out, 0, sizeof(*out));
    out->flags = mock_chassis_flags;
    return true;
}
void BoardLinkPublishNavigation(const BoardNavigation_t *value) { (void)value; }
void BoardLinkPublishBigYawCommand(const BigYawCommand_t *value) { (void)value; }
void BoardLinkPublishUpperState(const BoardUpperState_t *value) { (void)value; }
bool BoardLinkGetRefereeState(BoardRefereeState_t *out)
{
    if (out == NULL) return false;
    memset(out, 0, sizeof(*out));
    return false;
}
float GetImuVelocity(uint8_t axis) { (void)axis; return 0.0f; }
float GetImuAngle(uint8_t axis) { (void)axis; return 0.0f; }
int SEGGER_RTT_printf(unsigned BufferIndex, const char *sFormat, ...)
{
    (void)BufferIndex;
    (void)sFormat;
    return 0;
}
bool LingzuPitchMitReady(void) { return mock_mit_ready; }
float LingzuPitchJointPosition(void) { return 0.0f; }
void LingzuPitchSetJointTarget(float target_rad) { (void)target_rad; }
void LingzuPitchSetJointVelocity(float velocity_rad_s) { (void)velocity_rad_s; }
void LingzuPitchSetTorqueFeedforward(float torque_nm) { (void)torque_nm; }
void LingzuPitchSetLinkOnline(bool online) { (void)online; }
void LingzuPitchStep(bool online, bool control_allowed, int16_t stick)
{
    (void)online;
    (void)control_allowed;
    (void)stick;
}
bool LingzuPitchOnline(void) { return true; }
HAL_StatusTypeDef CanCmdDjiMotorChecked(uint8_t can, uint16_t std_id,
    int16_t i1, int16_t i2, int16_t i3, int16_t i4)
{
    (void)can; (void)std_id; (void)i1; (void)i2; (void)i3; (void)i4;
    return HAL_OK;
}
#if PC_LINK_ENABLE
void WorldYawReset(WorldYawState *state)
{
    if (state) memset(state, 0, sizeof(*state));
}
void WorldPitchReset(WorldPitchState *state)
{
    if (state) memset(state, 0, sizeof(*state));
}
void WorldYawStep(WorldYawState *state, const WorldYawConfig *config,
                  const WorldYawInput *input, WorldYawOutput *out)
{
    (void)state; (void)config; (void)input;
    if (out) memset(out, 0, sizeof(*out));
}
void WorldPitchStep(WorldPitchState *state, const WorldPitchConfig *config,
                    const WorldPitchInput *input, WorldPitchOutput *out)
{
    (void)state; (void)config; (void)input;
    if (out) memset(out, 0, sizeof(*out));
}
void PcUsbRead(PcUsbSnapshot *out)
{
    if (out == NULL) return;
    *out = mock_pc;
}
void PcUsbSetState(const SpGimbalState *state) { (void)state; }
const fp32 *get_INS_quat_point(void) { return mock_ins_quat; }
#endif

static void PrimeReadyExceptFeedback(void)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    memset(&big_yaw, 0, sizeof(big_yaw));
    double_yaw.home_state = DOUBLE_YAW_HOME_READY;
    double_yaw.timing_ok = true;
    double_yaw.dt = 0.01f;
    double_yaw.now = 1000U;
    double_yaw.last_update_ms = 1000U;
    double_yaw.status.seen = true;     /* 下板 status 在线 */
    double_yaw.feedback.seen = false;  /* 故意无角速度反馈 */
    double_yaw.feedback.flags = 0U;
    big_yaw.debug.home_state = BIG_YAW_HOME_READY;
    big_yaw.debug.configured = true;
    big_yaw.debug.motor_online = true;
    mock_mit_ready = true;
    double_yaw.chassis_ready_flags = mock_chassis_flags;
#if PC_LINK_ENABLE
    double_yaw.world_pose_valid = true;
    double_yaw.world_pose.pitch = 0.0f;
    double_yaw.world_pose.pitch_rate = 0.0f;
    double_yaw.pitch_home_ready = true;
    memset(&mock_pc, 0, sizeof(mock_pc));
#endif
}

int main(void)
{
    PrimeReadyExceptFeedback();
    GimbalReference();
    assert(double_yaw.init_complete);
    assert(double_yaw.status.seen);
    assert(!double_yaw.feedback.seen);

    /* status 掉线仍应在首次完成前挡住（未锁存前）。 */
    PrimeReadyExceptFeedback();
    double_yaw.status.seen = false;
    GimbalReference();
    assert(!double_yaw.init_complete);

    puts("PASS peer feedback gate: init needs status.seen, not feedback.seen");
    return 0;
}
