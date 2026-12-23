#include <assert.h>
#include <stdio.h>
#define DOUBLE_YAW_DIAG_LOG 0
/* 测试覆盖：保留键鼠模式分支的既有断言（主干默认关闭左上键鼠入口）。 */
#define KEYBOARD_MODE_ENTRY_ENABLE 1
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static int16_t yaw_stick, pitch_stick;
static uint8_t left_switch = RC_SW_MID, right_switch = RC_SW_MID;
static uint16_t keys;
static uint8_t mouse_press_r;
#if PC_LINK_ENABLE
static PcUsbSnapshot mock_pc;
static fp32 mock_ins_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
#endif

bool RC_ReadSnapshot(RC_ctrl_t *out)
{
    memset(out, 0, sizeof(*out));
    out->rc.s[RC_SW_LEFT] = left_switch;
    out->rc.s[RC_SW_RIGHT] = right_switch;
    out->key.v = keys;
    out->rc.ch[RC_CH_RIGHT_HORIZONTAL] = yaw_stick;
    out->rc.ch[RC_CH_RIGHT_VERTICAL] = pitch_stick;
    out->mouse.press_r = mouse_press_r;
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
void BoardLinkPublishNavigation(const BoardNavigation_t *value) { (void)value; }
void BoardLinkPublishBigYawCommand(const BigYawCommand_t *value) { (void)value; }
void BoardLinkPublishUpperState(const BoardUpperState_t *value) { (void)value; }
bool BoardLinkGetRefereeState(BoardRefereeState_t *out)
{
    if (out == NULL) return false;
    memset(out, 0, sizeof(*out));
    return false;
}
/* 初始化门控桩：默认全部就绪，使既有用例保持原有语义。 */
bool BoardLinkGetChassisReadiness(BoardChassisReadiness_t *out)
{
    memset(out, 0, sizeof(*out));
    out->flags = CHASSIS_READY_INITIALIZED | CHASSIS_READY_MOTORS_ONLINE |
                 CHASSIS_READY_IMU;
    return true;
}
int SEGGER_RTT_printf(unsigned BufferIndex, const char *sFormat, ...)
{
    (void)BufferIndex;
    (void)sFormat;
    return 0;
}
bool LingzuPitchMitReady(void) { return true; }
float GetImuVelocity(uint8_t axis)
{
    (void)axis;
    return 0.0f;
}
float GetImuAngle(uint8_t axis)
{
    (void)axis;
    return 0.0f;
}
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
    (void)state;
    (void)config;
    (void)input;
    if (out) memset(out, 0, sizeof(*out));
}
void WorldPitchStep(WorldPitchState *state, const WorldPitchConfig *config,
                    const WorldPitchInput *input, WorldPitchOutput *out)
{
    (void)state;
    (void)config;
    (void)input;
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

static void PrimeUpperReady(void)
{
    double_yaw.home_state = DOUBLE_YAW_HOME_READY;
    double_yaw.timing_ok = true;
    double_yaw.dt = 0.01f;
    double_yaw.encoder_angle = 0.2f;
    double_yaw.imu_yaw_angle = 0.6f;
    double_yaw.imu_yaw_rate = 0.0f;
    double_yaw.feedback.relative_angle = 0.4f;
    double_yaw.feedback.chassis_rate = 0.0f;
    double_yaw.feedback.seen = double_yaw.status.seen = true;
    double_yaw.feedback.flags = DOUBLE_YAW_BIG_READY | DOUBLE_YAW_RATE_VALID;
    double_yaw.speed_feedforward = 0.7f;
    double_yaw.big_target = 0.4f;
    /* 初始化门控：pitch 已回水平；有 PC 链路时 IMU 有效。 */
    double_yaw.pitch_home_ready = true;
    /* 生产路径由 ReadBoardSnapshots 写入；本测试只跑 Reference，直接给出下板就绪。 */
    double_yaw.chassis_ready_flags = CHASSIS_READY_INITIALIZED |
        CHASSIS_READY_MOTORS_ONLINE | CHASSIS_READY_IMU;
#if PC_LINK_ENABLE
    double_yaw.world_pose_valid = true;
#endif
    left_switch = RC_SW_MID;
    right_switch = RC_SW_MID;
    keys = 0U;
    mouse_press_r = 0U;
    yaw_stick = pitch_stick = 0;
#if PC_LINK_ENABLE
    memset(&mock_pc, 0, sizeof(mock_pc));
#endif
}

int main(void)
{
    assert(fabsf(SpinWaveTarget(-0.5f * DOUBLE_YAW_PI) - CHASSIS_SPIN_WZ_MIN) < 0.0001f);
    assert(fabsf(SpinWaveTarget(0.0f) - CHASSIS_SPIN_WZ_CENTER) < 0.0001f);
    assert(fabsf(SpinWaveTarget(0.5f * DOUBLE_YAW_PI) - CHASSIS_SPIN_WZ_MAX) < 0.0001f);
    assert(fabsf(SpinWaveTarget(DOUBLE_YAW_PI) - CHASSIS_SPIN_WZ_CENTER) < 0.0001f);
    assert(fabsf(SpinWaveTarget(1.5f * DOUBLE_YAW_PI) - CHASSIS_SPIN_WZ_MIN) < 0.0001f);
    /* 0.4~1.2 转/秒 对应 2.513~7.540 rad/s。 */
    assert(fabsf(CHASSIS_SPIN_WZ_MIN - 0.4f * 2.0f * DOUBLE_YAW_PI) < 0.0001f);
    assert(fabsf(CHASSIS_SPIN_WZ_MAX - 1.2f * 2.0f * DOUBLE_YAW_PI) < 0.0001f);

    PrimeUpperReady();
    GimbalReference();
    assert(double_yaw.active && double_yaw.command_valid);
    assert(fabsf(double_yaw.manual_heading - 0.6f) < 0.0001f);
    assert(double_yaw.speed_feedforward == 0.0f);
    /* 右拨杆中位已删除底盘跟随：回落 NORMAL，旋转指令为0。 */
    assert(double_yaw.navigation.mode == BOARD_MODE_NORMAL && double_yaw.navigation.wz_rad_s == 0.0f);
    /* encoder=0.2(>10°) 在死区外：大 Yaw 跟随编码器归中。 */
    assert(!double_yaw.big_yaw_follow_hold);
    assert(fabsf(double_yaw.big_target -
                 (double_yaw.feedback.relative_angle + double_yaw.encoder_angle)) < 0.0001f);
    /* 取值由死区宏推导：进入区(≤DEADBAND) 进入死区；回升到 (DEADBAND,OUT] 仍粘住；
     * 回到 0.2(>OUT) 再次退出。 */
    double_yaw.encoder_angle = 0.5f * BIG_YAW_FOLLOW_DEADBAND_RAD;
    GimbalReference();
    assert(double_yaw.big_yaw_follow_hold);
    assert(fabsf(double_yaw.big_target - double_yaw.feedback.relative_angle) < 0.0001f);
    double_yaw.encoder_angle = 0.5f * (BIG_YAW_FOLLOW_DEADBAND_RAD +
                                       BIG_YAW_FOLLOW_DEADBAND_OUT_RAD);
    GimbalReference();
    assert(double_yaw.big_yaw_follow_hold);
    assert(fabsf(double_yaw.big_target - double_yaw.feedback.relative_angle) < 0.0001f);
    double_yaw.encoder_angle = 0.2f;
    GimbalReference();
    assert(!double_yaw.big_yaw_follow_hold);
    /* 退出小陀螺后底盘仍在减速：非 SPIN 但底盘实测在转时仍要反向补偿，
     * 否则大 Yaw 会瞬间失去反向速度、再靠 P 项慢慢追回。 */
    {
        const float gain = (1.0f + BIG_YAW_ANGLE_KD) / BIG_YAW_RATE_FF_KV;
        double_yaw.feedback.chassis_rate = 1.0f;
        GimbalReference();
        assert(double_yaw.navigation.mode == BOARD_MODE_NORMAL);
        assert(fabsf(double_yaw.chassis_rate_ff + 1.0f * gain) < 0.0001f);
        double_yaw.feedback.chassis_rate = 0.05f; /* 低于唤醒阈值：静止噪声不补偿 */
        GimbalReference();
        assert(double_yaw.chassis_rate_ff == 0.0f);
        double_yaw.feedback.chassis_rate = 1.0f;
        double_yaw.feedback.flags |= BIG_YAW_RATE_DEGRADED; /* 速度反馈降级：不补偿 */
        GimbalReference();
        assert(double_yaw.chassis_rate_ff == 0.0f);
        double_yaw.feedback.flags &= ~BIG_YAW_RATE_DEGRADED;
    }
    const float follow_wz_before_spin = double_yaw.navigation.wz_rad_s;
    const float big_target_before_spin = double_yaw.big_target;
    right_switch = RC_SW_UP;
    GimbalReference();
    assert(double_yaw.navigation.mode == BOARD_MODE_SPIN);
    /* 小陀螺不再叠 wz/Kp 角度偏移（会在 |wz|>π·Kp 时回绕）：目标仍为 rel+enc，
     * 反向补偿改走速度前馈 -wz·(1+Kd)/KV。 */
    assert(fabsf(double_yaw.big_target - big_target_before_spin) < 0.0001f);
    assert(fabsf(double_yaw.chassis_rate_ff -
                 (-double_yaw.feedback.chassis_rate * (1.0f + BIG_YAW_ANGLE_KD) /
                  BIG_YAW_RATE_FF_KV)) < 0.0001f);
    assert(double_yaw.navigation.wz_rad_s > 0.0f);
    assert(fabsf(double_yaw.navigation.wz_rad_s - follow_wz_before_spin) <=
           CHASSIS_SPIN_SLEW_RATE * double_yaw.dt + 0.0001f);
    for (unsigned i = 0; i < 400U; ++i) {
        GimbalReference();
        assert(double_yaw.navigation.wz_rad_s > 0.0f);
        if (i > 100U) {
            assert(double_yaw.navigation.wz_rad_s <= CHASSIS_SPIN_WZ_MAX + 0.0001f);
            assert(double_yaw.navigation.wz_rad_s >= CHASSIS_SPIN_WZ_MIN - 0.0001f);
        }
    }
    const float spin_wz_before_keyboard_block = double_yaw.navigation.wz_rad_s;
    left_switch = RC_SW_UP;
    right_switch = RC_SW_UP;
    GimbalReference();
    assert(double_yaw.navigation.mode == BOARD_MODE_NORMAL);
    assert(double_yaw.navigation.wz_rad_s > 0.0f);
    assert(spin_wz_before_keyboard_block - double_yaw.navigation.wz_rad_s <=
           CHASSIS_SPIN_SLEW_RATE * double_yaw.dt + 0.0001f);
    left_switch = RC_SW_DOWN;
    right_switch = RC_SW_DOWN;
    const float spin_wz_before_exit = double_yaw.navigation.wz_rad_s;
    GimbalReference();
    assert(double_yaw.navigation.mode == BOARD_MODE_NORMAL);
    assert(double_yaw.navigation.wz_rad_s >= 0.0f);
    assert(spin_wz_before_exit - double_yaw.navigation.wz_rad_s <=
           CHASSIS_SPIN_SLEW_RATE * double_yaw.dt + 0.0001f);
    /* 从最高转速按斜率衰减到 0 所需拍数（由宏推导，留 20 拍余量）。 */
    const unsigned decel_steps = (unsigned)(CHASSIS_SPIN_WZ_MAX /
        (CHASSIS_SPIN_SLEW_RATE * double_yaw.dt)) + 20U;
    for (unsigned i = 0; i < decel_steps; ++i) GimbalReference();
    assert(double_yaw.navigation.wz_rad_s == 0.0f);
    left_switch = RC_SW_UP;
    keys = KEY_PRESSED_OFFSET_W | KEY_PRESSED_OFFSET_Q;
    GimbalReference();
    assert(double_yaw.navigation.vx_m_s > 0.0f && double_yaw.navigation.wz_rad_s > 0.0f);
    right_switch = RC_SW_UP;
    GimbalReference();
    assert(double_yaw.navigation.vx_m_s == 0.0f && double_yaw.navigation.wz_rad_s == 0.0f);
    left_switch = right_switch = RC_SW_MID;
    keys = 0U;
    yaw_stick = 300;
    GimbalReference();
    const float right_heading = double_yaw.manual_heading;
    yaw_stick = -300;
    GimbalReference();
    assert(right_heading < 0.6f && double_yaw.manual_heading > right_heading);
    yaw_stick = 0;
    pitch_stick = 330;
    const float pitch_before = double_yaw.pitch_target_joint;
    GimbalReference();
    assert(double_yaw.pitch_target_joint > pitch_before);
    const float positive_pitch_velocity = double_yaw.pitch_velocity_joint;
    assert(positive_pitch_velocity > 0.0f && positive_pitch_velocity < DOUBLE_YAW_PITCH_RC_MAX_RATE);
    pitch_stick = -330;
    GimbalReference();
    assert(fabsf(double_yaw.pitch_target_joint - pitch_before) < 0.0001f);
    assert(fabsf(double_yaw.pitch_velocity_joint + positive_pitch_velocity) < 0.0001f);
    pitch_stick = 20;
    GimbalReference();
    assert(double_yaw.pitch_velocity_joint == 0.0f);
    assert(fabsf(double_yaw.pitch_target_joint - pitch_before) < 0.0001f);
    pitch_stick = 660;
    for (unsigned i = 0; i < 200U; ++i) GimbalReference();
    /* IMU 参考饱和会在关节到达上限前清零速度，关节最多少走一拍（RC_MAX_RATE·dt）。 */
    assert(double_yaw.pitch_target_joint <= GIMBAL_UPPER_LIMIT_PITCH);
    assert(double_yaw.pitch_target_joint >=
           GIMBAL_UPPER_LIMIT_PITCH - DOUBLE_YAW_PITCH_RC_MAX_RATE * double_yaw.dt);
    assert(double_yaw.pitch_velocity_joint == 0.0f);
    pitch_stick = -660;
    for (unsigned i = 0; i < 400U; ++i) GimbalReference();
    assert(double_yaw.pitch_target_joint == GIMBAL_LOWER_LIMIT_PITCH);
    assert(double_yaw.pitch_velocity_joint == 0.0f);
    pitch_stick = 0;
    double_yaw.manual_heading = -2.0f;
    double_yaw.status.seen = double_yaw.feedback.seen = false;
    GimbalReference();
    assert(!double_yaw.active && !double_yaw.command_valid && !double_yaw.navigation.valid);
    assert(double_yaw.home_state == DOUBLE_YAW_HOME_READY);
    double_yaw.status.seen = double_yaw.feedback.seen = true;
    GimbalReference();
    assert(double_yaw.active && double_yaw.command_valid);
    assert(fabsf(double_yaw.manual_heading - 0.6f) < 0.0001f);
    double_yaw.home_state = DOUBLE_YAW_HOME_CENTER;
    double_yaw.status.seen = false;
    GimbalReference();
    assert(double_yaw.home_state == DOUBLE_YAW_HOME_WAIT);

    /* 大偏差：小 Yaw 停在软限位；编码器在死区内时大 Yaw 目标锁相对角。 */
    PrimeUpperReady();
    double_yaw.imu_yaw_angle = 0.0f;
    double_yaw.encoder_angle = 0.0f;
    double_yaw.big_target = 0.0f;
    double_yaw.big_yaw_follow_hold = false;
    double_yaw.manual_heading = 0.0f;
    yaw_stick = -660; /* 逆时针拉满，manual lead 朝正方向累加 */
    for (unsigned i = 0; i < 80U; ++i) GimbalReference();
    const float err = remainderf(double_yaw.manual_heading - double_yaw.imu_yaw_angle,
                                 2.0f * DOUBLE_YAW_PI);
    assert(fabsf(err) > DOUBLE_YAW_SMALL_LIMIT_RAD);
    assert(fabsf(remainderf(double_yaw.small_target - double_yaw.imu_yaw_angle,
                            2.0f * DOUBLE_YAW_PI)) <=
           DOUBLE_YAW_SMALL_LIMIT_RAD + 0.0001f);
    assert(double_yaw.big_yaw_follow_hold);
    assert(fabsf(remainderf(double_yaw.big_target -
                            double_yaw.feedback.relative_angle,
                            2.0f * DOUBLE_YAW_PI)) < 0.0001f);

#if PC_LINK_ENABLE
    /* Mode3：锁存世界目标；platform_yaw 变而指令不变时，相对 big_target 跟着改。 */
    PrimeUpperReady();
    mouse_press_r = 1U;
    left_switch = RC_SW_MID;
    right_switch = RC_SW_MID;
    mock_pc.online = true;
    mock_pc.command_valid = true;
    mock_pc.command.mode = SP_VISION_SEARCH;
    mock_pc.command.big_yaw_yaw = 0.5f;
    mock_pc.command.big_yaw_pitch = 0.1f;
    /* Observer 才读 USB；本测试只跑 Reference，直接注入快照。 */
    double_yaw.pc = mock_pc;
    double_yaw.world_pose_valid = true;
    double_yaw.world_pose.platform_yaw = 0.2f;
    GimbalReference();
    assert(double_yaw.search_latched);
    assert(double_yaw.search_world_goal_valid);
    assert(fabsf(remainderf(double_yaw.search_world_goal - 0.7f,
                            2.0f * DOUBLE_YAW_PI)) < 0.0001f);
    assert(fabsf(double_yaw.big_target -
                 (double_yaw.feedback.relative_angle + 0.5f)) < 0.0001f);
    assert(fabsf(double_yaw.small_target -
                 (double_yaw.imu_yaw_angle - double_yaw.encoder_angle)) < 0.0001f);
    const float latched_world_goal = double_yaw.search_world_goal;
    double_yaw.encoder_angle = 0.35f; /* 若误走编码器归中，会盖掉扫描目标 */
    double_yaw.world_pose.platform_yaw = 0.35f;
    double_yaw.feedback.relative_angle = 0.55f;
    right_switch = RC_SW_UP;
    double_yaw.feedback.chassis_rate = 1.2f;
    GimbalReference();
    assert(double_yaw.navigation.mode == BOARD_MODE_SPIN);
    assert(double_yaw.search_latched);
    assert(fabsf(remainderf(double_yaw.search_world_goal - latched_world_goal,
                            2.0f * DOUBLE_YAW_PI)) < 0.0001f);
    {
        const float rel_err = remainderf(latched_world_goal - 0.35f,
                                         2.0f * DOUBLE_YAW_PI);
        assert(fabsf(remainderf(double_yaw.big_target - (0.55f + rel_err),
                                2.0f * DOUBLE_YAW_PI)) < 0.0001f);
    }
    /* 无世界姿态时仍可相对角锁存，小陀螺下冻住目标并按底盘角速度补偿。 */
    PrimeUpperReady();
    double_yaw.search_latched = false;
    double_yaw.search_world_goal_valid = false;
    double_yaw.last_visual_mode = SP_VISION_IDLE;
    mock_pc.online = true;
    mock_pc.command_valid = true;
    mock_pc.command.mode = SP_VISION_SEARCH;
    mock_pc.command.big_yaw_yaw = 0.5f;
    double_yaw.pc = mock_pc;
    double_yaw.world_pose_valid = false;
    GimbalReference();
    assert(double_yaw.search_latched && !double_yaw.search_world_goal_valid);
    const float search_big_target = double_yaw.big_target;
    right_switch = RC_SW_UP;
    double_yaw.feedback.chassis_rate = 1.2f;
    GimbalReference();
    assert(double_yaw.navigation.mode == BOARD_MODE_SPIN);
    assert(double_yaw.big_target < search_big_target);
    assert(fabsf((double_yaw.big_target - search_big_target) +
                 1.2f * double_yaw.dt) < 0.0001f);
#endif

    puts("PASS upper gimbal: yaw reconnect and bounded manual Pitch target");
    return 0;
}
