/* 遥感输入初始化门控与 pitch 上电回水平测试（独立文件，不改动主干与既有测试）。
 * 覆盖：
 *   1. 任一初始化项未完成时，遥感/键鼠输入全部为 0，导航置无效；
 *   2. 下板底盘就绪标志缺任一位时仍屏蔽；
 *   3. 全部就绪后遥感恢复生效；
 *   4. pitch IMU 需持续稳定在水平容差内才置 ready，未 ready 不锁当前姿态。 */
#include <assert.h>
#include <stdio.h>
#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static int16_t yaw_stick, pitch_stick;
static uint8_t left_switch = RC_SW_MID, right_switch = RC_SW_MID;
static uint16_t keys;
static uint8_t mouse_press_r;
static bool mock_mit_ready;
static uint8_t mock_chassis_flags;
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
/* 日志桩：UpdatePitchHome 的 LOGINFO 在 PC 链路下会引用 RTT 打印。 */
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

/* 生产路径由 GimbalObserver 中的 ReadBoardSnapshots 写入 chassis_ready_flags；
 * 测试直接调用 GimbalReference，因此这里同时设置 mock 与对应状态。 */
static void SetChassisFlags(uint8_t flags)
{
    mock_chassis_flags = flags;
    double_yaw.chassis_ready_flags = flags;
}

/* 全部初始化项就绪的基线；单项测试时在此基础上改一项。 */
static void PrimeAllReady(void)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    double_yaw.home_state = DOUBLE_YAW_HOME_READY;
    double_yaw.timing_ok = true;
    double_yaw.dt = 0.01f;
    double_yaw.now = 1000U;
    double_yaw.last_update_ms = 1000U;
    double_yaw.encoder_angle = 0.2f;
    double_yaw.imu_yaw_angle = 0.6f;
    double_yaw.feedback.relative_angle = 0.4f;
    double_yaw.feedback.seen = double_yaw.status.seen = true;
    double_yaw.feedback.flags = DOUBLE_YAW_BIG_READY | DOUBLE_YAW_RATE_VALID;
    double_yaw.big_target = 0.4f;
#if PC_LINK_ENABLE
    double_yaw.world_pose_valid = true;
    double_yaw.world_pose.pitch = 0.0f;
    double_yaw.world_pose.pitch_rate = 0.0f;
    double_yaw.pitch_home_ready = true;
#endif
    mock_mit_ready = true;
    SetChassisFlags(CHASSIS_READY_INITIALIZED | CHASSIS_READY_MOTORS_ONLINE |
                    CHASSIS_READY_IMU);
    left_switch = RC_SW_MID;
    right_switch = RC_SW_MID;
    keys = 0U;
    mouse_press_r = 0U;
    yaw_stick = pitch_stick = 0;
#if PC_LINK_ENABLE
    memset(&mock_pc, 0, sizeof(mock_pc));
#endif
}

/* 推满右摇杆、按住 W，用来检查遥感输入是否真的生效。 */
static void PushFullStickInput(void)
{
    yaw_stick = 660;
    pitch_stick = 660;
    left_switch = RC_SW_UP;
    keys = KEY_PRESSED_OFFSET_W;
}

static void TestBlockedUntilAllReady(void)
{
    PrimeAllReady();
    PushFullStickInput();
    double_yaw.home_state = DOUBLE_YAW_HOME_CENTER; /* 小 Yaw 未回零 */
    GimbalReference();
    assert(!double_yaw.init_complete);
    assert(RemoteAxis(RC_CH_RIGHT_HORIZONTAL) == 0.0f);
    assert(RemoteAxis(RC_CH_RIGHT_VERTICAL) == 0.0f);
    assert(!double_yaw.navigation.valid);
    puts("PASS rc gate: blocked while small yaw homing");
}

static void TestBlockedWhenChassisNotReady(void)
{
    const uint8_t cases[] = {
        0U,
        CHASSIS_READY_MOTORS_ONLINE | CHASSIS_READY_IMU,       /* 未初始化 */
        CHASSIS_READY_INITIALIZED | CHASSIS_READY_IMU,         /* 轮电机编码器离线 */
        CHASSIS_READY_INITIALIZED | CHASSIS_READY_MOTORS_ONLINE, /* 底盘 IMU 未就绪 */
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        PrimeAllReady();
        PushFullStickInput();
        SetChassisFlags(cases[i]);
        GimbalReference();
        assert(!double_yaw.init_complete);
        assert(RemoteAxis(RC_CH_RIGHT_HORIZONTAL) == 0.0f);
        assert(!double_yaw.navigation.valid);
    }
    puts("PASS rc gate: blocked when any chassis readiness bit is missing");
}

static void TestBlockedWhenPitchNotReady(void)
{
    PrimeAllReady();
    PushFullStickInput();
    mock_mit_ready = false; /* EL05 未 MIT 就绪 */
    GimbalReference();
    assert(!double_yaw.init_complete);
    assert(RemoteAxis(RC_CH_RIGHT_VERTICAL) == 0.0f);
    puts("PASS rc gate: blocked while EL05 MIT not ready");
}

static void TestKeyboardAndMouseBlocked(void)
{
    PrimeAllReady();
    PushFullStickInput();
    right_switch = RC_SW_DOWN;
    mouse_press_r = 1U;
    double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
    SetChassisFlags(0U);
    GimbalReference();
    assert(!double_yaw.init_complete);
    assert(!double_yaw.navigation.valid);
    assert(double_yaw.navigation.wz_rad_s == 0.0f);
    assert(!GimbalVisionFireAllowed());
    puts("PASS rc gate: keyboard, mouse and fire blocked");
}

static void TestUnblockedWhenAllReady(void)
{
    PrimeAllReady();
    PushFullStickInput();
    GimbalReference();
    assert(double_yaw.init_complete);
    assert(RemoteAxis(RC_CH_RIGHT_HORIZONTAL) != 0.0f);
    assert(RemoteAxis(RC_CH_RIGHT_VERTICAL) != 0.0f);
    puts("PASS rc gate: enabled once all initialization complete");
}

/* 上电完成后锁存：运行中掉线不得重新屏蔽遥感。 */
static void TestGateLatchedAfterInit(void)
{
    PrimeAllReady();
    PushFullStickInput();
    GimbalReference();
    assert(double_yaw.init_complete);

    double_yaw.world_pose_valid = false; /* IMU 掉线 */
    GimbalReference();
    assert(double_yaw.init_complete);
    assert(RemoteAxis(RC_CH_RIGHT_HORIZONTAL) != 0.0f);

    SetChassisFlags(0U); /* 底盘就绪位掉线 */
    GimbalReference();
    assert(double_yaw.init_complete);
    assert(RemoteAxis(RC_CH_RIGHT_VERTICAL) != 0.0f);

    double_yaw.status.seen = double_yaw.feedback.seen = false; /* 下板链路掉线 */
    GimbalReference();
    assert(double_yaw.init_complete);
    puts("PASS rc gate: latched after init, mid-run dropouts do not re-block");
}

#if PC_LINK_ENABLE
static void TestPitchHomeSettles(void)
{
    PrimeAllReady();
    SetChassisFlags(0U); /* 保持未完成，只看 pitch 回零 */
    double_yaw.pitch_home_ready = false;
    double_yaw.world_pose.pitch = 0.3f; /* 下垂 0.3 rad，远超容差 */
    double_yaw.world_pose.pitch_rate = 0.0f;
    for (int i = 0; i < 30; ++i) {
        double_yaw.now += 10U;
        GimbalReference();
    }
    assert(!double_yaw.pitch_home_ready);
    assert(!double_yaw.init_complete);

    /* 水平且静止持续 150 ms 后置 ready。 */
    double_yaw.world_pose.pitch = 0.005f;
    for (int i = 0; i < 20; ++i) {
        double_yaw.now += 10U;
        GimbalReference();
    }
    assert(double_yaw.pitch_home_ready);
    puts("PASS pitch home: settles to IMU level and holds ready");
}

static void TestPitchHomeNotLatchedWhenDrooped(void)
{
    /* pitch 未回零时，激活不得把参考锁到当前下垂姿态。 */
    PrimeAllReady();
    double_yaw.pitch_home_ready = false;
    double_yaw.world_pose.pitch = 0.3f;
    double_yaw.was_active = false;
    double_yaw.manual_pitch_imu_ref_valid = false;
    double_yaw.now += 10U;
    GimbalReference();
    assert(fabsf(double_yaw.manual_pitch_imu_ref) < 0.0001f);
    puts("PASS pitch home: activation does not latch drooped pitch");
}
#endif

int main(void)
{
    TestBlockedUntilAllReady();
    TestBlockedWhenChassisNotReady();
    TestBlockedWhenPitchNotReady();
    TestKeyboardAndMouseBlocked();
    TestUnblockedWhenAllReady();
    TestGateLatchedAfterInit();
#if PC_LINK_ENABLE
    TestPitchHomeSettles();
    TestPitchHomeNotLatchedWhenDrooped();
#endif
    puts("PASS rc init gate and pitch home");
    return 0;
}
