/* 大 Yaw 迁至上板 CAN2 + 方案 B 解耦优化单元测试（独立新建，不动既有测试与主干）。
 * 覆盖：
 *   1. 连续软死区无边界阶跃、进死区无反向急刹；
 *   2. 加速度限幅与前馈一阶低通平滑（启动/松杆均满足 |dv/dt| <= a_max）；
 *   3. NaN/Inf 拦截、上下限钳位、断流归零；
 *   4. 载弹大惯量（空弹/满弹两组时间常数）闭环追随仿真无耦合震荡；
 *   5. 小陀螺变速下反向前馈使小 Yaw 编码器远离 ±70° 限位；
 *   6. 上板本地 DM4310 回零、50ms 在线去抖与初始化门控。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static uint32_t sim_tick = 1000U;
static int16_t yaw_stick;
static uint8_t left_switch = RC_SW_DOWN, right_switch = RC_SW_MID;
static bool mock_rc_online = true;
static bool mock_dm_offline = false;
static uint8_t mock_dm_state = DM_STATE_ENABLE;
static float mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD;
static float mock_dm_vel = 0.0f;
static float mock_chassis_rate = 0.0f;
static uint8_t mock_feedback_flags = BIG_YAW_RATE_VALID;
static uint8_t mock_feedback_seq = 0U;
static uint8_t mock_status_flags = 0U;
static bool mock_peer_online = true;
static float last_dm_vel_cmd = 0.0f;
static int dm_speed_tx_count = 0;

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
    last_dm_vel_cmd = motor->set.vel;
    dm_speed_tx_count++;
    return HAL_OK;
}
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
    out->flags = mock_status_flags;
    return mock_peer_online;
}
bool BoardLinkGetBigYawFeedback(BigYawFeedback_t *out)
{
    memset(out, 0, sizeof(*out));
    out->chassis_rate_rad_s = mock_chassis_rate;
    out->flags = mock_feedback_flags;
    out->seq = mock_feedback_seq;
    out->sample_ms = sim_tick;
    return mock_peer_online;
}
bool BoardLinkGetChassisReadiness(BoardChassisReadiness_t *out)
{
    memset(out, 0, sizeof(*out));
    out->flags = CHASSIS_READY_INITIALIZED | CHASSIS_READY_MOTORS_ONLINE | CHASSIS_READY_IMU;
    return mock_peer_online;
}
void BoardLinkPublishNavigation(const BoardNavigation_t *v) { (void)v; }
float GetImuAngle(uint8_t axis) { (void)axis; return 0.0f; }
float GetImuVelocity(uint8_t axis) { (void)axis; return 0.0f; }
int SEGGER_RTT_printf(unsigned idx, const char *fmt, ...) { (void)idx; (void)fmt; return 0; }

static void TestSoftDeadbandAndNoReverseBrake(void)
{
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    const float dt = 0.01f;

    /* 死区内（<=2°）：输出严格为 0，绝不发反向速度急刹 */
    float v = BigYawStepControl(&st, 0.5f * BIG_YAW_SOFT_DEADBAND_RAD, 0.0f, 0.0f, dt, true, &dbg);
    assert(v == 0.0f && dbg.follow_hold && dbg.d_term_rad_s == 0.0f);

    /* 刚越过死区 0.001 rad：输出连续从极小值起步，无边界阶跃 */
    v = BigYawStepControl(&st, BIG_YAW_SOFT_DEADBAND_RAD + 0.001f, 0.0f, 0.0f, dt, true, &dbg);
    assert(v > 0.0f && v < 0.005f && !dbg.follow_hold);

    /* 正在正转时重新落入死区：只按斜坡减速归 0，绝不反号急刹 */
    st.last_rate_cmd_rad_s = 1.0f;
    for (int i = 0; i < 20; ++i) {
        v = BigYawStepControl(&st, 0.2f * BIG_YAW_SOFT_DEADBAND_RAD, 0.0f, 0.0f, dt, true, &dbg);
        assert(v >= 0.0f);
    }
    /* Mode 3 搜索模式（use_deadband=false）：不吃 2° 死区且采用更高搜索增益 BIG_YAW_SEARCH_KP */
    BigYawControllerState_t search_st = {0};
    GimbalYawDoubleDebug_t search_dbg = {0};
    float vs = BigYawStepControl(&search_st, 0.02f, 0.0f, 0.0f, dt, false, &search_dbg);
    assert(!search_dbg.follow_hold && fabsf(search_dbg.p_term_rad_s - BIG_YAW_SEARCH_KP * 0.02f) < 1e-5f);
    assert(vs > 0.0f);
}

static void TestAccelSlewAndNanGuard(void)
{
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    const float dt = 0.01f;
    float prev = 0.0f;

    /* 满误差 + 满杆前馈：每拍加速度不超过 BIG_YAW_ACCEL_MAX_RAD_S2 */
    for (int i = 0; i < 80; ++i) {
        float v = BigYawStepControl(&st, 1.0f, 6.5f, 0.0f, dt, true, &dbg);
        assert(fabsf(v - prev) <= BIG_YAW_ACCEL_MAX_RAD_S2 * dt + 1e-4f);
        assert(fabsf(v) <= BIG_YAW_SPEED_MAX_RAD_S + 1e-4f);
        prev = v;
    }
    assert(prev > 4.0f);

    /* 松杆瞬间前馈断崖跌 0：受非对称减速限幅保护（DECEL >= ACCEL），且最终平滑回到 0 */
    for (int i = 0; i < 100; ++i) {
        float v = BigYawStepControl(&st, 0.0f, 0.0f, 0.0f, dt, true, &dbg);
        assert(fabsf(v - prev) <= BIG_YAW_DECEL_MAX_RAD_S2 * dt + 1e-4f);
        prev = v;
    }
    assert(fabsf(prev) < 0.01f);

    /* NaN / Inf 拦截 */
    float bad = BigYawStepControl(&st, NAN, INFINITY, -INFINITY, dt, true, &dbg);
    assert(isfinite(bad));
    assert(BigYawStepControl(&st, 0.5f, 0.0f, 0.0f, 0.0f, true, &dbg) == 0.0f);
}

static void SimulateLoadedBigYaw(float motor_tau_s, const char *label)
{
    /* 二阶载弹大惯量模型：
     * - 小 Yaw 高带宽稳住世界航向 psi_small = 0.60 rad（约 34°）；
     * - 大 Yaw 速度环响应为一阶惯性（空弹 tau=0.04s，满弹 tau=0.12s）；
     * - 小 Yaw 编码器角 enc = psi_small - theta_big（单板零跨板延迟）。 */
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    const float dt = 0.01f;
    const float psi_target = 0.60f;
    float theta_big = 0.0f;
    float vel_big = 0.0f;
    float max_overshoot = 0.0f;
    int sign_flips_after_1s = 0;
    float prev_vel = 0.0f;

    for (int k = 0; k < 300; ++k) { /* 3.0 s */
        const float enc = psi_target - theta_big;
        const float v_cmd = BigYawStepControl(&st, enc, 0.0f, 0.0f, dt, true, &dbg);
        /* 模拟 DM4310 速度环 + 载弹惯量滞后 */
        vel_big += (dt / (motor_tau_s + dt)) * (v_cmd - vel_big);
        theta_big += vel_big * dt;
        if (theta_big > psi_target) {
            const float os = theta_big - psi_target;
            if (os > max_overshoot) max_overshoot = os;
        }
        if (k > 100 && prev_vel * vel_big < -1e-4f) sign_flips_after_1s++;
        prev_vel = vel_big;
    }
    /* 最终落在软死区（2°=0.035 rad）附近，超调 < 3°，且 1s 后无反复过零震荡 */
    assert(fabsf(psi_target - theta_big) <= BIG_YAW_SOFT_DEADBAND_RAD + 0.01f);
    assert(max_overshoot < 0.052f);
    assert(sign_flips_after_1s == 0);
    assert(fabsf(vel_big) < 0.02f);
    printf("PASS closed-loop %s (tau=%.2fs): final_err=%.4f rad, overshoot=%.4f rad\n",
           label, motor_tau_s, psi_target - theta_big, max_overshoot);
}

static void SimulateSpinCompensation(void)
{
    /* 小陀螺正弦变速（按真车斜坡 3.6 rad/s^2 起步，0.4~1.2 rev/s），满弹惯量 tau=0.10s */
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    const float dt = 0.01f;
    float theta_chassis = 0.0f;
    float theta_big = 0.0f;
    float vel_big = 0.0f;
    float wz = 0.0f;
    float phase = -0.5f * DOUBLE_YAW_PI;
    float max_abs_enc = 0.0f;

    for (int k = 0; k < 500; ++k) {
        const float desired_wz = CHASSIS_SPIN_WZ_CENTER +
            CHASSIS_SPIN_WZ_AMPLITUDE * sinf(phase);
        const float step = CHASSIS_SPIN_SLEW_RATE * dt;
        wz += Clamp(desired_wz - wz, -step, step);
        phase = WrapAngle(phase + (2.0f * DOUBLE_YAW_PI / CHASSIS_SPIN_PERIOD_S) * dt);

        const float enc = -(theta_chassis + theta_big); /* 枪口锁世界 0 rad */
        const float v_cmd = BigYawStepControl(&st, enc, 0.0f, -wz, dt, true, &dbg);
        vel_big += (dt / (0.10f + dt)) * (v_cmd - vel_big);
        theta_big += vel_big * dt;
        theta_chassis += wz * dt;
        if (fabsf(enc) > max_abs_enc) max_abs_enc = fabsf(enc);
    }
    /* 满弹惯量下，小 Yaw 编码器峰值远小于 ±70°(1.22 rad) 软限位 */
    assert(max_abs_enc < 0.45f);
    printf("PASS spin compensation (loaded): max |small_enc|=%.3f rad (< 1.22 limit)\n", max_abs_enc);
}

static void TestUpperLocalHomeAndDebounce(void)
{
    GimbalInit();
    assert(big_yaw.motor.can == 2U && big_yaw.motor.id == BIG_YAW_ID);
    assert(BIG_YAW_MOTOR_SIGN == -1);

    /* 完成小 Yaw + 本地大 Yaw 回零（均在中位） */
    for (int i = 0; i < 15; ++i) {
        sim_tick += 10U;
        GimbalObserver();
        GimbalReference();
        GimbalConsole();
        GimbalSendCmd();
    }
    assert(double_yaw.home_state == DOUBLE_YAW_HOME_READY);
    assert(big_yaw.debug.home_state == BIG_YAW_HOME_READY);
    assert(big_yaw.debug.ready);
    assert(double_yaw.init_complete);
    assert(dm_speed_tx_count > 0);

    /* 50ms 在线去抖：瞬断 30ms 仍视为在线，超过 50ms 才判离线并保护归零 */
    mock_dm_offline = true;
    for (int i = 0; i < 3; ++i) {
        sim_tick += 10U;
        GimbalObserver();
        assert(big_yaw.debug.motor_online);
    }
    for (int i = 0; i < 3; ++i) {
        sim_tick += 10U;
        GimbalObserver();
        GimbalReference();
        GimbalConsole();
    }
    assert(!big_yaw.debug.motor_online);
    assert(!double_yaw.active);
    assert(big_yaw.motor.set.vel == 0.0f);
    /* 裁判系统在线但云台 24V 被切断（阵亡）：立刻失活并清零所有积分与斜坡 */
    mock_dm_offline = false;
    sim_tick += 10U;
    GimbalObserver(); GimbalReference(); GimbalConsole();
    assert(double_yaw.active);
    double_yaw.speed_pid.Iout = 500.0f;
    big_yaw.ctrl.last_rate_cmd_rad_s = 2.0f;
    mock_status_flags = BOARD_REFEREE_ONLINE; /* 缺 BOARD_GIMBAL_POWER_ALLOWED */
    sim_tick += 10U;
    GimbalObserver(); GimbalReference(); GimbalConsole();
    assert(!double_yaw.active);
    assert(double_yaw.speed_pid.Iout == 0.0f);
    assert(big_yaw.ctrl.last_rate_cmd_rad_s == 0.0f);
    assert(big_yaw.motor.set.vel == 0.0f);

    /* 复活恢复云台 24V 供电：重新激活并正常恢复控制 */
    mock_status_flags = BOARD_REFEREE_ONLINE | BOARD_GIMBAL_POWER_ALLOWED;
    sim_tick += 10U;
    GimbalObserver(); GimbalReference(); GimbalConsole();
    assert(double_yaw.active);
    mock_status_flags = 0U;
    (void)last_dm_vel_cmd;
    puts("PASS upper-board CAN2 big yaw homing, debounce, referee power-off reset and fail-safe");
}

static void TestChassisImuAccelFeedforward(void)
{
    /* 验证方案 2：2ms 实测 IMU 角速度按 4.0 rad/s^2 匀加速时，
     * 前馈应包含 -rate - K_lead * alpha（即比纯 -rate 更负），且断流立刻归零。 */
    ResetControl();
    mock_peer_online = true;
    mock_feedback_flags = BIG_YAW_RATE_VALID;
    double_yaw.navigation.mode = BOARD_MODE_SPIN;
    float target_rate = 0.0f;
    float ff = 0.0f;
    for (int k = 0; k < 50; ++k) { /* 100ms @ 2ms */
        sim_tick += 2U;
        mock_feedback_seq++;
        mock_chassis_rate = 4.0f * (k * 0.002f); /* alpha = +4.0 rad/s^2 */
        ReadBoardSnapshots();
        ff = ChassisRateFeedforward(&target_rate);
    }
    /* 100ms 后 rate ≈ 0.392 rad/s，超前量 -0.04 * 4.0 = -0.16 rad/s */
    assert(fabsf(target_rate - (-mock_chassis_rate)) < 1e-4f);
    assert(ff < target_rate - 0.12f);

    /* 速度无效/降级时立刻归零并复位差分器 */
    mock_feedback_flags = BIG_YAW_RATE_DEGRADED;
    sim_tick += 2U;
    mock_feedback_seq++;
    ReadBoardSnapshots();
    ff = ChassisRateFeedforward(&target_rate);
    assert(ff == 0.0f && target_rate == 0.0f && !double_yaw.chassis_rate_diff_init);
    mock_feedback_flags = BIG_YAW_RATE_VALID;
    mock_chassis_rate = 0.0f;
    puts("PASS chassis 2ms IMU accel lead feedforward and fail-safe");
}

int main(void)
{
    TestSoftDeadbandAndNoReverseBrake();
    TestAccelSlewAndNanGuard();
    SimulateLoadedBigYaw(0.04f, "empty-hopper");
    SimulateLoadedBigYaw(0.12f, "full-hopper");
    SimulateSpinCompensation();
    TestUpperLocalHomeAndDebounce();
    TestChassisImuAccelFeedforward();
    puts("ALL BIG YAW COUPLING TESTS PASSED");
    return 0;
}
