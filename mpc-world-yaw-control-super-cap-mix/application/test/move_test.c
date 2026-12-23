/**
 * @file move_test.c
 * @brief Non-blocking motor bench tests using the STM32F4 CAN framework.
 */
#include "move_test.h"

#include "CAN_cmd_damiao.h"
#include "CAN_cmd_dji.h"
#include "CAN_cmd_lingzu.h"
#include "CAN_receive.h"
#include "motor.h"
#include "pid.h"
#include "stm32f4xx_hal.h"
#include <string.h>

/* Cortex-M上对齐的32位读写是原子的；volatile用于跨任务发布最新反馈。 */
static DMJ4310NativeSpeedLog_t DM_J4310_LOG;
static volatile bool DM_J4310_LOG_READY;

static void DMJ4310UpdateFeedback(
    const Motor_s *motor, float target_speed_rad_s)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    DM_J4310_LOG.feedback_speed_rad_s = motor->fdb.vel;
    DM_J4310_LOG.target_speed_rad_s = target_speed_rad_s;
    DM_J4310_LOG.motor_state = motor->fdb.state;
    DM_J4310_LOG.motor_offline = motor->offline;
    DM_J4310_LOG_READY = true;
    __set_PRIMASK(mask);
}

static void DMJ4310RecordTx(
    DMJ4310TxKind_e kind, float speed_rad_s, HAL_StatusTypeDef status)
{
    uint8_t data[8] = {0};
    uint8_t dlc = 8U;
    if (kind == DM_J4310_TX_SPEED) {
        dlc = 4U;
        memcpy(data, &speed_rad_s, sizeof(speed_rad_s));
    } else {
        memset(data, 0xFF, sizeof(data));
        data[7] = kind == DM_J4310_TX_ENABLE ? 0xFCU : 0xFDU;
    }

    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    DM_J4310_LOG.tx_std_id = (uint16_t)(MOTOR_TEST_DM_ID + DM_MODE_SPEED);
    DM_J4310_LOG.tx_dlc = dlc;
    memcpy(DM_J4310_LOG.tx_data, data, sizeof(data));
    DM_J4310_LOG.tx_kind = (uint8_t)kind;
    DM_J4310_LOG.tx_status = (uint8_t)status;
    if (kind == DM_J4310_TX_SPEED) DM_J4310_LOG.speed_tx_count++;
    else if (kind == DM_J4310_TX_ENABLE) DM_J4310_LOG.enable_tx_count++;
    else if (kind == DM_J4310_TX_DISABLE) DM_J4310_LOG.disable_tx_count++;
    if (status != HAL_OK) DM_J4310_LOG.tx_fail_count++;
    __set_PRIMASK(mask);
}

/* 编译期校验：MOTOR_TEST_MODE 取值必须在已定义测试模式范围内 */
#if (MOTOR_TEST_MODE < MOTOR_TEST_NONE) || \
    (MOTOR_TEST_MODE > MOTOR_TEST_DM_J4310_NATIVE_SPEED)
#error "Invalid MOTOR_TEST_MODE"
#endif
/* 编译期校验：各电机的 CAN 总线编号必须在 1~2 之间 */
#if (MOTOR_TEST_DJI_CAN < 1U) || (MOTOR_TEST_DJI_CAN > 2U) || \
    (MOTOR_TEST_LINGZU_CAN < 1U) || (MOTOR_TEST_LINGZU_CAN > 2U) || \
    (MOTOR_TEST_DM_CAN < 1U) || (MOTOR_TEST_DM_CAN > 2U) || \
    (MOTOR_TEST_GM6020_CAN < 1U) || (MOTOR_TEST_GM6020_CAN > 2U) || \
    (MOTOR_TEST_M2006_CAN < 1U) || (MOTOR_TEST_M2006_CAN > 2U) || \
    (MOTOR_TEST_M3508_CAN < 1U) || (MOTOR_TEST_M3508_CAN > 2U)
#error "Motor test CAN bus must be 1 or 2"
#endif
/* 编译期校验：DJI 电机 ID 必须在 1~8 之间 */
#if (MOTOR_TEST_DJI_ID < 1U) || (MOTOR_TEST_DJI_ID > 8U)
#error "DJI test motor ID must be in [1, 8]"
#endif
/* 编译期校验：联动测试的 M2006/M3508 电机 ID 必须在 1~8 之间 */
#if (MOTOR_TEST_M2006_ID < 1U) || (MOTOR_TEST_M2006_ID > 8U) || \
    (MOTOR_TEST_M3508_ID < 1U) || (MOTOR_TEST_M3508_ID > 8U)
#error "Dual DJI test motor ID must be in [1, 8]"
#endif
/* 编译期校验：Lingzu 电机 ID 必须在 1~LINGZU_NUM 之间 */
#if (MOTOR_TEST_LINGZU_ID < 1U) || (MOTOR_TEST_LINGZU_ID > LINGZU_NUM)
#error "Lingzu test motor ID is out of range"
#endif
/* 编译期校验：DM 电机 ID 必须在 1~DM_NUM 之间 */
#if (MOTOR_TEST_DM_ID < 1U) || (MOTOR_TEST_DM_ID > DM_NUM)
#error "DM test motor ID is out of range"
#endif
#if MOTOR_TEST_DM_J4310_FEEDBACK_ID > 0x7FFU
#error "DM-J4310 feedback ID must be an 11-bit standard CAN ID"
#endif
/* 编译期校验：GM6020 电机 ID 必须在 1~7 之间 */
#if (MOTOR_TEST_GM6020_ID < 1U) || (MOTOR_TEST_GM6020_ID > 7U)
#error "GM6020 test motor ID must be in [1, 7]"
#endif

static volatile bool move_test_enabled = true;
static bool move_test_started;

static float ClampFloat(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static void SendDjiSingle(uint8_t can, uint8_t id, int16_t command)
{
    int16_t slot[4] = {0, 0, 0, 0};
    const uint16_t group_id = id <= 4U ? 0x200U : 0x1FFU;
    slot[(id - 1U) % 4U] = command;
    (void)CanCmdDjiMotorChecked(
        can, group_id, slot[0], slot[1], slot[2], slot[3]);
}

static void SendDjiDual(
    uint8_t can1, uint8_t id1, int16_t command1,
    uint8_t can2, uint8_t id2, int16_t command2)
{
    const uint16_t group1 = id1 <= 4U ? 0x200U : 0x1FFU;
    const uint16_t group2 = id2 <= 4U ? 0x200U : 0x1FFU;
    if (can1 == can2 && group1 == group2) {
        int16_t slot[4] = {0, 0, 0, 0};
        slot[(id1 - 1U) % 4U] = command1;
        slot[(id2 - 1U) % 4U] = command2;
        (void)CanCmdDjiMotorChecked(
            can1, group1, slot[0], slot[1], slot[2], slot[3]);
    } else {
        SendDjiSingle(can1, id1, command1);
        SendDjiSingle(can2, id2, command2);
    }
}

static void SendGM6020Single(uint8_t can, uint8_t id, int16_t command)
{
    int16_t slot[4] = {0, 0, 0, 0};
    const uint16_t group_id =
        id <= 4U ? DJI_6020_MODE_VOLTAGE_1 : DJI_6020_MODE_VOLTAGE_2;
    slot[(id - 1U) % 4U] = command;
    (void)CanCmdDjiMotorChecked(
        can, group_id, slot[0], slot[1], slot[2], slot[3]);
}

static void DjiSpeedLoopTest(float target_speed_rpm, MotorType_e type)
{
    static Motor_s m3508;
    static Motor_s m2006;
    static pid_type_def m3508_pid;
    static pid_type_def m2006_pid;
    static bool m3508_initialized;
    static bool m2006_initialized;

    Motor_s *motor = type == DJI_M3508 ? &m3508 : &m2006;
    pid_type_def *pid = type == DJI_M3508 ? &m3508_pid : &m2006_pid;
    bool *initialized = type == DJI_M3508 ? &m3508_initialized : &m2006_initialized;
    const float max_command = type == DJI_M3508 ? 5000.0f : 3000.0f;

    if (!*initialized) {
        const fp32 m3508_param[3] = {235.0f, 0.01f, 0.1f};
        const fp32 m2006_param[3] = {280.0f, 0.3f, 0.5f};
        MotorInit(
            motor, MOTOR_TEST_DJI_ID, MOTOR_TEST_DJI_CAN, type, 1,
            type == DJI_M3508 ? 19.0f : 36.0f, DJI_CURRENT_MODE);
        PID_init(
            pid, PID_POSITION,
            type == DJI_M3508 ? m3508_param : m2006_param,
            max_command, 1000.0f);
        *initialized = true;
    }

    target_speed_rpm = ClampFloat(target_speed_rpm, -3000.0f, 3000.0f);
    GetMotorMeasure(motor);
    int16_t command = 0;
    if (motor->offline) {
        PID_clear(pid);
    } else {
        command = (int16_t)PID_calc(
            pid, motor->fdb.vel, target_speed_rpm * RPM_TO_OMEGA);
    }
    SendDjiSingle(MOTOR_TEST_DJI_CAN, MOTOR_TEST_DJI_ID, command);
}




bool MoveTestIsEnabled(void)
{
    return MOTOR_TEST_MODE != MOTOR_TEST_NONE;
}

void MoveTestSetEnabled(bool enabled)
{
    move_test_enabled = enabled;
}

void MoveTestRun(void)
{
    if (!move_test_enabled && !move_test_started) return;
    const bool enabled = move_test_enabled;
    if (enabled) move_test_started = true;
#if MOTOR_TEST_MODE == MOTOR_TEST_M3508_SPEED
    M3508SpeedLoopTest(enabled ? MOTOR_TEST_M3508_TARGET_RPM : 0.0f);
#elif MOTOR_TEST_MODE == MOTOR_TEST_M2006_SPEED
    M2006SpeedLoopTest(enabled ? MOTOR_TEST_M2006_TARGET_RPM : 0.0f);
#elif MOTOR_TEST_MODE == MOTOR_TEST_LINGZU_SPEED
    LingzuSpeedLoopTest(enabled ? MOTOR_TEST_LINGZU_TARGET_RPM : 0.0f);
#elif MOTOR_TEST_MODE == MOTOR_TEST_LINGZU_AND_M3508_SPEED
    LingzuM3508SpeedLoopTest(enabled ? MOTOR_TEST_LINGZU_TARGET_RPM : 0.0f);
#elif MOTOR_TEST_MODE == MOTOR_TEST_DM_J8009P_SPEED
    DMJ8009PSpeedLoopTest(enabled ? MOTOR_TEST_DM_TARGET_RPM : 0.0f);
#elif MOTOR_TEST_MODE == MOTOR_TEST_GM6020_SPEED
    GM6020SpeedLoopTest(enabled ? MOTOR_TEST_GM6020_TARGET_RPM : 0.0f);
#elif MOTOR_TEST_MODE == MOTOR_TEST_M2006_AND_M3508_SPEED
    M2006M3508SpeedLoopTest(
        enabled ? MOTOR_TEST_M2006_TARGET_RPM : 0.0f,
        enabled ? MOTOR_TEST_M3508_TARGET_RPM : 0.0f);
#elif MOTOR_TEST_MODE == MOTOR_TEST_M3508_ID1_TO_ID4_SPEED
    M3508Id1ToId4SpeedLoopTest(
        enabled ? MOTOR_TEST_M3508_TARGET_RPM : 0.0f);
#elif MOTOR_TEST_MODE == MOTOR_TEST_LINGZU_MOTION_HOLD_ZERO
    LingzuMotionHoldZeroTest(enabled);
#elif MOTOR_TEST_MODE == MOTOR_TEST_GM6020_HOLD_ZERO
    GM6020PositionHoldZeroTest(enabled);
#elif MOTOR_TEST_MODE == MOTOR_TEST_DM_J4310_NATIVE_SPEED
    DMJ4310NativeSpeedTest(MOTOR_TEST_DM_J4310_TARGET_RAD_S, enabled);
#else
    (void)enabled;
#endif
}

void M3508SpeedLoopTest(float target_speed_rpm)
{
    DjiSpeedLoopTest(target_speed_rpm, DJI_M3508);
}

void M3508Id1ToId4SpeedLoopTest(float target_speed_rpm)
{
    static Motor_s motors[4];
    static pid_type_def speed_pids[4];
    static bool initialized;
    int16_t commands[4] = {0, 0, 0, 0};
    uint8_t index;

    if (!initialized) {
        const fp32 speed_pid_param[3] = {235.0f, 0.01f, 0.1f};
        for (index = 0U; index < 4U; ++index) {
            MotorInit(
                &motors[index], (uint8_t)(index + 1U), MOTOR_TEST_M3508_CAN,
                DJI_M3508, 1, 19.0f, DJI_CURRENT_MODE);
            PID_init(
                &speed_pids[index], PID_POSITION, speed_pid_param,
                5000.0f, 1000.0f);
        }
        initialized = true;
    }

    target_speed_rpm = ClampFloat(target_speed_rpm, -3000.0f, 3000.0f);
    for (index = 0U; index < 4U; ++index) {
        GetMotorMeasure(&motors[index]);
        if (motors[index].offline) {
            PID_clear(&speed_pids[index]);
        } else {
            commands[index] = (int16_t)PID_calc(
                &speed_pids[index], motors[index].fdb.vel,
                target_speed_rpm * RPM_TO_OMEGA);
        }
    }

    (void)CanCmdDjiMotorChecked(
        MOTOR_TEST_M3508_CAN, 0x200U,
        commands[0], commands[1], commands[2], commands[3]);
}

void M2006SpeedLoopTest(float target_speed_rpm)
{
    DjiSpeedLoopTest(target_speed_rpm, DJI_M2006);
}

void M2006M3508SpeedLoopTest(float m2006_target_rpm, float m3508_target_rpm)
{
    static Motor_s m2006;
    static Motor_s m3508;
    static pid_type_def m2006_pid;
    static pid_type_def m3508_pid;
    static bool initialized;

    if (!initialized) {
        const fp32 m2006_param[3] = {280.0f, 0.3f, 0.5f};
        const fp32 m3508_param[3] = {235.0f, 0.01f, 0.1f};
        MotorInit(
            &m2006, MOTOR_TEST_M2006_ID, MOTOR_TEST_M2006_CAN,
            DJI_M2006, 1, 36.0f, DJI_CURRENT_MODE);
        PID_init(
            &m2006_pid, PID_POSITION, m2006_param, 3000.0f, 1000.0f);
        MotorInit(
            &m3508, MOTOR_TEST_M3508_ID, MOTOR_TEST_M3508_CAN,
            DJI_M3508, 1, 19.0f, DJI_CURRENT_MODE);
        PID_init(
            &m3508_pid, PID_POSITION, m3508_param, 5000.0f, 1000.0f);
        initialized = true;
    }

    m2006_target_rpm = ClampFloat(m2006_target_rpm, -3000.0f, 3000.0f);
    m3508_target_rpm = ClampFloat(m3508_target_rpm, -3000.0f, 3000.0f);

    int16_t command2006 = 0;
    int16_t command3508 = 0;

    GetMotorMeasure(&m2006);
    if (m2006.offline) {
        PID_clear(&m2006_pid);
    } else {
        command2006 = (int16_t)PID_calc(
            &m2006_pid, m2006.fdb.vel, m2006_target_rpm * RPM_TO_OMEGA);
    }

    GetMotorMeasure(&m3508);
    if (m3508.offline) {
        PID_clear(&m3508_pid);
    } else {
        command3508 = (int16_t)PID_calc(
            &m3508_pid, m3508.fdb.vel, m3508_target_rpm * RPM_TO_OMEGA);
    }

    SendDjiDual(
        MOTOR_TEST_M2006_CAN, MOTOR_TEST_M2006_ID, command2006,
        MOTOR_TEST_M3508_CAN, MOTOR_TEST_M3508_ID, command3508);
}

void GM6020SpeedLoopTest(float target_speed_rpm)
{
    static Motor_s motor;
    static pid_type_def speed_pid;
    static bool initialized;

    if (!initialized) {
        const fp32 speed_pid_param[3] = {500.0f, 0.1f, 0.0f};
        MotorInit(
            &motor, MOTOR_TEST_GM6020_ID, MOTOR_TEST_GM6020_CAN,
            DJI_M6020, 1, 1.0f, DJI_VOLTAGE_MODE);
        PID_init(
            &speed_pid, PID_POSITION, speed_pid_param,
            25000.0f, 5000.0f);
        initialized = true;
    }

    target_speed_rpm = ClampFloat(target_speed_rpm, -320.0f, 320.0f);
    GetMotorMeasure(&motor);

    int16_t voltage_command = 0;
    if (motor.offline) {
        PID_clear(&speed_pid);
    } else {
        voltage_command = (int16_t)PID_calc(
            &speed_pid, motor.fdb.vel, target_speed_rpm * RPM_TO_OMEGA);
    }
    SendGM6020Single(
        MOTOR_TEST_GM6020_CAN, MOTOR_TEST_GM6020_ID, voltage_command);
}

/**
 * @brief GM6020 串级位置闭环，保持电机逻辑零位。
 * @note  外环根据位置误差产生目标角速度，内环根据速度误差产生电压指令。
 *        本函数应每 2 ms 调用一次；motor.fdb.pos == 0 为逻辑零位。
 */
void GM6020PositionHoldZeroTest(bool enabled)
{
    static Motor_s motor;
    static pid_type_def position_pid;
    static pid_type_def speed_pid;
    static bool initialized;

    if (!initialized) {
        const fp32 position_pid_param[3] = {
            MOTOR_TEST_GM6020_POSITION_KP,
            0.0f,
            MOTOR_TEST_GM6020_POSITION_KD};
        const fp32 speed_pid_param[3] = {500.0f, 0.1f, 0.0f};

        MotorInit(
            &motor, MOTOR_TEST_GM6020_ID, MOTOR_TEST_GM6020_CAN,
            DJI_M6020, 1, 1.0f, DJI_VOLTAGE_MODE);
        PID_init(
            &position_pid, PID_POSITION, position_pid_param,
            MOTOR_TEST_GM6020_HOLD_MAX_SPEED,
            MOTOR_TEST_GM6020_HOLD_MAX_SPEED);
        PID_init(
            &speed_pid, PID_POSITION, speed_pid_param,
            25000.0f, 5000.0f);
        initialized = true;
    }

    GetMotorMeasure(&motor);
    if (!enabled || motor.offline) {
        PID_clear(&position_pid);
        PID_clear(&speed_pid);
        SendGM6020Single(MOTOR_TEST_GM6020_CAN, MOTOR_TEST_GM6020_ID, 0);
        return;
    }

    const float target_speed = PID_calc(&position_pid, motor.fdb.pos, 0.0f);
    const int16_t voltage_command = (int16_t)PID_calc(
        &speed_pid, motor.fdb.vel, target_speed);
    SendGM6020Single(
        MOTOR_TEST_GM6020_CAN, MOTOR_TEST_GM6020_ID, voltage_command);
}

void LingzuSpeedLoopTest(float target_speed_rpm)
{
    static Motor_s motor;
    static pid_type_def speed_pid;
    static uint8_t initialization_phase;
    static uint32_t phase_time;

    const uint32_t now = HAL_GetTick();
    if (initialization_phase == 0U) {
        const fp32 speed_pid_param[3] = {1.01f, 0.0f, 0.0f};
        MotorInit(
            &motor, MOTOR_TEST_LINGZU_ID, MOTOR_TEST_LINGZU_CAN,
            LINGZU_MOTOR, 1, 1.0f, LINGZU_MODE_CURRENT);
        PID_init(
            &speed_pid, PID_POSITION, speed_pid_param,
            LINGZU_CURRENT_LIMIT, LINGZU_CURRENT_LIMIT);
        (void)LingzuSetMode(&motor, LINGZU_MODE_CURRENT);
        phase_time = now;
        initialization_phase = 1U;
        return;
    }
    if (initialization_phase == 1U) {
        if ((uint32_t)(now - phase_time) < 4U) return;
        (void)LingzuEnable(&motor);
        phase_time = now;
        initialization_phase = 2U;
        return;
    }
    if (initialization_phase == 2U) {
        if ((uint32_t)(now - phase_time) < 4U) return;
        (void)LingzuSetActiveReport(&motor, true);
        initialization_phase = 3U;
    }

    GetMotorMeasure(&motor);
    if (motor.offline) {
        PID_clear(&speed_pid);
        motor.set.curr = 0.0f;
    } else {
        const float max_rpm = LINGZU_SPEED_LIMIT / RPM_TO_OMEGA;
        target_speed_rpm = ClampFloat(target_speed_rpm, -max_rpm, max_rpm);
        motor.set.curr = PID_calc(
            &speed_pid, motor.fdb.vel, target_speed_rpm * RPM_TO_OMEGA);
        motor.set.curr = ClampFloat(
            motor.set.curr, -LINGZU_CURRENT_LIMIT, LINGZU_CURRENT_LIMIT);
    }
    (void)LingzuCurrentControl(&motor);
}

void LingzuMotionHoldZeroTest(bool enabled)
{
    static Motor_s motor;
    static uint8_t initialization_phase;
    static uint32_t phase_time;

    const uint32_t now = HAL_GetTick();
    if (initialization_phase == 0U) {
        MotorInit(
            &motor, MOTOR_TEST_LINGZU_ID, MOTOR_TEST_LINGZU_CAN,
            LINGZU_MOTOR, 1, 1.0f, LINGZU_MODE_MOTION);
        (void)LingzuSetMode(&motor, LINGZU_MODE_MOTION);
        phase_time = now;
        initialization_phase = 1U;
        return;
    }
    if (initialization_phase == 1U) {
        if ((uint32_t)(now - phase_time) < 4U) return;
        (void)LingzuEnable(&motor);
        phase_time = now;
        initialization_phase = 2U;
        return;
    }
    if (initialization_phase == 2U) {
        if ((uint32_t)(now - phase_time) < 4U) return;
        (void)LingzuSetActiveReport(&motor, true);
        initialization_phase = 3U;
    }

    GetMotorMeasure(&motor);
    if (!enabled) {
        (void)LingzuStop(&motor, false);
        return;
    }

    motor.set.tor = 0.0f;
    motor.set.pos = 0.0f;
    motor.set.vel = 0.0f;
    if (motor.offline) {
        /* No valid feedback: do not generate position-holding torque. */
        (void)LingzuMotionControl(&motor, 0.0f, 0.0f);
        return;
    }
    (void)LingzuMotionControl(
        &motor, MOTOR_TEST_LINGZU_HOLD_KP, MOTOR_TEST_LINGZU_HOLD_KD);
}

void LingzuM3508SpeedLoopTest(float target_speed_rpm)
{
    M3508SpeedLoopTest(MOTOR_TEST_M3508_TARGET_RPM);
    LingzuSpeedLoopTest(target_speed_rpm);
}

void DMJ8009PSpeedLoopTest(float target_speed_rpm)
{
    static Motor_s motor;
    static bool initialized;

    if (!initialized) {
        MotorInit(
            &motor, MOTOR_TEST_DM_ID, MOTOR_TEST_DM_CAN,
            DM_8009, 1, 1.0f, DM_MODE_MIT);
        initialized = true;
    }

    GetMotorMeasure(&motor);
    if (motor.offline) {
        DmMitStop(&motor);
        return;
    }
    if (motor.fdb.state != DM_STATE_ENABLE) {
        if (motor.fdb.state == DM_STATE_DISABLE) DmEnable(&motor);
        else DmMitStop(&motor);
        return;
    }

    const float max_speed_rpm = DM_V_MAX / RPM_TO_OMEGA;
    motor.set.vel = ClampFloat(
        target_speed_rpm, -max_speed_rpm, max_speed_rpm) * RPM_TO_OMEGA;
    DmMitCtrlVelocity(&motor, 1.0f);
}

/**
 * @brief DM-J4310 驱动器原生速度模式台架测试。
 *
 * 控制帧依据 DM-J4310-2EC V1.2 使用说明书 V1.4：标准帧 ID 为
 * 0x200 + ESC_ID，当前 ESC_ID=5，故速度命令 ID 为 0x205；DLC=4，
 * 数据为小端 float，单位 rad/s。
 * 使用前必须通过上位机把 CTRL_MODE(0x0A) 设置并保存为 3（速度模式）。
 * 本函数非阻塞，应每 2 ms 调用一次；首次调用先发送使能帧，收到
 * ENABLE状态反馈后才开始发送速度帧。停止测试时会先发零速并周期失能。
 */
void DMJ4310NativeSpeedTest(float target_speed_rad_s, bool enabled)
{
    static Motor_s motor;
    static bool initialized;
    static bool enable_command_sent;
    static uint32_t last_instruction_ms;
    const uint32_t now = HAL_GetTick();

    if (!initialized) {
        MotorInit(
            &motor, MOTOR_TEST_DM_ID, MOTOR_TEST_DM_CAN,
            DM_4310, 1, MOTOR_TEST_DM_J4310_REDUCTION_RATIO, DM_MODE_SPEED);
        last_instruction_ms = now - 100U;
        initialized = true;
    }

    GetMotorMeasure(&motor);
    target_speed_rad_s = ClampFloat(
        target_speed_rad_s,
        -MOTOR_TEST_DM_J4310_MAX_SPEED_RAD_S,
        MOTOR_TEST_DM_J4310_MAX_SPEED_RAD_S);
    DMJ4310UpdateFeedback(&motor, enabled ? target_speed_rad_s : 0.0f);

    if (!enabled) {
        enable_command_sent = false;
        motor.set.vel = 0.0f;
        HAL_StatusTypeDef status = DmSpeedCtrlChecked(&motor);
        DMJ4310RecordTx(DM_J4310_TX_SPEED, motor.set.vel, status);
        if ((uint32_t)(now - last_instruction_ms) >= 100U) {
            status = DmDisableChecked(&motor);
            DMJ4310RecordTx(DM_J4310_TX_DISABLE, 0.0f, status);
            last_instruction_ms = now;
        }
        return;
    }

    if (!motor.offline && motor.fdb.state != DM_STATE_DISABLE &&
        motor.fdb.state != DM_STATE_ENABLE) {
        /* 驱动器错误状态下不发送速度目标，先请求失能。 */
        motor.set.vel = 0.0f;
        const HAL_StatusTypeDef status = DmDisableChecked(&motor);
        DMJ4310RecordTx(DM_J4310_TX_DISABLE, 0.0f, status);
        enable_command_sent = false;
        last_instruction_ms = now;
        return;
    }

    if (motor.offline || motor.fdb.state != DM_STATE_ENABLE) {
        /*
         * 上位机参数为 ESC_ID=5、MST_ID=0、CTRL_MODE=3。驱动器反馈确认
         * ENABLE 前只发送 0x205/DLC=8 的使能帧，不能提前发送速度目标。
         */
        if (!enable_command_sent ||
            (uint32_t)(now - last_instruction_ms) >= 100U) {
            motor.set.vel = 0.0f;
            const HAL_StatusTypeDef status = DmEnableChecked(&motor);
            DMJ4310RecordTx(DM_J4310_TX_ENABLE, 0.0f, status);
            enable_command_sent = status == HAL_OK;
            if (status == HAL_OK) last_instruction_ms = now;
        }
        return;
    }

    enable_command_sent = true;
    motor.set.vel = target_speed_rad_s;
    HAL_StatusTypeDef status = DmSpeedCtrlChecked(&motor);
    DMJ4310RecordTx(DM_J4310_TX_SPEED, motor.set.vel, status);
    if (status != HAL_OK) {
        motor.set.vel = 0.0f;
        status = DmDisableChecked(&motor);
        DMJ4310RecordTx(DM_J4310_TX_DISABLE, 0.0f, status);
        enable_command_sent = false;
        last_instruction_ms = now;
    }
}

/**
 * @brief 获取DM-J4310最近一次速度反馈，供USB CDC遥测任务读取。
 * @param speed_rad_s 返回速度，单位rad/s。
 * @return 已产生过反馈快照时返回true。
 */
bool DMJ4310NativeSpeedGetFeedback(float *speed_rad_s)
{
    DMJ4310NativeSpeedLog_t log;
    if (speed_rad_s == NULL || !DMJ4310NativeSpeedReadLog(&log)) return false;
    *speed_rad_s = log.feedback_speed_rad_s;
    return true;
}

bool DMJ4310NativeSpeedReadLog(DMJ4310NativeSpeedLog_t *log)
{
    if (log == NULL || !DM_J4310_LOG_READY) return false;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *log = DM_J4310_LOG;
    __set_PRIMASK(mask);
    return true;
}
