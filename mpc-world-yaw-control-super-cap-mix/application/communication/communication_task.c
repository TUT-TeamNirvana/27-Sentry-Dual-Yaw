#include "communication_task.h"

#include "CAN_communication.h"
#include "cmsis_os.h"
#include "dual_yaw_can.h"
#include "main.h"
#include "double_yaw_control.h"
#include "bsp_log.h"
#include "bsp_can.h"
#include "robot_param.h"

#if ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS
#include "chassis_omni.h"
#include "referee.h"
#else
#include "gimbal.h"
#include "shoot_fric_trigger.h"
#endif

// 任务相关时间（2 ms 轮询步进，内部按各帧独立周期与相位错峰发送）
#define BOARD_COMMUNICATION_TASK_INIT_TIME 100U
#define BOARD_COMMUNICATION_TASK_TIME_MS   2U

#if ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS
/* 收集下板（底盘）运行状态与裁判系统热量/弹速快照，写入板间链路发送缓存。 */
static void PublishLowerBoardSnapshots(void)
{
    BoardControlStatus_t value = {0};        /* index = 0: 控制状态（下板 -> 上板，10 ms） */
    RC_ctrl_t rc = {0};
    ChassisStatus_t chassis_status = {0};

    if (RC_ReadSnapshot(&rc)) value.flags |= BOARD_RC_ONLINE;
    value.pitch_channel = rc.rc.ch[RC_CH_RIGHT_VERTICAL];
    if (ChassisReadStatus(&chassis_status)) {
        if (chassis_status.initialized) value.flags |= BOARD_CHASSIS_INITIALIZED;
        if (chassis_status.armed) {
            value.flags |= BOARD_CHASSIS_ARMED;
            value.mode = chassis_status.mode == CHASSIS_SPIN ? BOARD_MODE_SPIN : BOARD_MODE_NORMAL;
        }
    }
    const bool referee_online = !GetRefereeOffline();
    if (referee_online) value.flags |= BOARD_REFEREE_ONLINE;
    if (GetRefereeGimbalPowerAllowed()) value.flags |= BOARD_GIMBAL_POWER_ALLOWED;
    BoardLinkPublishStatus(&value);

    /* index = 2: 裁判系统枪口热量与弹丸初速（下板 -> 上板，20 ms 错峰发送） */
    RefereeShootSnapshot_t referee = {0};
    const bool shoot_data_valid = GetRefereeShootSnapshot(&referee);
    BoardRefereeState_t referee_state = {
        .shooter_heat = (float)referee.heat,
        .shooter_heat_limit = (float)referee.heat_limit,
        .bullet_speed_m_s = referee.bullet_speed_m_s,
        .team_color = referee.team_color,
        .valid = shoot_data_valid,
    };
    BoardLinkPublishRefereeState(&referee_state);

    /* index = 3: 底盘就绪（初始化 + 轮电机编码器在线 + 底盘 IMU 就绪），上板据此放行遥感输入。 */
    BoardChassisReadiness_t readiness = {0};
    if (ChassisReadStatus(&chassis_status)) {
        if (chassis_status.initialized) readiness.flags |= CHASSIS_READY_INITIALIZED;
        if (chassis_status.motors_online) readiness.flags |= CHASSIS_READY_MOTORS_ONLINE;
        if (chassis_status.imu_ready) readiness.flags |= CHASSIS_READY_IMU;
    }
    BoardLinkPublishChassisReadiness(&readiness);
}
#else
/* 收集上板（云台+发射机构）状态快照，写入板间链路发送缓存（index = 2，20 ms 错峰发送）。 */
static void PublishUpperBoardSnapshots(void)
{
    BoardUpperState_t state = {0};
    (void)GimbalReadUpperState(&state);
#if (SHOOT_TYPE == SHOOT_FRIC_TRIGGER)
    const Shoot_s *shoot_state = ShootGetState();
    if (shoot_state != NULL) {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        state.bullet_freq_hz = shoot_state->reference.bullet_frequency;
        if (shoot_state->runtime.enabled) state.flags |= UPPER_SHOOT_ENABLED;
        if (shoot_state->runtime.fric_at_speed) state.flags |= UPPER_FRIC_READY;
        __set_PRIMASK(mask);
    }
#endif
    BoardLinkPublishUpperState(&state);
}
#endif

static void LogBoardLink(void)
{
    static uint32_t last_ms;
    const uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_ms) < 1000U) return;
    last_ms = now;
    BoardLinkTxDiagnostics_t tx;
    BoardLinkReadTxDiagnostics(&tx);
#if ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS
    BoardUpperState_t upper = {0};
    const bool upper_valid = BoardLinkGetUpperState(&upper);
    LOGINFO("[board] peer=%u tx=%lu busy=%lu err=%lu exp=%lu upper=%u flags=%u freq=%ld yaw=%ld pitch=%ld",
        (unsigned)BoardLinkPeerOnline(), (unsigned long)tx.accepted,
        (unsigned long)tx.busy, (unsigned long)tx.errors,
        (unsigned long)can2_tx_expired, (unsigned)upper_valid,
        (unsigned)upper.flags, (long)(upper.bullet_freq_hz * 1000.0f),
        (long)(upper.small_yaw_angle_rad * 1000.0f), (long)(upper.pitch_angle_rad * 1000.0f));
#else
    BoardRefereeState_t referee = {0};
    const bool referee_valid = BoardLinkGetRefereeState(&referee);
    LOGINFO("[board] peer=%u tx=%lu busy=%lu err=%lu exp=%lu referee=%u heat=%ld limit=%ld speed=%ld",
        (unsigned)BoardLinkPeerOnline(), (unsigned long)tx.accepted,
        (unsigned long)tx.busy, (unsigned long)tx.errors,
        (unsigned long)can2_tx_expired, (unsigned)referee_valid,
        (long)referee.shooter_heat, (long)referee.shooter_heat_limit,
        (long)(referee.bullet_speed_m_s * 1000.0f));
#endif
}

void board_communication_task(void const * pvParameters)
{
    (void)pvParameters;
#if ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL
    bool rc_send_initialized = false;
    uint32_t last_rc_send_ms = 0U;
    uint8_t rc_pending = 0U;
#endif
    vTaskDelay(BOARD_COMMUNICATION_TASK_INIT_TIME);
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        CAN1_ServiceTx();
        CAN2_ServiceTx();
#if ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS
        PublishLowerBoardSnapshots();
#else
        PublishUpperBoardSnapshots();
#endif
        /* 执行双 Yaw 板间协议分频错峰发送，返回本轮已占用的 CAN2 发送邮箱数 */
        const uint8_t tx_used = BoardLinkSendLoop();

#if ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL
        const uint32_t now = HAL_GetTick();
        if (!rc_send_initialized) {
            last_rc_send_ms = now - CHASSIS_BOARD_SEND_PERIOD_MS + DUAL_YAW_RC_PHASE_MS;
            rc_send_initialized = true;
        }
        /* 按剩余预算转发；失败帧下一拍重新读取最新遥控器数据后重试。 */
        if (rc_pending == 0U &&
            (uint32_t)(now - last_rc_send_ms) >= CHASSIS_BOARD_SEND_PERIOD_MS)
            rc_pending = 3U;
        uint8_t budget = DUAL_YAW_MAX_TX_PER_STEP - tx_used;
        for (uint8_t index = 0U; index < 2U && budget > 0U; ++index) {
            if (!(rc_pending & (1U << index))) continue;
            if (CanSendRcDataToBoard(CHASSIS_BOARD_CAN, CHASSIS_PEER_BOARD_ID, index) != HAL_OK)
                break;
            rc_pending &= (uint8_t)~(1U << index);
            budget--;
            if (rc_pending == 0U) last_rc_send_ms = now;
        }
#else
        (void)tx_used;
#endif
        LogBoardLink();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BOARD_COMMUNICATION_TASK_TIME_MS));
    }
}
