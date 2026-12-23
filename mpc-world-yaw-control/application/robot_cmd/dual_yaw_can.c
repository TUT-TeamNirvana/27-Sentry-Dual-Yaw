#include "dual_yaw_can.h"

#include "bsp_can.h"
#include "can_typedef.h"
#include "robot_param.h"
#include <math.h>
#include <string.h>

/*-------------------- 下板 -> 上板 (type = 4) 静态快照 --------------------*/
static BoardLinkTxDiagnostics_t tx_diagnostics;
static BoardControlStatus_t published_status;
static BigYawFeedback_t published_feedback;
static BoardRefereeState_t published_referee;
static BoardChassisReadiness_t published_readiness;
static uint32_t status_ms;
static uint32_t referee_ms;
static uint32_t readiness_ms;
static bool status_seen;
static bool feedback_seen;
static bool referee_published;
static bool readiness_published;

static BoardControlStatus_t received_status;
static BigYawFeedback_t received_feedback;
static BoardRefereeState_t received_referee;
static BoardChassisReadiness_t received_readiness;
static bool received_status_seen;
static bool received_feedback_seen;
static bool received_referee_seen;
static bool received_readiness_seen;

/*-------------------- 上板 -> 下板 (type = 5) 静态快照 --------------------*/
static BoardNavigation_t published_navigation;
static BigYawCommand_t published_command;
static BoardUpperState_t published_upper_state;
static uint32_t navigation_ms;
static uint32_t command_ms;
static uint32_t upper_state_ms;
static bool navigation_published;
static bool command_published;
static bool upper_state_published;

static BoardNavigation_t received_navigation;
static BigYawCommand_t received_command;
static BoardUpperState_t received_upper_state;
static bool navigation_seen;
static bool command_seen;
static bool upper_state_seen;

/* Preserve the caller's interrupt state while copying task/ISR shared data. */
static void CopySnapshot(void *out, const void *source, size_t size)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    memcpy(out, source, size);
    __set_PRIMASK(mask);
}

static bool SnapshotTimedOut(uint32_t now, uint32_t sample_ms)
{
    /* 若高优先级任务在调用方取 now 后更新了快照，sample_ms 可能领先 now 1~2 ms，
     * 用有符号差值避免 uint32_t 下溢成 0xFFFFFFFF 误判超时。 */
    return (int32_t)(now - sample_ms) >= (int32_t)DUAL_YAW_TIMEOUT_MS;
}

static bool PutScaled(uint8_t *data, float value, float scale)
{
    float scaled = value * scale;
    if (!isfinite(scaled)) return false;

    float rounded = roundf(scaled);
    if (rounded < -32768.0f || rounded > 32767.0f) return false;
    int16_t encoded = (int16_t)rounded;
    data[0] = (uint8_t)(uint16_t)encoded;
    data[1] = (uint8_t)((uint16_t)encoded >> 8);
    return true;
}

static float GetScaled(const uint8_t *data, float scale)
{
    uint16_t bits = (uint16_t)data[0] | (uint16_t)((uint16_t)data[1] << 8);
    int32_t signed_value = bits >= 32768U ? (int32_t)bits - 65536 : bits;
    return (float)signed_value / scale;
}

static bool AngleValid(float value)
{
    /* pi is quantized as 3.1416; allow half of one quantization step. */
    return isfinite(value) && fabsf(value) <= 3.14165f;
}

static bool ReservedZero(const uint8_t data[8])
{
    return data[2] == 0U && data[3] == 0U && data[4] == 0U && data[5] == 0U;
}

/*=============================================================================
 * 1. Pack / Unpack: 8 字节单帧自完备 + PutScaled 定点压缩 + Byte7 = seq
 *============================================================================*/

bool BoardLinkPackStatus(const BoardControlStatus_t *value, uint8_t data[8])
{
    if (value == NULL || data == NULL || value->pitch_channel < -660 ||
        value->pitch_channel > 660 || (value->flags & ~31U) ||
        value->mode > BOARD_MODE_SPIN) return false;

    memset(data, 0, 8);
    (void)PutScaled(data, value->pitch_channel, 1.0f);
    data[6] = value->flags | (uint8_t)(value->mode << 5);
    data[7] = value->seq;
    return true;
}

bool BoardLinkUnpackStatus(const uint8_t data[8], BoardControlStatus_t *value)
{
    if (data == NULL || value == NULL || !ReservedZero(data) || (data[6] & 0x80U)) return false;

    BoardControlStatus_t next = {
        .pitch_channel = (int16_t)GetScaled(data, 1.0f),
        .flags = data[6] & 31U,
        .mode = (data[6] >> 5) & 3U,
        .seq = data[7]
    };
    if (next.mode > BOARD_MODE_SPIN || next.pitch_channel < -660 || next.pitch_channel > 660) return false;
    *value = next;
    return true;
}

bool BoardLinkPackFeedback(const BigYawFeedback_t *value, uint8_t data[8])
{
    if (value == NULL || data == NULL || (value->flags & ~63U) ||
        !isfinite(value->chassis_rate_rad_s) ||
        !AngleValid(value->relative_angle_rad)) return false;

    memset(data, 0, 8);
    if (!PutScaled(data, value->chassis_rate_rad_s, DUAL_YAW_RATE_SCALE) ||
        !PutScaled(data + 2, value->relative_angle_rad, DUAL_YAW_ANGLE_SCALE) ||
        !PutScaled(data + 4, value->platform_rate_rad_s, DUAL_YAW_RATE_SCALE)) return false;
    data[6] = value->flags | DUAL_YAW_WIRE_V2;
    data[7] = value->seq;
    return true;
}

bool BoardLinkUnpackFeedback(const uint8_t data[8], BigYawFeedback_t *value)
{
    if (data == NULL || value == NULL || !(data[6] & DUAL_YAW_WIRE_V2) ||
        (data[6] & ~0xBFU)) return false;

    BigYawFeedback_t next = {
        .chassis_rate_rad_s = GetScaled(data, DUAL_YAW_RATE_SCALE),
        .relative_angle_rad = GetScaled(data + 2, DUAL_YAW_ANGLE_SCALE),
        .platform_rate_rad_s = GetScaled(data + 4, DUAL_YAW_RATE_SCALE),
        .flags = data[6] & 63U,
        .seq = data[7]
    };
    if (!isfinite(next.chassis_rate_rad_s) || !AngleValid(next.relative_angle_rad)) return false;
    *value = next;
    return true;
}

bool BoardLinkPackRefereeState(const BoardRefereeState_t *value, uint8_t data[8])
{
    if (value == NULL || data == NULL || value->team_color > 2U ||
        value->shooter_heat < 0.0f || value->shooter_heat_limit < 0.0f ||
        value->bullet_speed_m_s < 0.0f) return false;

    memset(data, 0, 8);
    if (!PutScaled(data, value->shooter_heat, DUAL_YAW_HEAT_SCALE) ||
        !PutScaled(data + 2, value->shooter_heat_limit, DUAL_YAW_HEAT_SCALE) ||
        !PutScaled(data + 4, value->bullet_speed_m_s, DUAL_YAW_BULLET_SPEED_SCALE)) return false;
    data[6] = DUAL_YAW_WIRE_V2 | (value->valid ? 1U : 0U) |
              (uint8_t)((value->team_color & 3U) << 1);
    data[7] = value->seq;
    return true;
}

bool BoardLinkPackChassisReadiness(const BoardChassisReadiness_t *value, uint8_t data[8])
{
    if (value == NULL || data == NULL || (value->flags & ~7U)) return false;

    memset(data, 0, 8);
    data[6] = DUAL_YAW_WIRE_V2 | value->flags;
    data[7] = value->seq;
    return true;
}

bool BoardLinkUnpackChassisReadiness(const uint8_t data[8], BoardChassisReadiness_t *value)
{
    if (data == NULL || value == NULL || !(data[6] & DUAL_YAW_WIRE_V2) ||
        (data[6] & ~(DUAL_YAW_WIRE_V2 | 7U))) return false;

    BoardChassisReadiness_t next = {
        .flags = data[6] & 7U,
        .seq = data[7]
    };
    *value = next;
    return true;
}

bool BoardLinkUnpackRefereeState(const uint8_t data[8], BoardRefereeState_t *value)
{
    if (data == NULL || value == NULL || !(data[6] & DUAL_YAW_WIRE_V2) ||
        (data[6] & ~0x87U)) return false;

    BoardRefereeState_t next = {
        .shooter_heat = GetScaled(data, DUAL_YAW_HEAT_SCALE),
        .shooter_heat_limit = GetScaled(data + 2, DUAL_YAW_HEAT_SCALE),
        .bullet_speed_m_s = GetScaled(data + 4, DUAL_YAW_BULLET_SPEED_SCALE),
        .valid = (data[6] & 1U) != 0U,
        .team_color = (data[6] >> 1) & 3U,
        .seq = data[7]
    };
    if (next.team_color > 2U || next.shooter_heat < 0.0f ||
        next.shooter_heat_limit < 0.0f || next.bullet_speed_m_s < 0.0f) return false;
    *value = next;
    return true;
}

bool BoardLinkPackNavigation(const BoardNavigation_t *value, uint8_t data[8])
{
    if (value == NULL || data == NULL || value->mode > BOARD_MODE_SPIN) return false;

    memset(data, 0, 8);
    if (!PutScaled(data, value->vx_m_s, DUAL_YAW_SPEED_SCALE) ||
        !PutScaled(data + 2, value->vy_m_s, DUAL_YAW_SPEED_SCALE) ||
        !PutScaled(data + 4, value->wz_rad_s, DUAL_YAW_RATE_SCALE)) return false;
    data[6] = (value->valid ? 1U : 0U) | (uint8_t)(value->mode << 1);
    data[7] = value->seq;
    return true;
}

bool BoardLinkUnpackNavigation(const uint8_t data[8], BoardNavigation_t *value)
{
    if (data == NULL || value == NULL || (data[6] & ~7U)) return false;

    *value = (BoardNavigation_t){
        .vx_m_s = GetScaled(data, DUAL_YAW_SPEED_SCALE),
        .vy_m_s = GetScaled(data + 2, DUAL_YAW_SPEED_SCALE),
        .wz_rad_s = GetScaled(data + 4, DUAL_YAW_RATE_SCALE),
        .mode = (data[6] >> 1) & 3U,
        .valid = (data[6] & 1U) != 0U,
        .seq = data[7]
    };
    return true;
}

bool BoardLinkPackYawCommand(const BigYawCommand_t *value, uint8_t data[8])
{
    if (value == NULL || data == NULL || value->request > BIG_YAW_REQUEST_SCAN ||
        !AngleValid(value->relative_target_rad) || !isfinite(value->rate_ff_rad_s))
        return false;

    memset(data, 0, 8);
    if (!PutScaled(data, value->relative_target_rad, DUAL_YAW_ANGLE_SCALE) ||
        !PutScaled(data + 2, value->rate_ff_rad_s, DUAL_YAW_RATE_SCALE)) return false;
    data[6] = DUAL_YAW_WIRE_V2 | (value->valid ? 1U : 0U) |
              (uint8_t)(value->request << 1);
    data[7] = value->seq;
    return true;
}

bool BoardLinkUnpackYawCommand(const uint8_t data[8], BigYawCommand_t *value)
{
    if (data == NULL || value == NULL || data[4] != 0U || data[5] != 0U ||
        !(data[6] & DUAL_YAW_WIRE_V2) || (data[6] & ~0x87U)) return false;

    BigYawCommand_t next = {
        .relative_target_rad = GetScaled(data, DUAL_YAW_ANGLE_SCALE),
        .rate_ff_rad_s = GetScaled(data + 2, DUAL_YAW_RATE_SCALE),
        .request = (data[6] >> 1) & 3U,
        .valid = (data[6] & 1U) != 0U,
        .seq = data[7]
    };
    if (!AngleValid(next.relative_target_rad) || next.request > BIG_YAW_REQUEST_SCAN) return false;
    *value = next;
    return true;
}

bool BoardLinkPackUpperState(const BoardUpperState_t *value, uint8_t data[8])
{
    if (value == NULL || data == NULL || (value->flags & ~31U) ||
        !AngleValid(value->small_yaw_angle_rad) ||
        !AngleValid(value->pitch_angle_rad)) return false;

    memset(data, 0, 8);
    if (!PutScaled(data, value->small_yaw_angle_rad, DUAL_YAW_ANGLE_SCALE) ||
        !PutScaled(data + 2, value->pitch_angle_rad, DUAL_YAW_ANGLE_SCALE) ||
        !PutScaled(data + 4, value->bullet_freq_hz, DUAL_YAW_BULLET_SPEED_SCALE)) return false;
    uint8_t flags = value->flags;
    if (value->valid) flags |= UPPER_STATE_VALID;
    else flags &= (uint8_t)~UPPER_STATE_VALID;
    data[6] = DUAL_YAW_WIRE_V2 | (flags & 31U);
    data[7] = value->seq;
    return true;
}

bool BoardLinkUnpackUpperState(const uint8_t data[8], BoardUpperState_t *value)
{
    if (data == NULL || value == NULL || !(data[6] & DUAL_YAW_WIRE_V2) ||
        (data[6] & ~0x9FU)) return false;

    BoardUpperState_t next = {
        .small_yaw_angle_rad = GetScaled(data, DUAL_YAW_ANGLE_SCALE),
        .pitch_angle_rad = GetScaled(data + 2, DUAL_YAW_ANGLE_SCALE),
        .bullet_freq_hz = GetScaled(data + 4, DUAL_YAW_BULLET_SPEED_SCALE),
        .flags = data[6] & 31U,
        .valid = (data[6] & UPPER_STATE_VALID) != 0U,
        .seq = data[7]
    };
    if (!AngleValid(next.small_yaw_angle_rad) || !AngleValid(next.pitch_angle_rad)) return false;
    *value = next;
    return true;
}

/*=============================================================================
 * 2. Publish: 控制/状态任务只写本地快照，绝不直接调用 CAN_SendTxMessage
 *============================================================================*/

void BoardLinkPublishStatus(const BoardControlStatus_t *value)
{
    if (value == NULL || ROBOT_BOARD_ROLE != BOARD_ROLE_CHASSIS) return;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    published_status = *value;
    status_ms = HAL_GetTick();
    status_seen = true;
    __set_PRIMASK(mask);
}

void BoardLinkPublishBigYawFeedback(const BigYawFeedback_t *value)
{
    if (value == NULL || ROBOT_BOARD_ROLE != BOARD_ROLE_CHASSIS) return;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    published_feedback = *value;
    feedback_seen = true;
    __set_PRIMASK(mask);
}

void BoardLinkPublishRefereeState(const BoardRefereeState_t *value)
{
    if (value == NULL || ROBOT_BOARD_ROLE != BOARD_ROLE_CHASSIS) return;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    published_referee = *value;
    referee_ms = HAL_GetTick();
    referee_published = true;
    __set_PRIMASK(mask);
}

void BoardLinkPublishChassisReadiness(const BoardChassisReadiness_t *value)
{
    if (value == NULL || ROBOT_BOARD_ROLE != BOARD_ROLE_CHASSIS) return;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    published_readiness = *value;
    readiness_ms = HAL_GetTick();
    readiness_published = true;
    __set_PRIMASK(mask);
}

void BoardLinkPublishNavigation(const BoardNavigation_t *value)
{
    if (value == NULL || ROBOT_BOARD_ROLE != BOARD_ROLE_GIMBAL) return;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    published_navigation = *value;
    navigation_ms = HAL_GetTick();
    navigation_published = true;
    __set_PRIMASK(mask);
}

void BoardLinkPublishBigYawCommand(const BigYawCommand_t *value)
{
    if (value == NULL || ROBOT_BOARD_ROLE != BOARD_ROLE_GIMBAL) return;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    published_command = *value;
    command_ms = HAL_GetTick();
    command_published = true;
    __set_PRIMASK(mask);
}

void BoardLinkPublishUpperState(const BoardUpperState_t *value)
{
    if (value == NULL || ROBOT_BOARD_ROLE != BOARD_ROLE_GIMBAL) return;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    published_upper_state = *value;
    upper_state_ms = HAL_GetTick();
    upper_state_published = true;
    __set_PRIMASK(mask);
}

/*=============================================================================
 * 3. SendLoop: 借鉴 UART2 Uart2CheckDurationAndSend 分频错峰调度
 *    每个发送槽位维护各自的 LastSendTime、Period、PhaseOffset，
 *    且单次调用最多写入 DUAL_YAW_MAX_TX_PER_STEP (2) 帧，保护 CAN2 3 个硬件邮箱。
 *============================================================================*/

typedef bool (*BoardFrameSender_f)(uint32_t now);

typedef struct {
    uint32_t period_ms;
    uint32_t phase_offset_ms;
    uint32_t last_send_ms;
    bool initialized;
    BoardFrameSender_f send;
} BoardTxScheduleSlot_t;

static bool SendPacket(uint8_t type, uint8_t index, const uint8_t data[8])
{
    CanCtrlData_s packet = {
        .hcan = &hcan2,
        .tx_header = {
            .IDE = CAN_ID_STD,
            .RTR = CAN_RTR_DATA,
            .DLC = 8,
            .StdId = CAN_STD_ID_PACK_BASE | ((uint16_t)type << TYPE_ID_OFFSET) |
                     ((uint16_t)BOARD_PEER_ID << TARGET_ID_OFFSET) | (index & 0x07U)
        }
    };
    memcpy(packet.tx_data, data, 8);
    HAL_StatusTypeDef result = CAN_SendTxMessage(&packet);
    if (result == HAL_OK) tx_diagnostics.accepted++;
    else if (result == HAL_BUSY) tx_diagnostics.busy++;
    else tx_diagnostics.errors++;
    return result == HAL_OK;
}

/*--- 上板 -> 下板 (type = 5) 各帧独立发送器 ---*/

static bool SendUpperNavigationFrame(uint32_t now)
{
    static uint8_t navigation_seq;
    BoardNavigation_t navigation;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    navigation = published_navigation;
    if (!navigation_published || SnapshotTimedOut(now, navigation_ms))
        memset(&navigation, 0, sizeof(navigation));
    __set_PRIMASK(mask);

    uint8_t data[8];
    navigation.seq = navigation_seq;
    if (!BoardLinkPackNavigation(&navigation, data)) {
        memset(data, 0, 8);
        data[7] = navigation.seq;
    }
    if (!SendPacket(DUAL_YAW_COMMAND_TYPE, DUAL_YAW_CMD_IDX_NAVIGATION, data)) return false;
    navigation_seq++;
    return true;
}

static bool SendUpperStateFrame(uint32_t now)
{
    static uint8_t upper_state_seq;
    BoardUpperState_t state;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    state = published_upper_state;
    if (!upper_state_published || SnapshotTimedOut(now, upper_state_ms))
        memset(&state, 0, sizeof(state));
    __set_PRIMASK(mask);

    uint8_t data[8];
    state.seq = upper_state_seq;
    if (!BoardLinkPackUpperState(&state, data)) {
        memset(data, 0, 8);
        data[6] = DUAL_YAW_WIRE_V2;
        data[7] = state.seq;
    }
    if (!SendPacket(DUAL_YAW_COMMAND_TYPE, DUAL_YAW_CMD_IDX_UPPER_STATE, data)) return false;
    upper_state_seq++;
    return true;
}

/*--- 下板 -> 上板 (type = 4) 各帧独立发送器 ---*/

static bool SendLowerStatusFrame(uint32_t now)
{
    static uint8_t status_seq;
    BoardControlStatus_t status;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    status = published_status;
    if (!status_seen || SnapshotTimedOut(now, status_ms))
        memset(&status, 0, sizeof(status));
    __set_PRIMASK(mask);

    uint8_t data[8];
    status.seq = status_seq;
    if (!BoardLinkPackStatus(&status, data)) {
        memset(data, 0, 8);
        data[7] = status.seq;
    }
    if (!SendPacket(DUAL_YAW_STATE_TYPE, DUAL_YAW_STATE_IDX_STATUS, data)) return false;
    status_seq++;
    return true;
}

static bool SendLowerFeedbackFrame(uint32_t now)
{
    static uint8_t feedback_seq;
    BigYawFeedback_t feedback;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    feedback = published_feedback;
    if (!feedback_seen || SnapshotTimedOut(now, feedback.sample_ms))
        memset(&feedback, 0, sizeof(feedback));
    __set_PRIMASK(mask);

    uint8_t data[8];
    feedback.seq = feedback_seq;
    if (!BoardLinkPackFeedback(&feedback, data)) {
        memset(data, 0, 8);
        data[6] = DUAL_YAW_WIRE_V2;
        data[7] = feedback.seq;
    }
    if (!SendPacket(DUAL_YAW_STATE_TYPE, DUAL_YAW_STATE_IDX_BIG_YAW_FDB, data)) return false;
    feedback_seq++;
    return true;
}

static bool SendLowerRefereeFrame(uint32_t now)
{
    static uint8_t referee_seq;
    BoardRefereeState_t referee;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    referee = published_referee;
    if (!referee_published || SnapshotTimedOut(now, referee_ms))
        memset(&referee, 0, sizeof(referee));
    __set_PRIMASK(mask);

    uint8_t data[8];
    referee.seq = referee_seq;
    if (!BoardLinkPackRefereeState(&referee, data)) {
        memset(data, 0, 8);
        data[6] = DUAL_YAW_WIRE_V2;
        data[7] = referee.seq;
    }
    if (!SendPacket(DUAL_YAW_STATE_TYPE, DUAL_YAW_STATE_IDX_REFEREE, data)) return false;
    referee_seq++;
    return true;
}

static bool SendLowerReadinessFrame(uint32_t now)
{
    static uint8_t readiness_seq;
    BoardChassisReadiness_t readiness;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    readiness = published_readiness;
    if (!readiness_published || SnapshotTimedOut(now, readiness_ms))
        memset(&readiness, 0, sizeof(readiness));
    __set_PRIMASK(mask);

    uint8_t data[8];
    readiness.seq = readiness_seq;
    if (!BoardLinkPackChassisReadiness(&readiness, data)) {
        memset(data, 0, 8);
        data[6] = DUAL_YAW_WIRE_V2;
        data[7] = readiness.seq;
    }
    if (!SendPacket(DUAL_YAW_STATE_TYPE, DUAL_YAW_STATE_IDX_READINESS, data)) return false;
    readiness_seq++;
    return true;
}

/* 借鉴 Uart2CheckDurationAndSend 的分频错峰调度器 */
static uint8_t RunStaggeredSchedule(
    BoardTxScheduleSlot_t *slots, size_t slot_count, uint32_t now)
{
    for (size_t i = 0U; i < slot_count; ++i) {
        BoardTxScheduleSlot_t *slot = &slots[i];
        if (!slot->initialized) {
            /* 按相位偏移初始化基准时刻，使高频帧(phase=0)与低频帧(phase=4)天然错开 */
            slot->last_send_ms = now - slot->period_ms + slot->phase_offset_ms;
            slot->initialized = true;
        }
    }
    uint8_t sent_this_step = 0U;
    for (size_t i = 0U; i < slot_count; ++i) {
        if (sent_this_step >= DUAL_YAW_MAX_TX_PER_STEP) {
            /* 本轮 2ms tick 已达单轮邮箱发送上限，剩余到期帧顺延至下一 2ms tick */
            break;
        }
        BoardTxScheduleSlot_t *slot = &slots[i];
        if ((uint32_t)(now - slot->last_send_ms) >= slot->period_ms) {
            /* Retry with the latest snapshot next tick; never queue stale commands. */
            if (!slot->send(now)) break;
            slot->last_send_ms = now;
            sent_this_step++;
        }
    }
    return sent_this_step;
}

uint8_t BoardLinkSendLoop(void)
{
    static BoardTxScheduleSlot_t upper_slots[] = {
        /* 高频运动控制帧：10 ms 周期，相位 0 ms（大 Yaw 已由上板 CAN2 直控，不再发 0x551） */
        { DUAL_YAW_FAST_PERIOD_MS, DUAL_YAW_FAST_PHASE_MS, 0U, false, SendUpperNavigationFrame },
        /* 低频扩展状态帧 (index = 2)：20 ms 周期，相位 4 ms（与 index 0 错峰） */
        { DUAL_YAW_SLOW_PERIOD_MS, DUAL_YAW_SLOW_PHASE_MS, 0U, false, SendUpperStateFrame },
    };

    static BoardTxScheduleSlot_t lower_slots[] = {
        /* 最高频底盘角速度反馈帧 (index = 1)：2 ms 周期（500Hz），供上板大 Yaw 反向前馈 */
        { DUAL_YAW_RATE_PERIOD_MS, DUAL_YAW_FAST_PHASE_MS, 0U, false, SendLowerFeedbackFrame },
        /* 高频状态帧 (index = 0)：10 ms 周期，相位 0 ms */
        { DUAL_YAW_FAST_PERIOD_MS, DUAL_YAW_FAST_PHASE_MS, 0U, false, SendLowerStatusFrame },
        /* 低频裁判系统热量与弹速帧 (index = 2)：20 ms 周期，相位 4 ms（与 index 0/1 错峰） */
        { DUAL_YAW_SLOW_PERIOD_MS, DUAL_YAW_SLOW_PHASE_MS, 0U, false, SendLowerRefereeFrame },
        /* 底盘就绪帧 (index = 3)：20 ms 周期，相位 6 ms，与 index 0/1/2 错峰 */
        { DUAL_YAW_SLOW_PERIOD_MS, DUAL_YAW_READINESS_PHASE_MS, 0U, false, SendLowerReadinessFrame },
    };

    const uint32_t now = HAL_GetTick();
    if (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL) {
        return RunStaggeredSchedule(
            upper_slots, sizeof(upper_slots) / sizeof(upper_slots[0]), now);
    }
    return RunStaggeredSchedule(
        lower_slots, sizeof(lower_slots) / sizeof(lower_slots[0]), now);
}

/*=============================================================================
 * 4. HandleRx & Get: 中断解包与带 SequenceFresh + Timeout 校验的消费者读取
 *============================================================================*/

static bool SequenceFresh(uint8_t next, uint8_t previous, uint32_t previous_ms,
                          bool seen, uint32_t now)
{
    uint8_t delta = (uint8_t)(next - previous);
    return !seen || SnapshotTimedOut(now, previous_ms) ||
           (delta != 0U && delta < 128U);
}

static bool ReceiveLowerState(uint16_t std_id, const uint8_t data[8], uint32_t now)
{
    const uint16_t base = CAN_STD_ID_PACK_BASE |
                          ((uint16_t)DUAL_YAW_STATE_TYPE << TYPE_ID_OFFSET) |
                          ((uint16_t)BOARD_SELF_ID << TARGET_ID_OFFSET);
    if ((std_id & ~0x07U) != base) return false;

    const uint8_t index = (uint8_t)(std_id & 0x07U);
    switch (index) {
        case DUAL_YAW_STATE_IDX_STATUS: {
            BoardControlStatus_t next;
            if (!BoardLinkUnpackStatus(data, &next) ||
                !SequenceFresh(next.seq, received_status.seq, received_status.received_ms,
                               received_status_seen, now)) return true;
            next.received_ms = now;
            received_status = next;
            received_status_seen = true;
            return true;
        }
        case DUAL_YAW_STATE_IDX_BIG_YAW_FDB: {
            BigYawFeedback_t next;
            if (!BoardLinkUnpackFeedback(data, &next) ||
                !SequenceFresh(next.seq, received_feedback.seq, received_feedback.sample_ms,
                               received_feedback_seen, now)) return true;
            next.sample_ms = now;
            received_feedback = next;
            received_feedback_seen = true;
            return true;
        }
        case DUAL_YAW_STATE_IDX_READINESS: {
            BoardChassisReadiness_t next;
            if (!BoardLinkUnpackChassisReadiness(data, &next) ||
                !SequenceFresh(next.seq, received_readiness.seq, received_readiness.received_ms,
                               received_readiness_seen, now)) return true;
            next.received_ms = now;
            received_readiness = next;
            received_readiness_seen = true;
            return true;
        }
        case DUAL_YAW_STATE_IDX_REFEREE: {
            BoardRefereeState_t next;
            if (!BoardLinkUnpackRefereeState(data, &next) ||
                !SequenceFresh(next.seq, received_referee.seq, received_referee.received_ms,
                               received_referee_seen, now)) return true;
            next.received_ms = now;
            received_referee = next;
            received_referee_seen = true;
            return true;
        }
        default:
            return false;
    }
}

static bool ReceiveUpperCommand(uint16_t std_id, const uint8_t data[8], uint32_t now)
{
    const uint16_t base = CAN_STD_ID_PACK_BASE |
                          ((uint16_t)DUAL_YAW_COMMAND_TYPE << TYPE_ID_OFFSET) |
                          ((uint16_t)BOARD_SELF_ID << TARGET_ID_OFFSET);
    if ((std_id & ~0x07U) != base) return false;

    const uint8_t index = (uint8_t)(std_id & 0x07U);
    switch (index) {
        case DUAL_YAW_CMD_IDX_NAVIGATION: {
            BoardNavigation_t next;
            if (!BoardLinkUnpackNavigation(data, &next) ||
                !SequenceFresh(next.seq, received_navigation.seq, received_navigation.received_ms,
                               navigation_seen, now)) return true;
            next.received_ms = now;
            received_navigation = next;
            navigation_seen = true;
            return true;
        }
        case DUAL_YAW_CMD_IDX_BIG_YAW: {
            BigYawCommand_t next;
            if (!BoardLinkUnpackYawCommand(data, &next) ||
                !SequenceFresh(next.seq, received_command.seq, received_command.received_ms,
                               command_seen, now)) return true;
            next.received_ms = now;
            received_command = next;
            command_seen = true;
            return true;
        }
        case DUAL_YAW_CMD_IDX_UPPER_STATE: {
            BoardUpperState_t next;
            if (!BoardLinkUnpackUpperState(data, &next) ||
                !SequenceFresh(next.seq, received_upper_state.seq, received_upper_state.received_ms,
                               upper_state_seen, now)) return true;
            next.received_ms = now;
            received_upper_state = next;
            upper_state_seen = true;
            return true;
        }
        default:
            return false;
    }
}

bool BoardLinkHandleRx(uint16_t std_id, const uint8_t data[8])
{
    uint32_t now = HAL_GetTick();
    if (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL) {
        return ReceiveLowerState(std_id, data, now);
    }
    return ReceiveUpperCommand(std_id, data, now);
}

bool BoardLinkGetNavigation(BoardNavigation_t *out)
{
    if (out == NULL) return false;
    CopySnapshot(out, &received_navigation, sizeof(*out));
    if (ROBOT_BOARD_ROLE != BOARD_ROLE_CHASSIS || !out->valid ||
        SnapshotTimedOut(HAL_GetTick(), out->received_ms)) {
        memset(out, 0, sizeof(*out));
        return false;
    }
    return true;
}

bool BoardLinkGetBigYawCommand(BigYawCommand_t *out)
{
    if (out == NULL) return false;
    CopySnapshot(out, &received_command, sizeof(*out));
    if (ROBOT_BOARD_ROLE != BOARD_ROLE_CHASSIS || !out->valid ||
        SnapshotTimedOut(HAL_GetTick(), out->received_ms)) {
        memset(out, 0, sizeof(*out));
        return false;
    }
    return true;
}

bool BoardLinkGetUpperState(BoardUpperState_t *out)
{
    if (out == NULL) return false;
    CopySnapshot(out, &received_upper_state, sizeof(*out));
    if (ROBOT_BOARD_ROLE != BOARD_ROLE_CHASSIS || !upper_state_seen || !out->valid ||
        SnapshotTimedOut(HAL_GetTick(), out->received_ms)) {
        memset(out, 0, sizeof(*out));
        return false;
    }
    return true;
}

bool BoardLinkGetStatus(BoardControlStatus_t *out)
{
    if (out == NULL) return false;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = received_status;
    bool seen = received_status_seen;
    __set_PRIMASK(mask);
    if (ROBOT_BOARD_ROLE != BOARD_ROLE_GIMBAL || !seen ||
        SnapshotTimedOut(HAL_GetTick(), out->received_ms)) {
        memset(out, 0, sizeof(*out));
        return false;
    }
    return true;
}

bool BoardLinkGetBigYawFeedback(BigYawFeedback_t *out)
{
    if (out == NULL) return false;
    CopySnapshot(out, &received_feedback, sizeof(*out));
    /* 大 Yaw 电机已迁上板 CAN2：本帧是下板底盘角速度遥测，不再要求 MOTOR_ONLINE。 */
    if (ROBOT_BOARD_ROLE != BOARD_ROLE_GIMBAL ||
        !(out->flags & BIG_YAW_FEEDBACK_VALID) ||
        SnapshotTimedOut(HAL_GetTick(), out->sample_ms)) {
        memset(out, 0, sizeof(*out));
        return false;
    }
    return true;
}

bool BoardLinkGetChassisReadiness(BoardChassisReadiness_t *out)
{
    if (out == NULL) return false;
    CopySnapshot(out, &received_readiness, sizeof(*out));
    if (ROBOT_BOARD_ROLE != BOARD_ROLE_GIMBAL || !received_readiness_seen ||
        SnapshotTimedOut(HAL_GetTick(), out->received_ms)) {
        memset(out, 0, sizeof(*out));
        return false;
    }
    return true;
}

bool BoardLinkGetRefereeState(BoardRefereeState_t *out)
{
    if (out == NULL) return false;
    CopySnapshot(out, &received_referee, sizeof(*out));
    if (ROBOT_BOARD_ROLE != BOARD_ROLE_GIMBAL || !received_referee_seen || !out->valid ||
        SnapshotTimedOut(HAL_GetTick(), out->received_ms)) {
        memset(out, 0, sizeof(*out));
        return false;
    }
    return true;
}

bool BoardLinkPeerOnline(void)
{
    uint32_t last;
    bool seen;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL) {
        seen = received_status_seen;
        last = received_status.received_ms;
    } else {
        seen = command_seen || navigation_seen;
        last = command_seen ? received_command.received_ms : received_navigation.received_ms;
        if (command_seen && navigation_seen &&
            (uint32_t)(received_navigation.received_ms - received_command.received_ms) < 0x80000000U)
            last = received_navigation.received_ms;
    }
    __set_PRIMASK(mask);
    return seen && !SnapshotTimedOut(HAL_GetTick(), last);
}

void BoardLinkReadTxDiagnostics(BoardLinkTxDiagnostics_t *out)
{
    if (out != NULL) CopySnapshot(out, &tx_diagnostics, sizeof(*out));
}
