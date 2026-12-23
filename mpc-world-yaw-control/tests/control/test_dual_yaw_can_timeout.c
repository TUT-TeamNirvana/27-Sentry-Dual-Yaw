/* 独立单元测试：验证 dual_yaw_can 在高优先级任务抢占跨 ms 边界时（sample_ms == now + 1）
 * 不会因无符号减法下溢成 0xFFFFFFFF 而误判超时清零 0x551/状态快照，同时验证正常超时与回绕。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "hardware.h"
#include "../../application/robot_cmd/dual_yaw_can.c"

static uint32_t mock_tick = 1000U;
static CanCtrlData_s last_packets[4];
static unsigned last_packet_count = 0U;

CAN_HandleTypeDef hcan1, hcan2;
volatile uint32_t can1_tx_expired = 0U;
volatile uint32_t can2_tx_expired = 0U;

uint32_t HAL_GetTick(void) { return mock_tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }

HAL_StatusTypeDef CAN_SendTxMessage(CanCtrlData_s *can_ctrl_data)
{
    if (last_packet_count < 4U) {
        last_packets[last_packet_count++] = *can_ctrl_data;
    }
    return HAL_OK;
}

#if ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS
static bool FindSentByIndex(uint8_t type, uint8_t index, CanCtrlData_s *out)
{
    for (unsigned i = 0U; i < last_packet_count; ++i) {
        const uint16_t sid = (uint16_t)last_packets[i].tx_header.StdId;
        const uint8_t pkt_type = (uint8_t)((sid >> TYPE_ID_OFFSET) & 0x07U);
        const uint8_t pkt_idx = (uint8_t)(sid & 0x07U);
        if (pkt_type == type && pkt_idx == index) {
            *out = last_packets[i];
            return true;
        }
    }
    return false;
}

static void TestChassisSendPreemptionAndWrap(void)
{
    mock_tick = 1000U;
    BigYawFeedback_t fb = {
        .chassis_rate_rad_s = 3.25f,
        .relative_angle_rad = 0.0f,
        .platform_rate_rad_s = 3.25f,
        .flags = BIG_YAW_FEEDBACK_VALID | BIG_YAW_RATE_VALID | BIG_YAW_READY,
        .sample_ms = 1001U, /* 模拟更高优先级 gimbalTask 已抢先写入 now + 1 ms */
    };
    BoardLinkPublishBigYawFeedback(&fb);

    last_packet_count = 0U;
    assert(BoardLinkSendLoop() >= 1U);
    CanCtrlData_s pkt;
    assert(FindSentByIndex(DUAL_YAW_STATE_TYPE, DUAL_YAW_STATE_IDX_BIG_YAW_FDB, &pkt));
    BigYawFeedback_t unpacked = {0};
    assert(BoardLinkUnpackFeedback(pkt.tx_data, &unpacked));
    assert((unpacked.flags & BIG_YAW_FEEDBACK_VALID) != 0U);
    assert((unpacked.flags & BIG_YAW_RATE_VALID) != 0U);
    assert(fabsf(unpacked.chassis_rate_rad_s - 3.25f) < 0.002f);

    /* 249 ms 尚未超时：仍保留有效值 */
    mock_tick = 1001U + (DUAL_YAW_TIMEOUT_MS - 1U);
    last_packet_count = 0U;
    assert(BoardLinkSendLoop() >= 1U);
    assert(FindSentByIndex(DUAL_YAW_STATE_TYPE, DUAL_YAW_STATE_IDX_BIG_YAW_FDB, &pkt));
    assert(BoardLinkUnpackFeedback(pkt.tx_data, &unpacked));
    assert((unpacked.flags & BIG_YAW_FEEDBACK_VALID) != 0U);

    /* 250 ms 超时（再推进 2 ms 至 1252，触发 2 ms 周期发送）：应安全清零 flags 与角速度 */
    mock_tick = 1001U + DUAL_YAW_TIMEOUT_MS + 1U;
    last_packet_count = 0U;
    assert(BoardLinkSendLoop() >= 1U);
    assert(FindSentByIndex(DUAL_YAW_STATE_TYPE, DUAL_YAW_STATE_IDX_BIG_YAW_FDB, &pkt));
    assert(BoardLinkUnpackFeedback(pkt.tx_data, &unpacked));
    assert(unpacked.flags == 0U && fabsf(unpacked.chassis_rate_rad_s) < 1e-6f);

    /* uint32_t 32位溢出回绕边界：sample_ms = 0xFFFFFFF0U, now = 5U (差 21ms < 250ms) */
    mock_tick = 0xFFFFFFF0U;
    fb.sample_ms = 0xFFFFFFF0U;
    fb.chassis_rate_rad_s = -4.5f;
    BoardLinkPublishBigYawFeedback(&fb);
    last_packet_count = 0U;
    (void)BoardLinkSendLoop();

    mock_tick = 5U;
    last_packet_count = 0U;
    assert(BoardLinkSendLoop() >= 1U);
    assert(FindSentByIndex(DUAL_YAW_STATE_TYPE, DUAL_YAW_STATE_IDX_BIG_YAW_FDB, &pkt));
    assert(BoardLinkUnpackFeedback(pkt.tx_data, &unpacked));
    assert((unpacked.flags & BIG_YAW_FEEDBACK_VALID) != 0U);
    assert(fabsf(unpacked.chassis_rate_rad_s - (-4.5f)) < 0.002f);

    puts("PASS chassis dual_yaw_can timeout/preemption/wraparound");
}
#else
static void TestGimbalRxPreemptionAndTimeout(void)
{
    const uint16_t fb_id = CAN_STD_ID_PACK_BASE |
        ((uint16_t)DUAL_YAW_STATE_TYPE << TYPE_ID_OFFSET) |
        ((uint16_t)BOARD_SELF_ID << TARGET_ID_OFFSET) |
        DUAL_YAW_STATE_IDX_BIG_YAW_FDB;
    BigYawFeedback_t tx_fb = {
        .chassis_rate_rad_s = 5.10f,
        .relative_angle_rad = 0.0f,
        .platform_rate_rad_s = 5.10f,
        .flags = BIG_YAW_FEEDBACK_VALID | BIG_YAW_RATE_VALID | BIG_YAW_READY,
        .seq = 1U,
    };
    uint8_t data[8];
    assert(BoardLinkPackFeedback(&tx_fb, data));

    mock_tick = 2000U;
    assert(BoardLinkHandleRx(fb_id, data));

    /* 即使接收时间领先 HAL_GetTick() 1ms（模拟时钟同步/回拨边界），不误判超时 */
    mock_tick = 1999U;
    BigYawFeedback_t got = {0};
    assert(BoardLinkGetBigYawFeedback(&got));
    assert(fabsf(got.chassis_rate_rad_s - 5.10f) < 0.002f);

    /* 达到 250ms 超时应返回 false 且清零输出 */
    mock_tick = 2000U + DUAL_YAW_TIMEOUT_MS;
    assert(!BoardLinkGetBigYawFeedback(&got));
    assert(got.flags == 0U && fabsf(got.chassis_rate_rad_s) < 1e-6f);

    puts("PASS gimbal dual_yaw_can rx preemption/timeout");
}
#endif

int main(void)
{
#if ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS
    TestChassisSendPreemptionAndWrap();
#else
    TestGimbalRxPreemptionAndTimeout();
#endif
    return 0;
}
