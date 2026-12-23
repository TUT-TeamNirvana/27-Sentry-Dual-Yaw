#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "bsp_can.h"
#include "../../application/robot_cmd/dual_yaw_can.c"

CAN_HandleTypeDef hcan2;
static uint32_t now_ms;
static HAL_StatusTypeDef tx_result = HAL_OK;
static CanCtrlData_s sent[1024];
static unsigned sent_count;
uint32_t HAL_GetTick(void) { return now_ms; }
HAL_StatusTypeDef CAN_SendTxMessage(CanCtrlData_s *packet)
{
    if (tx_result == HAL_OK) {
        assert(sent_count < sizeof(sent) / sizeof(sent[0]));
        sent[sent_count++] = *packet;
    }
    return tx_result;
}

static void CheckReconnect(void)
{
    uint8_t data[8];
    const uint16_t id = 0x400U | (BOARD_SELF_ID << 3) |
        ((ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS ? 5U : 4U) << 6);
    BoardNavigation_t nav = {.vx_m_s = 1.25f, .valid = true, .seq = 7U};
    BoardControlStatus_t status = {.flags = BOARD_RC_ONLINE, .seq = 7U};
    if (ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS)
        assert(BoardLinkPackNavigation(&nav, data));
    else assert(BoardLinkPackStatus(&status, data));
    now_ms = 100U;
    assert(BoardLinkHandleRx(id, data));
    assert(BoardLinkPeerOnline());
    now_ms = 200U;
    assert(BoardLinkHandleRx(id, data)); /* A duplicate must not refresh age. */
    now_ms = 350U;
    assert(!BoardLinkPeerOnline());
    now_ms = 400U;
    assert(BoardLinkHandleRx(id, data)); /* Peer reboot may reuse its last seq. */
    assert(BoardLinkPeerOnline());
    assert(!BoardLinkHandleRx(id ^ 8U, data));
}

static void CheckSendRetry(void)
{
    now_ms = 500U;
    tx_result = HAL_BUSY;
    assert(BoardLinkSendLoop() == 0U);
    assert(sent_count == 0U);
    now_ms = 502U;
    tx_result = HAL_OK;
    assert(BoardLinkSendLoop() == 2U);
    assert(sent_count == 2U);
    assert(sent[0].tx_data[7] == 0U && sent[1].tx_data[7] == 0U);
    now_ms = 504U;
    assert(BoardLinkSendLoop() == 1U); /* Slow slot keeps its original phase. */
    assert((sent[2].tx_header.StdId & 7U) == 2U);
    now_ms = 512U;
    tx_result = HAL_ERROR;
    assert(BoardLinkSendLoop() == 0U);
    now_ms = 514U;
    tx_result = HAL_OK;
    assert(BoardLinkSendLoop() == 2U);
    assert(sent[3].tx_data[7] == 1U && sent[4].tx_data[7] == 1U);
    BoardLinkTxDiagnostics_t diagnostics;
    BoardLinkReadTxDiagnostics(&diagnostics);
    assert(diagnostics.accepted == 5U && diagnostics.busy == 1U && diagnostics.errors == 1U);
}

static void CheckCodec(void)
{
    uint8_t bytes[8];
    BoardNavigation_t navigation = {.wz_rad_s = 1.5f, .mode = BOARD_MODE_SPIN, .valid = true};
    BoardNavigation_t navigation_decoded;
    assert(BoardLinkPackNavigation(&navigation, bytes));
    assert(BoardLinkUnpackNavigation(bytes, &navigation_decoded));
    assert(navigation_decoded.valid && navigation_decoded.mode == BOARD_MODE_SPIN &&
           navigation_decoded.wz_rad_s == 1.5f);
    bytes[6] |= 0x08U;
    assert(!BoardLinkUnpackNavigation(bytes, &navigation_decoded));
    BigYawFeedback_t feedback = {.chassis_rate_rad_s = 1.75f, .relative_angle_rad = -0.25f,
        .platform_rate_rad_s = 1.23f,
        .flags = BIG_YAW_FEEDBACK_VALID | BIG_YAW_MOTOR_ONLINE |
                 BIG_YAW_RATE_VALID | BIG_YAW_RATE_DEGRADED};
    BigYawFeedback_t decoded;
    assert(BoardLinkPackFeedback(&feedback, bytes));
    assert(BoardLinkUnpackFeedback(bytes, &decoded));
    assert(fabsf(decoded.chassis_rate_rad_s - feedback.chassis_rate_rad_s) < 0.0006f);
    assert((decoded.flags & (BIG_YAW_RATE_VALID | BIG_YAW_RATE_DEGRADED)) ==
           (BIG_YAW_RATE_VALID | BIG_YAW_RATE_DEGRADED));
    feedback.chassis_rate_rad_s = NAN;
    assert(!BoardLinkPackFeedback(&feedback, bytes));
    BigYawCommand_t command = {.relative_target_rad = -1.25f,
        .rate_ff_rad_s = 2.345f,
        .request = BIG_YAW_REQUEST_AIM, .valid = true};
    BigYawCommand_t command_decoded;
    assert(BoardLinkPackYawCommand(&command, bytes));
    assert(BoardLinkUnpackYawCommand(bytes, &command_decoded));
    assert(command_decoded.valid &&
           fabsf(command_decoded.relative_target_rad + 1.25f) < 0.00006f &&
           fabsf(command_decoded.rate_ff_rad_s - 2.345f) < 0.001f);
    bytes[4] = 1U;
    assert(!BoardLinkUnpackYawCommand(bytes, &command_decoded));
    BoardRefereeState_t referee = {.shooter_heat = 12, .shooter_heat_limit = 200,
        .bullet_speed_m_s = 23.45f, .team_color = 1U, .valid = true};
    BoardRefereeState_t referee_decoded;
    assert(BoardLinkPackRefereeState(&referee, bytes));
    assert(BoardLinkUnpackRefereeState(bytes, &referee_decoded));
    assert(referee_decoded.valid && referee_decoded.shooter_heat == 12);
    assert(referee_decoded.shooter_heat_limit == 200 && referee_decoded.team_color == 1U);
    assert(fabsf(referee_decoded.bullet_speed_m_s - 23.45f) < 0.006f);
    bytes[6] |= 0x40U;
    assert(!BoardLinkUnpackRefereeState(bytes, &referee_decoded));
}

int main(void)
{
    CheckCodec();
    CheckReconnect();
    CheckSendRetry();
    printf("PASS board role %d: duplicate rejection, timeout/reboot, BUSY/ERROR retry, seq and phase\n", ROBOT_BOARD_ROLE);
    return 0;
}
