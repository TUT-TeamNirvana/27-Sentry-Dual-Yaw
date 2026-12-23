/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       CAN_communication.c/h
  * @brief      CAN通信部分
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     May-27-2024     Penguin         1. done
  *
  @verbatim
  ==============================================================================
板间通信时stdid的内容如下
data_type + (data_id << 4) + target_id

bit 0-3: target_id
bit 4-7: data_id
bit 8-11: data_type

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  */
#include "CAN_communication.h"

#include "bsp_can.h"
#include "can_typedef.h"
#include "gimbal.h"
#include "robot_param.h"
#include "string.h"
#include "user_lib.h"

/* Encode wire bits explicitly: packed C bitfields differ between compiler ABIs. */
static void WriteU64(uint8_t data[8], uint64_t bits)
{
    for (unsigned i=0;i<8;i++) data[i]=(uint8_t)(bits>>(8*i));
}

static HAL_StatusTypeDef SendData(uint8_t can, uint16_t id, const uint8_t data[8])
{
    CanCtrlData_s packet = {.tx_header = {.IDE=CAN_ID_STD, .RTR=CAN_RTR_DATA, .DLC=8}};
    packet.hcan = can == 1 ? &hcan1 : (can == 2 ? &hcan2 : NULL);
    packet.tx_header.StdId = id;
    memcpy(packet.tx_data, data, 8);
    return CAN_SendTxMessage(&packet);
}

/* Retain the existing Polarbear 0x400/type/target/index wire format. */
void ChassisBoardCanLoop(void)
{
#if CONTROL_TYPE == CHASSIS_ONLY
    static uint32_t last;
    static bool sent;
    uint32_t now = HAL_GetTick();
    if (sent && (uint32_t)(now-last) < CHASSIS_BOARD_SEND_PERIOD_MS) return;
    sent = true;
    last = now;
    CanSendRcDataToBoard(CHASSIS_BOARD_CAN, CHASSIS_PEER_BOARD_ID, 0);
    CanSendRcDataToBoard(CHASSIS_BOARD_CAN, CHASSIS_PEER_BOARD_ID, 1);
#endif
}

/*-------------------- Public functions --------------------*/

HAL_StatusTypeDef CanSendRcDataToBoard(uint8_t can, uint16_t target_id, uint16_t index)
{
    if (target_id > 7 || index > 1) return HAL_ERROR;
    uint16_t std_id = CAN_STD_ID_PACK_BASE | CAN_STD_ID_Rc << TYPE_ID_OFFSET |
                      (target_id << TARGET_ID_OFFSET) | index;

    RC_ctrl_t snapshot;
    bool online = RC_ReadSnapshot(&snapshot);
    if (!online) snapshot.rc.s[0] = snapshot.rc.s[1] = RC_SW_DOWN;
    const RC_ctrl_t *rc_ctrl = &snapshot;

    uint8_t data[8];
    uint64_t bits = 0;
    if (index == 0) {
        for (unsigned i=0;i<5;i++) bits |= (uint64_t)(rc_ctrl->rc.ch[i]+1024) << (11*i);
        bits |= (uint64_t)rc_ctrl->rc.s[0] << 55;
        bits |= (uint64_t)rc_ctrl->rc.s[1] << 57;
        bits |= (uint64_t)!online << 59;
    } else {
        uint16_t x = (uint16_t)(rc_ctrl->mouse.x / 2) & 0x7FFFU;
        uint16_t y = (uint16_t)(rc_ctrl->mouse.y / 2) & 0x7FFFU;
        bits = x | (uint64_t)rc_ctrl->mouse.press_l << 15 |
            (uint64_t)y << 16 | (uint64_t)rc_ctrl->mouse.press_r << 31 |
            (uint64_t)(uint16_t)rc_ctrl->mouse.z << 32 | (uint64_t)rc_ctrl->key.v << 48;
    }
    WriteU64(data, bits);
    return SendData(can, std_id, data);
}

void CanSendGimbalDataToBoard(uint8_t can, uint16_t target_id, uint16_t index)
{
    uint16_t std_id = CAN_STD_ID_PACK_BASE | CAN_STD_ID_Gimbal << TYPE_ID_OFFSET |
                      (target_id << TARGET_ID_OFFSET) | index;

    float delta_yaw_mid = GetGimbalDeltaYawMid();
    bool yaw_motor_offline = true;
    bool init_judge = GetGimbalInitJudgeReturn();

    uint8_t data[8] = {0};
    memcpy(data, &delta_yaw_mid, sizeof(delta_yaw_mid));
    data[4] = yaw_motor_offline;
    data[5] = init_judge;
    SendData(can, std_id, data);
}

/*------------------------------ End of File ------------------------------*/
