/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       CAN_cmd_SupCap.c/h
  * @brief      C板向超级电容控制器发送0x061控制帧
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  */
#include "CAN_cmd_SupCap.h"

#include "SupCap.h"

HAL_StatusTypeDef CanCmdSupCap(
    uint8_t can, bool enable_dcdc, bool system_restart,
    uint16_t referee_power_limit, uint16_t energy_buffer)
{
    CanCtrlData_s packet = {
        .tx_header = {
            .StdId = SUP_CAP_COMMAND_ID,
            .IDE = CAN_ID_STD,
            .RTR = CAN_RTR_DATA,
            .DLC = 8,
        },
    };

    packet.hcan = can == 1U ? &hcan1 : (can == 2U ? &hcan2 : NULL);
    if (packet.hcan == NULL) return HAL_ERROR;

    packet.tx_data[0] = (enable_dcdc ? 0x01U : 0U) | (system_restart ? 0x02U : 0U);
    packet.tx_data[1] = (uint8_t)referee_power_limit;
    packet.tx_data[2] = (uint8_t)(referee_power_limit >> 8);
    packet.tx_data[3] = (uint8_t)energy_buffer;
    packet.tx_data[4] = (uint8_t)(energy_buffer >> 8);
    packet.tx_data[5] = 0U;
    packet.tx_data[6] = 0U;
    packet.tx_data[7] = 0U;

    return CAN_SendTxMessage(&packet);
}

/************************ END OF FILE ************************/
