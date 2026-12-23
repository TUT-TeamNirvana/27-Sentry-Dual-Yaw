/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       CAN_cmd_SupCap.c/h
  * @brief      C板向超级电容控制器发送0x061控制帧
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  */
#ifndef CAN_CMD_SUPCAP_H
#define CAN_CMD_SUPCAP_H

#include "bsp_can.h"
#include "stdbool.h"
#include "stdint.h"

HAL_StatusTypeDef CanCmdSupCap(
    uint8_t can, bool enable_dcdc, bool system_restart,
    uint16_t referee_power_limit, uint16_t energy_buffer);

#endif
/************************ END OF FILE ************************/
