/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       SupCap.c/h
  * @brief      超级电容通信状态与安全状态机
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  */

#ifndef SUPCAP_H
#define SUPCAP_H

#include "stdbool.h"
#include "stdint.h"

#define SUP_CAP_COMMAND_ID  0x061U
#define SUP_CAP_FEEDBACK_ID 0x051U
#define SUP_CAP_FAULT_MASK  0x7FU
#define SUP_CAP_OUTPUT_DISABLED_MASK 0x80U

#define SUP_CAP_REFEREE_POWER_MIN 30U
#define SUP_CAP_REFEREE_POWER_MAX 250U
#define SUP_CAP_ENERGY_BUFFER_MAX 300U
#define SUP_CAP_FAULT_RESTART_COOLDOWN_MS 2000U
#define SUP_CAP_FAULT_RESTART_MAX_ATTEMPTS 3U

typedef enum {
    SUP_CAP_1 = 1,
    SUP_CAP_2,
} SupCapType_e;

typedef enum {
    SUP_CAP_STATE_BOOT = 0,
    SUP_CAP_STATE_WAIT_FEEDBACK,
    SUP_CAP_STATE_WAIT_REFEREE,
    SUP_CAP_STATE_WAIT_DISABLE_CONFIRM,
    SUP_CAP_STATE_ENABLE_REQUESTED,
    SUP_CAP_STATE_RUNNING,
    SUP_CAP_STATE_FAULT,
    SUP_CAP_STATE_OFFLINE,
    SUP_CAP_STATE_TX_ERROR,
} SupCapState_e;

/** 超电控制器0x051原始反馈。 */
typedef struct
{
    uint8_t status_flags;          // bit0~6故障，bit7输出关闭
    bool output_disabled;
    float chassis_power;           // IEEE-754 float32，小端，工程上按W使用
    uint16_t chassis_power_limit;  // 小端uint16，工程上按W使用
    uint8_t cap_energy;            // 0~255，对应0~100%能量比例
    uint32_t last_fdb_time;
    uint32_t feedback_count;
} SupCapMeasure_s;

/** C板侧超电状态机上下文。 */
typedef struct
{
    uint8_t id;
    SupCapType_e type;
    uint8_t can;
    bool offline;
    bool startup_disable_sent;
    bool disable_confirmed;
    uint32_t disable_feedback_count;
    SupCapState_e state;

    struct
    {
        uint8_t status_flags;
        bool output_disabled;
        float chassis_power;
        uint16_t chassis_power_limit;
        uint8_t cap_energy;
        uint32_t last_fdb_time;
        uint32_t feedback_count;
    } fdb;

    struct
    {
        bool enable_dcdc;
        bool system_restart;
        uint16_t referee_power_limit;
        uint16_t energy_buffer;
    } set;

    uint32_t last_tx_time;
    uint32_t tx_fail_count;
    uint8_t consecutive_tx_failures;
    uint32_t last_restart_time;
    uint8_t fault_restart_attempts;
} SupCap_s;

void SupCapInit(SupCap_s *p_sup_cap, uint8_t can);
void SupCapControlStep(
    SupCap_s *p_sup_cap, const SupCapMeasure_s *measure, bool referee_valid,
    uint16_t referee_power_limit, uint16_t energy_buffer, uint32_t now);
void SupCapRecordTxResult(SupCap_s *p_sup_cap, bool success, uint32_t now);
void GetSupCapSnapshot(SupCap_s *p_sup_cap);
bool SupCapIsAvailable(void);
void sup_cap_task(void const *argument);

#endif
/************************ END OF FILE ************************/
