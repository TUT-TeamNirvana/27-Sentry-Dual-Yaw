/**
  ****************************(C) COPYRIGHT 2026****************************
  * @file       supcap_test.h
  * @brief      __DEVELOP模式下的超级电容独立测试接口
  ****************************(C) COPYRIGHT 2026****************************
  */

#ifndef SUPCAP_TEST_H
#define SUPCAP_TEST_H

#include "SupCap.h"

#include <stdbool.h>
#include <stdint.h>

#define SUP_CAP_TEST_POWER_LIMIT_W 80U
#define SUP_CAP_TEST_ENERGY_BUFFER 60U

typedef struct
{
    bool initialized;
    bool enable_requested;
    bool online;
    bool tx_ok;
    SupCapState_e state;
    uint8_t status_flags;
    bool output_disabled;
    float chassis_power;
    uint16_t chassis_power_limit;
    uint8_t cap_energy;
    uint32_t feedback_count;
    uint32_t tx_fail_count;
} SupCapTestStatus_s;

void sup_cap_test_init(void);
void sup_cap_test_run(void);

void sup_cap_test_set_enable(bool enable);
void sup_cap_test_set_power(uint16_t power_limit_w, uint16_t energy_buffer);
bool sup_cap_test_is_online(void);
void sup_cap_test_get_status(SupCapTestStatus_s *status);

#endif
/************************ END OF FILE ************************/
