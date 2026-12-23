/**
  ****************************(C) COPYRIGHT 2026****************************
  * @file       supcap_test.c
  * @brief      超级电容0x061发送、0x051状态及掉线保护测试
  ****************************(C) COPYRIGHT 2026****************************
  */

#include "supcap_test.h"

#include "CAN_cmd_SupCap.h"
#include "CAN_receive.h"
#include "robot_param.h"
#include "stm32f4xx_hal.h"
#if __USB_SEND_DEBUG
#include "usb_debug.h"
#endif

#include <string.h>

static SupCap_s test_sup_cap;
static SupCapTestStatus_s test_status;
static uint16_t test_power_limit_w = SUP_CAP_TEST_POWER_LIMIT_W;
static uint16_t test_energy_buffer = SUP_CAP_TEST_ENERGY_BUFFER;
static uint32_t last_run_time;

#if __USB_SEND_DEBUG
enum
{
    SUP_CAP_DEBUG_CHASSIS_POWER = 0,
    SUP_CAP_DEBUG_POWER_LIMIT,
    SUP_CAP_DEBUG_CAP_ENERGY,
    SUP_CAP_DEBUG_STATUS_FLAGS,
    SUP_CAP_DEBUG_STATE,
    SUP_CAP_DEBUG_ONLINE,
    SUP_CAP_DEBUG_OUTPUT_DISABLED,
    SUP_CAP_DEBUG_DCDC_COMMAND,
    SUP_CAP_DEBUG_FEEDBACK_COUNT,
    SUP_CAP_DEBUG_TX_FAIL_COUNT,
};
#endif

static uint16_t clamp_u16(uint16_t value, uint16_t minimum, uint16_t maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static void update_status(const SupCapMeasure_s *measure, bool tx_ok, uint32_t now)
{
    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    test_status.initialized = true;
    test_status.online =
        measure->feedback_count != 0U &&
        (uint32_t)(now - measure->last_fdb_time) < SUP_CAP_FEEDBACK_TIMEOUT_MS;
    test_status.tx_ok = tx_ok;
    test_status.state = test_sup_cap.state;
    test_status.status_flags = measure->status_flags;
    test_status.output_disabled = measure->output_disabled;
    test_status.chassis_power = measure->chassis_power;
    test_status.chassis_power_limit = measure->chassis_power_limit;
    test_status.cap_energy = measure->cap_energy;
    test_status.feedback_count = measure->feedback_count;
    test_status.tx_fail_count = test_sup_cap.tx_fail_count;
    __set_PRIMASK(irq_mask);
}

#if __USB_SEND_DEBUG
/**
 * @brief 将超电状态写入框架已有的10路USB Debug数据包。
 * @note 这里只更新调试数据，由usb_task作为唯一CDC发送者统一发送。
 */
static void update_usb_debug_data(void)
{
    ModifyDebugDataPackage(
        SUP_CAP_DEBUG_CHASSIS_POWER, test_status.chassis_power, "cap_pwr");
    ModifyDebugDataPackage(
        SUP_CAP_DEBUG_POWER_LIMIT, (float)test_status.chassis_power_limit, "pwr_lim");
    ModifyDebugDataPackage(
        SUP_CAP_DEBUG_CAP_ENERGY,
        (float)test_status.cap_energy * (100.0f / 255.0f), "cap_pct");
    ModifyDebugDataPackage(
        SUP_CAP_DEBUG_STATUS_FLAGS, (float)test_status.status_flags, "cap_stat");
    ModifyDebugDataPackage(
        SUP_CAP_DEBUG_STATE, (float)test_status.state, "cap_state");
    ModifyDebugDataPackage(
        SUP_CAP_DEBUG_ONLINE, test_status.online ? 1.0f : 0.0f, "cap_on");
    ModifyDebugDataPackage(
        SUP_CAP_DEBUG_OUTPUT_DISABLED,
        test_status.output_disabled ? 1.0f : 0.0f, "out_off");
    ModifyDebugDataPackage(
        SUP_CAP_DEBUG_DCDC_COMMAND,
        test_sup_cap.set.enable_dcdc ? 1.0f : 0.0f, "dcdc_cmd");
    ModifyDebugDataPackage(
        SUP_CAP_DEBUG_FEEDBACK_COUNT, (float)test_status.feedback_count, "fdb_cnt");
    ModifyDebugDataPackage(
        SUP_CAP_DEBUG_TX_FAIL_COUNT, (float)test_status.tx_fail_count, "tx_fail");
}
#endif

void sup_cap_test_init(void)
{
    memset(&test_status, 0, sizeof(test_status));
    test_power_limit_w = SUP_CAP_TEST_POWER_LIMIT_W;
    test_energy_buffer = SUP_CAP_TEST_ENERGY_BUFFER;
    SupCapInit(&test_sup_cap, SUP_CAP_CAN);
    test_status.initialized = true;
    test_status.enable_requested = false;
    test_status.state = test_sup_cap.state;
    test_status.output_disabled = true;

    /* 允许init之后第一次run立即发送一帧安全关闭命令。 */
    last_run_time = HAL_GetTick() - SUP_CAP_COMMAND_PERIOD_MS;
}

void sup_cap_test_set_enable(bool enable)
{
    test_status.enable_requested = enable;
}

void sup_cap_test_set_power(uint16_t power_limit_w, uint16_t energy_buffer)
{
    test_power_limit_w = clamp_u16(
        power_limit_w, SUP_CAP_REFEREE_POWER_MIN, SUP_CAP_REFEREE_POWER_MAX);
    test_energy_buffer = clamp_u16(energy_buffer, 0U, SUP_CAP_ENERGY_BUFFER_MAX);
}

void sup_cap_test_run(void)
{
    if (!test_status.initialized) return;

    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_run_time) < SUP_CAP_COMMAND_PERIOD_MS) return;
    last_run_time = now;

    SupCapMeasure_s measure;
    GetSupCapMeasure(&measure);

    /* enable_requested同时充当测试授权：撤销授权会经过状态机持续发送关闭命令。 */
    SupCapControlStep(
        &test_sup_cap, &measure, test_status.enable_requested,
        test_power_limit_w, test_energy_buffer, now);

    /* 测试协议固定携带80 W/60；即使当前为关闭命令也保持这两个字段可检查。 */
    test_sup_cap.set.referee_power_limit = test_power_limit_w;
    test_sup_cap.set.energy_buffer = test_energy_buffer;

    HAL_StatusTypeDef tx_result = CanCmdSupCap(
        test_sup_cap.can, test_sup_cap.set.enable_dcdc,
        test_sup_cap.set.system_restart,
        test_sup_cap.set.referee_power_limit,
        test_sup_cap.set.energy_buffer);
    bool tx_ok = tx_result == HAL_OK;
    SupCapRecordTxResult(&test_sup_cap, tx_ok, now);
    update_status(&measure, tx_ok, now);
#if __USB_SEND_DEBUG
    update_usb_debug_data();
#endif
}

bool sup_cap_test_is_online(void)
{
    return test_status.online;
}

void sup_cap_test_get_status(SupCapTestStatus_s *status)
{
    if (status == NULL) return;
    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    memcpy(status, &test_status, sizeof(*status));
    __set_PRIMASK(irq_mask);
}

/************************ END OF FILE ************************/
