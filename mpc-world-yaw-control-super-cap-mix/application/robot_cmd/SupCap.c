/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       SupCap.c/h
  * @brief      超级电容通信状态与安全状态机
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  */

#include "SupCap.h"

#include "CAN_cmd_SupCap.h"
#include "CAN_receive.h"
#include "cmsis_os.h"
#include "referee.h"
#include "robot_param.h"
#include "stm32f4xx_hal.h"

#include <math.h>
#include <string.h>

static SupCap_s SUP_CAP_CONTEXT;

static uint16_t ClampU16(uint16_t value, uint16_t lower, uint16_t upper)
{
    if (value < lower) return lower;
    if (value > upper) return upper;
    return value;
}

static void RequireDisableConfirmation(SupCap_s *p_sup_cap, const SupCapMeasure_s *measure)
{
    p_sup_cap->disable_confirmed = false;
    p_sup_cap->disable_feedback_count = measure->feedback_count;
    p_sup_cap->set.enable_dcdc = false;
}

void SupCapInit(SupCap_s *p_sup_cap, uint8_t can)
{
    if (p_sup_cap == NULL) return;

    memset(p_sup_cap, 0, sizeof(*p_sup_cap));
    p_sup_cap->id = 1U;
    p_sup_cap->type = SUP_CAP_1;
    p_sup_cap->can = can;
    p_sup_cap->offline = true;
    p_sup_cap->state = SUP_CAP_STATE_BOOT;
    p_sup_cap->fdb.output_disabled = true;
    p_sup_cap->set.enable_dcdc = false;
    p_sup_cap->set.system_restart = false;
    p_sup_cap->set.referee_power_limit = SUP_CAP_DEFAULT_POWER_LIMIT;
    p_sup_cap->set.energy_buffer = SUP_CAP_DEFAULT_ENERGY_BUFFER;
}

void SupCapControlStep(
    SupCap_s *p_sup_cap, const SupCapMeasure_s *measure, bool referee_valid,
    uint16_t referee_power_limit, uint16_t energy_buffer, uint32_t now)
{
    if (p_sup_cap == NULL || measure == NULL) return;

    p_sup_cap->fdb.status_flags = measure->status_flags;
    p_sup_cap->fdb.output_disabled = measure->output_disabled;
    p_sup_cap->fdb.chassis_power = measure->chassis_power;
    p_sup_cap->fdb.chassis_power_limit = measure->chassis_power_limit;
    p_sup_cap->fdb.cap_energy = measure->cap_energy;
    p_sup_cap->fdb.last_fdb_time = measure->last_fdb_time;
    p_sup_cap->fdb.feedback_count = measure->feedback_count;
    p_sup_cap->set.system_restart = false;

    if (!p_sup_cap->startup_disable_sent)
    {
        p_sup_cap->offline = true;
        p_sup_cap->state = SUP_CAP_STATE_BOOT;
        RequireDisableConfirmation(p_sup_cap, measure);
        return;
    }

    if (p_sup_cap->consecutive_tx_failures >= SUP_CAP_TX_FAILURE_LIMIT)
    {
        p_sup_cap->state = SUP_CAP_STATE_TX_ERROR;
        RequireDisableConfirmation(p_sup_cap, measure);
        return;
    }

    if (measure->feedback_count == 0U)
    {
        p_sup_cap->offline = true;
        p_sup_cap->state = SUP_CAP_STATE_WAIT_FEEDBACK;
        p_sup_cap->set.enable_dcdc = false;
        return;
    }

    if ((uint32_t)(now - measure->last_fdb_time) >= SUP_CAP_FEEDBACK_TIMEOUT_MS)
    {
        p_sup_cap->offline = true;
        p_sup_cap->state = SUP_CAP_STATE_OFFLINE;
        RequireDisableConfirmation(p_sup_cap, measure);
        return;
    }

    p_sup_cap->offline = false;
    if ((measure->status_flags & SUP_CAP_FAULT_MASK) != 0U ||
        !isfinite(measure->chassis_power))
    {
        p_sup_cap->state = SUP_CAP_STATE_FAULT;
        RequireDisableConfirmation(p_sup_cap, measure);
        /* 仅对超电主动上报的故障位发受限软复位脉冲（2s 冷却、最多 3 次、全程禁 DCDC）。 */
        if ((measure->status_flags & SUP_CAP_FAULT_MASK) != 0U &&
            p_sup_cap->fault_restart_attempts < SUP_CAP_FAULT_RESTART_MAX_ATTEMPTS &&
            (p_sup_cap->fault_restart_attempts == 0U ||
             (uint32_t)(now - p_sup_cap->last_restart_time) >=
                 SUP_CAP_FAULT_RESTART_COOLDOWN_MS))
        {
            p_sup_cap->set.system_restart = true;
            p_sup_cap->last_restart_time = now;
            p_sup_cap->fault_restart_attempts++;
        }
        return;
    }

    if (!referee_valid)
    {
        p_sup_cap->state = SUP_CAP_STATE_WAIT_REFEREE;
        RequireDisableConfirmation(p_sup_cap, measure);
        p_sup_cap->set.referee_power_limit = SUP_CAP_DEFAULT_POWER_LIMIT;
        p_sup_cap->set.energy_buffer = SUP_CAP_DEFAULT_ENERGY_BUFFER;
        return;
    }

    if (!p_sup_cap->disable_confirmed)
    {
        if (measure->feedback_count > p_sup_cap->disable_feedback_count &&
            measure->output_disabled)
        {
            p_sup_cap->disable_confirmed = true;
        }
        else
        {
            p_sup_cap->state = SUP_CAP_STATE_WAIT_DISABLE_CONFIRM;
            p_sup_cap->set.enable_dcdc = false;
            return;
        }
    }

    p_sup_cap->set.referee_power_limit = ClampU16(
        referee_power_limit, SUP_CAP_REFEREE_POWER_MIN, SUP_CAP_REFEREE_POWER_MAX);
    p_sup_cap->set.energy_buffer = ClampU16(energy_buffer, 0U, SUP_CAP_ENERGY_BUFFER_MAX);
    p_sup_cap->set.enable_dcdc = true;
    p_sup_cap->state = measure->output_disabled ?
        SUP_CAP_STATE_ENABLE_REQUESTED : SUP_CAP_STATE_RUNNING;
    if (p_sup_cap->state == SUP_CAP_STATE_RUNNING)
    {
        p_sup_cap->fault_restart_attempts = 0U;
    }
}

void SupCapRecordTxResult(SupCap_s *p_sup_cap, bool success, uint32_t now)
{
    if (p_sup_cap == NULL) return;

    if (success)
    {
        p_sup_cap->last_tx_time = now;
        p_sup_cap->consecutive_tx_failures = 0U;
        if (!p_sup_cap->set.enable_dcdc) p_sup_cap->startup_disable_sent = true;
        return;
    }

    p_sup_cap->tx_fail_count++;
    if (p_sup_cap->consecutive_tx_failures < UINT8_MAX)
        p_sup_cap->consecutive_tx_failures++;
    if (p_sup_cap->consecutive_tx_failures >= SUP_CAP_TX_FAILURE_LIMIT)
    {
        p_sup_cap->state = SUP_CAP_STATE_TX_ERROR;
        p_sup_cap->set.enable_dcdc = false;
        p_sup_cap->disable_confirmed = false;
    }
}

void GetSupCapSnapshot(SupCap_s *p_sup_cap)
{
    if (p_sup_cap == NULL) return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    memcpy(p_sup_cap, &SUP_CAP_CONTEXT, sizeof(*p_sup_cap));
    __set_PRIMASK(mask);
}

bool SupCapIsAvailable(void)
{
    SupCap_s snapshot;
    GetSupCapSnapshot(&snapshot);
    return snapshot.state == SUP_CAP_STATE_RUNNING && !snapshot.offline;
}

void sup_cap_task(void const *argument)
{
    // 任务入口参数未使用，消除编译告警
    (void)argument;
    // 初始化超电状态机上下文：默认禁止放电，等待反馈与裁判数据
    SupCapInit(&SUP_CAP_CONTEXT, SUP_CAP_CAN);

    // 主循环：以 SUP_CAP_COMMAND_PERIOD_MS 为周期闭环控制超电
    for (;;)
    {
        SupCapMeasure_s measure;
        // 功率上限与能量缓冲先取安全默认值，读取失败时作为回退值
        uint16_t referee_power_limit = SUP_CAP_DEFAULT_POWER_LIMIT;
        uint16_t energy_buffer = SUP_CAP_DEFAULT_ENERGY_BUFFER;
        // 读取超电 0x051 反馈快照（关中断拷贝，避免跨字段撕裂）
        GetSupCapMeasure(&measure);
        // 读取裁判系统底盘功率上限与缓冲能量；脱离裁判测试时使用安全默认值。
#if REFEREE_POWER_LIMIT_ENABLE
        bool referee_valid = GetRefereePowerData(&referee_power_limit, &energy_buffer);
#else
        bool referee_valid = true;
#endif
        // 获取当前系统毫秒时间戳
        uint32_t now = HAL_GetTick();

        // 运行安全状态机：综合反馈/裁判/故障等信息，决定是否允许放电
        SupCapControlStep(
            &SUP_CAP_CONTEXT, &measure, referee_valid,
            referee_power_limit, energy_buffer, now);
        // 将状态机产出的控制量打包为 0x061 帧并通过 CAN 下发
        HAL_StatusTypeDef tx = CanCmdSupCap(
            SUP_CAP_CONTEXT.can, SUP_CAP_CONTEXT.set.enable_dcdc,
            SUP_CAP_CONTEXT.set.system_restart,
            SUP_CAP_CONTEXT.set.referee_power_limit,
            SUP_CAP_CONTEXT.set.energy_buffer);
        // 记录本次发送结果：成功清零连续失败计数，失败累计并在超限时进入错误态
        SupCapRecordTxResult(&SUP_CAP_CONTEXT, tx == HAL_OK, now);
        // 延时固定周期，控制任务执行频率
        osDelay(SUP_CAP_COMMAND_PERIOD_MS);
    }
}

/************************ END OF FILE ************************/
