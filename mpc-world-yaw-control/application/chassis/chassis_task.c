/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       chassis_task.c/h
  * @brief      chassis control task,
  *             底盘控制任务
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Apr-1-2024      Penguin         1. done
  *  V1.0.1     Apr-16-2024     Penguin         1. 完成基本框架
  *  V1.0.2     Jun-13-2024     Penguin         1. 添加默认的任务控制时间类宏定义
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  */
#include "chassis_task.h"

#include "attribute_typedef.h"

#include "chassis_mecanum.h"
#include "chassis_omni.h"
#include "chassis_steering.h"
#include "cmsis_os.h"
#include "usb_debug.h"
#include "move_test.h"
#ifndef CHASSIS_TASK_INIT_TIME
#define CHASSIS_TASK_INIT_TIME 357
#endif  // CHASSIS_TASK_INIT_TIME

#ifndef CHASSIS_CONTROL_TIME_MS
#define CHASSIS_CONTROL_TIME_MS 2
#endif  // CHASSIS_CONTROL_TIME_MS

#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t chassis_high_water;
#endif

__weak void ChassisPublish(void);
__weak void ChassisInit(void);
__weak void ChassisHandleException(void);
__weak void ChassisSetMode(void);
__weak void ChassisObserver(void);
__weak void ChassisReference(void);
__weak void ChassisConsole(void);
__weak void ChassisPowerLimit(void);
__weak void ChassisSendCmd(void);

/**
 * @brief          底盘任务，间隔 CHASSIS_CONTROL_TIME_MS 2ms
 * @param[in]      pvParameters: 空
 * @retval         none
 */
void chassis_task(void const * pvParameters)
{
    ChassisPublish();
    // 空闲一段时间
    vTaskDelay(CHASSIS_TASK_INIT_TIME);
    /* Test mode owns its CAN IDs and registers its own motor objects.  Do not
     * initialize the normal chassis in that mode, otherwise two controllers
     * can publish commands for the same motor group. */
    const bool motor_test_enabled = MoveTestIsEnabled();
    if (!motor_test_enabled) ChassisInit();

    TickType_t scheduled = xTaskGetTickCount();
    while (1) {
        // 更新状态量
        if (motor_test_enabled) {
            MoveTestRun();
        } else {
            // 更新状态量
            ChassisObserver();
            // 处理异常
            ChassisHandleException();
            // 设置底盘模式
            ChassisSetMode();
            // 更新目标量
            ChassisReference();
            // 计算控制量
            ChassisConsole();
#if CHASSIS_POWER_LIMIT_ENABLE
            // 在发送前根据功率模型约束四轮电流
            ChassisPowerLimit();
#endif
            // 发送控制量
            ChassisSendCmd();
        }
        // 系统延时
        vTaskDelayUntil(&scheduled, pdMS_TO_TICKS(CHASSIS_CONTROL_TIME_MS));
        if ((TickType_t)(xTaskGetTickCount() - scheduled) >= pdMS_TO_TICKS(CHASSIS_CONTROL_TIME_MS))
            scheduled = xTaskGetTickCount();

#if INCLUDE_uxTaskGetStackHighWaterMark
        chassis_high_water = uxTaskGetStackHighWaterMark(NULL);
#endif
    }
}

__weak void ChassisPublish(void)
{
    /* 
     NOTE : 在其他文件中定义具体内容
    */
}
__weak void ChassisInit(void)
{
    /* 
     NOTE : 在其他文件中定义具体内容
    */
}
__weak void ChassisHandleException(void)
{
    /* 
     NOTE : 在其他文件中定义具体内容
    */
}
__weak void ChassisSetMode(void)
{
    /* 
     NOTE : 在其他文件中定义具体内容
    */
}
__weak void ChassisObserver(void)
{
    /* 
     NOTE : 在其他文件中定义具体内容
    */
}
__weak void ChassisReference(void)
{
    /* 
     NOTE : 在其他文件中定义具体内容
    */
}
__weak void ChassisConsole(void)
{
    /* 
     NOTE : 在其他文件中定义具体内容
    */
}
// __weak void ChassisPowerLimit(void)
// {
//     /*
//      NOTE : 功率模块未启用时保持原始控制量
//     */
// }
__weak void ChassisSendCmd(void)
{
    /* 
     NOTE : 在其他文件中定义具体内容
    */
}

/*------------------------------ Calibrate Function ------------------------------*/

/**
  * @brief          设置底盘校准值，将底盘的校准数据设置为传入的校准值
  * @param[in]      motor_middle:电机中值
  * @retval         返回空
  * @note           底盘任务内部调用的函数
  */
__weak void ChassisSetCaliData(const fp32 motor_middle[4])
{
    /* 
     NOTE : 在其他文件中定义具体内容
    */
}

/**
  * @brief          底盘校准计算，将校准记录的中值,最大 最小值返回
  * @param[out]     motor_middle:电机中值
  * @retval         返回空
  * @note           底盘任务内部调用的函数
  */
__weak bool_t ChassisCmdCali(fp32 motor_middle[4])
{
    /* 
     NOTE : 在其他文件中定义具体内容
    */
    static uint32_t cnt = 0;
    cnt++;
    if (cnt > 1000) {
        motor_middle[0] = 0.0f;
        motor_middle[1] = 0.0f;
        motor_middle[2] = 0.0f;
        motor_middle[3] = 0.0f;
        cnt = 0;
        return 1;
    } else {
        return 0;
    }
}

/**
  * @brief          底盘校准设置，将校准的底盘中值以及最小最大机械相对角度
  * @param[in]      motor_middle:电机中值
  * @retval         返回空
  * @note           提供给校准任务调用的钩子函数
  */
void set_cali_chassis_hook(const fp32 motor_middle[4]) { ChassisSetCaliData(motor_middle); }

/**
  * @brief          底盘校准计算，将校准记录的中值,最大 最小值返回
  * @param[out]     motor_middle:电机中值
  * @retval         返回1 代表成功校准完毕， 返回0 代表未校准完
  * @note           提供给校准任务调用的钩子函数
  */
bool_t cmd_cali_chassis_hook(fp32 motor_middle[4]) { return ChassisCmdCali(motor_middle); }

/*------------------------------ End of File ------------------------------*/
