/**
 * @file  bsp_dwt.h
 * @brief Cortex-M4 DWT 周期计数器时间基准（移植自 LIF basic_framework 的 bsp_dwt）
 * @note  PID 的积分/微分需要真实时间间隔 dt。本文件只做"读计数器换算成秒"，
 *        不做定时器中断，也不重置 CYCCNT，因此可以和 IMU_task 里已有的
 *        DWT->CYCCNT 使用者共存。
 */
#ifndef BSP_DWT_H
#define BSP_DWT_H

#include <stdint.h>

/**
 * @brief  使能 DWT 周期计数器（幂等，不清零，不打断已有使用者）
 * @note   可重复调用；第一次用到时 DWT_GetDeltaT 内部也会自动调用一次。
 */
void DWT_Init(void);

/**
 * @brief  返回计数器的原始值（单位：CPU 周期）
 */
uint32_t DWT_GetCycleCount(void);

/**
 * @brief  获取相对上次调用该 pid 计时器的时间间隔，单位 s
 * @param  cnt_last 该 PID 实例自己的上一次计数值，调用者持有
 * @retval 时间间隔，单位 s；首次调用返回 0
 */
float DWT_GetDeltaT(uint32_t *cnt_last);

/**
 * @brief  上电以来的时间轴，单位 ms（float 精度约到 0.06ms）
 */
float DWT_GetTimeline_ms(void);

/**
 * @brief  上电以来的单调 64 位时间轴，单位 us（中断安全）
 */
uint64_t DWT_GetTimeline_us(void);

/**
 * @brief  阻塞忙等，单位 s
 */
void DWT_Delay(float seconds);

#endif
/*------------------------------ End of File ------------------------------*/
