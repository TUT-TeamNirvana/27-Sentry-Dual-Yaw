/**
 * @file  bsp_dwt.c
 * @brief Cortex-M4 DWT 周期计数器时间基准
 * @note  与 LIF 版本的差别：LIF 的 DWT_Init 会把 CYCCNT 清零，本工程
 *        IMU_task 已经在用 DWT->CYCCNT 做陀螺采样时间戳，清零会打断它，
 *        所以这里只置使能位，绝不写 CYCCNT。
 */
#include "bsp_dwt.h"

#include "main.h"

static uint8_t dwt_ready = 0;
static uint32_t cyccnt_last = 0;
static uint64_t cyccnt_total = 0;

void DWT_Init(void)
{
    if (dwt_ready)
        return;
    /* TRCENA 打开后 DWT 才可访问；CYCCNTENA 打开后 CYCCNT 开始自增。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    cyccnt_last = DWT->CYCCNT;
    cyccnt_total = 0;
    dwt_ready = 1;
}

uint32_t DWT_GetCycleCount(void)
{
    if (!dwt_ready)
        DWT_Init();
    return DWT->CYCCNT;
}

float DWT_GetDeltaT(uint32_t *cnt_last)
{
    if (cnt_last == NULL)
        return 0.0f;
    if (!dwt_ready)
        DWT_Init();

    const uint32_t now = DWT->CYCCNT;
    /* 无符号相减天然处理 32 位回绕（168MHz 下约 25.6s 一圈）。 */
    const uint32_t diff = now - *cnt_last;
    *cnt_last = now;

    return (float)diff / (float)SystemCoreClock;
}

float DWT_GetTimeline_ms(void)
{
    return (float)((double)DWT_GetTimeline_us() * 0.001);
}

uint64_t DWT_GetTimeline_us(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!dwt_ready)
        DWT_Init();
    const uint32_t now = DWT->CYCCNT;
    cyccnt_total += (uint32_t)(now - cyccnt_last);
    cyccnt_last = now;
    const uint64_t total_cycles = cyccnt_total;
    __set_PRIMASK(primask);

    const uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    if (cycles_per_us == 0U) return 0ULL;
    return total_cycles / (uint64_t)cycles_per_us;
}

void DWT_Delay(float seconds)
{
    if (!(seconds > 0.0f))
        return;
    if (!dwt_ready)
        DWT_Init();

    const uint32_t start = DWT->CYCCNT;
    const uint32_t ticks = (uint32_t)(seconds * (float)SystemCoreClock);
    while ((uint32_t)(DWT->CYCCNT - start) < ticks) {
    }
}
/*------------------------------ End of File ------------------------------*/
