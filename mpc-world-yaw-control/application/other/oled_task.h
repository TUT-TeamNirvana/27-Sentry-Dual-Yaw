/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       oled_task.c/h
  * @brief      OLED show error value.oled屏幕显示错误码
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Nov-11-2019     RM              1. done
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */
#ifndef OLED_TASK_H
#define OLED_TASK_H

#include <stdbool.h>
#include <stdint.h>

#define OLED_TEST_IDLE_END_MS 15000U  // 连续停火 15s 判定本轮测试结束并锁存

typedef struct {
    bool active;              // 当前处于本轮测试统计中
    bool shot_seen;           // 本轮期间是否真正发生过发射
    bool has_completed;       // 是否已有至少一次完成的测试记录
    bool prev_vision_takeover;// 上一拍视觉接管状态（用于检测上升沿）
    bool prev_firing_active;  // 上一拍拨弹发弹状态（用于检测开火上升沿）
    uint32_t takeover_ms;     // 本轮测试起始时间戳 (ms)
    uint32_t last_fire_ms;    // 本轮最后一次发弹时刻 (ms)
    uint32_t last_duration_ms;// 最近一次完成的本轮耗时 (ms)
    float start_bullets;      // 本轮测试起始累计发弹量基准
    float last_fire_bullets;  // 本轮最后一次发弹时的累计发弹量
    float last_bullets;       // 最近一次完成的本轮发弹量
} OledVisionShootTimer_t;

void OledVisionShootTimerReset(OledVisionShootTimer_t *timer);
void OledVisionShootTimerStep(
    OledVisionShootTimer_t *timer,
    uint32_t now_ms,
    bool vision_takeover,
    bool firing_active,
    float total_bullets);
uint32_t OledVisionShootTimerDisplayMs(
    const OledVisionShootTimer_t *timer,
    uint32_t now_ms);
float OledVisionShootTimerDisplayBullets(
    const OledVisionShootTimer_t *timer,
    float total_bullets);

/**
  * @brief          oled任务
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
extern void oled_task(void const * argument);

#endif
