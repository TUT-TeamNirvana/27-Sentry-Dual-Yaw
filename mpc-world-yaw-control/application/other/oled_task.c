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
#include "oled_task.h"

#include <math.h>
#include <string.h>

#define OLED_SHOT_BULLET_THRESHOLD 0.5f

void OledVisionShootTimerReset(OledVisionShootTimer_t *timer)
{
    if (timer == NULL) return;
    memset(timer, 0, sizeof(*timer));
}

void OledVisionShootTimerStep(
    OledVisionShootTimer_t *timer,
    uint32_t now_ms,
    bool vision_takeover,
    bool firing_active,
    float total_bullets)
{
    if (timer == NULL) return;
    const float bullets = isfinite(total_bullets) ? total_bullets : 0.0f;

    /* 仅在当前未处于本轮统计时，视觉接管上升沿或开火上升沿启动新一轮测试；
     * 本轮测试期间中途停顿（未满 15s 静默）绝不清零，继续累计整段发弹量与耗时。 */
    const bool start_trigger =
        (vision_takeover && !timer->prev_vision_takeover) ||
        (firing_active && !timer->prev_firing_active);
    if (!timer->active && start_trigger) {
        timer->active = true;
        timer->shot_seen = firing_active;
        timer->takeover_ms = now_ms;
        timer->last_fire_ms = now_ms;
        timer->start_bullets = bullets;
        timer->last_fire_bullets = bullets;
    }

    if (timer->active) {
        const bool bullet_progressed =
            (bullets - timer->last_fire_bullets) >= OLED_SHOT_BULLET_THRESHOLD;
        if (firing_active ||
            (!timer->shot_seen && (bullets - timer->start_bullets) >= OLED_SHOT_BULLET_THRESHOLD) ||
            bullet_progressed) {
            timer->shot_seen = true;
            timer->last_fire_ms = now_ms;
            timer->last_fire_bullets = bullets;
        }

        if (timer->shot_seen && !firing_active &&
            (uint32_t)(now_ms - timer->last_fire_ms) >= OLED_TEST_IDLE_END_MS) {
            /* 连续停火满 15s：判定本轮测试结束，锁存“起始→最后一发结束”耗时与本轮总弹量。 */
            const float round_bullets = timer->last_fire_bullets - timer->start_bullets;
            timer->last_duration_ms = (uint32_t)(timer->last_fire_ms - timer->takeover_ms);
            timer->last_bullets = round_bullets > 0.0f ? round_bullets : 0.0f;
            timer->has_completed = true;
            timer->active = false;
        } else if (!vision_takeover && !firing_active && !timer->shot_seen) {
            /* 视觉接管退出但未发生发弹：结束计时，保留上次有效耗时与发弹量不被清零。 */
            timer->active = false;
        }
    }

    timer->prev_vision_takeover = vision_takeover;
    timer->prev_firing_active = firing_active;
}

uint32_t OledVisionShootTimerDisplayMs(
    const OledVisionShootTimer_t *timer,
    uint32_t now_ms)
{
    if (timer == NULL) return 0U;
    if (timer->active) {
        if (timer->shot_seen && !timer->prev_firing_active) {
            /* 停火等待 15s 收尾期间，固定显示到最后一发结束的耗时，不把静默等待算进去。 */
            return (uint32_t)(timer->last_fire_ms - timer->takeover_ms);
        }
        return (uint32_t)(now_ms - timer->takeover_ms);
    }
    if (timer->has_completed) return timer->last_duration_ms;
    return 0U;
}

float OledVisionShootTimerDisplayBullets(
    const OledVisionShootTimer_t *timer,
    float total_bullets)
{
    if (timer == NULL) return 0.0f;
    if (timer->active) {
        const float bullets = isfinite(total_bullets) ? total_bullets : 0.0f;
        const float delta = bullets - timer->start_bullets;
        return delta > 0.0f ? delta : 0.0f;
    }
    if (timer->has_completed) return timer->last_bullets;
    return 0.0f;
}

#ifndef OLED_TIMER_STANDALONE

#include "main.h"
#include "OLED.h"
#include "cmsis_os.h"
#include "detect_task.h"
#include "robot_param.h"
#if (SHOOT_TYPE == SHOOT_FRIC_TRIGGER)
#include "shoot_fric_trigger.h"
#endif
#if PC_LINK_ENABLE
#include "pc_usb_link.h"
#endif

#define OLED_CONTROL_TIME 10U
#define OLED_REFRESH_DIV  10U  // 10ms * 10 = 100ms (10Hz)

static OledVisionShootTimer_t oled_shoot_timer;

static long OledFloatToTenths(float value)
{
    if (!isfinite(value)) return 0L;
    float scaled = value * 10.0f;
    if (scaled > 99999.0f) scaled = 99999.0f;
    if (scaled < -99999.0f) scaled = -99999.0f;
    return (long)(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
}

static bool OledReadVisionTakeover(void)
{
#if PC_LINK_ENABLE
    PcUsbSnapshot vision = {0};
    PcUsbRead(&vision);
    return vision.command_valid &&
           (vision.command.mode == SP_VISION_AIM ||
            vision.command.mode == SP_VISION_AIM_FIRE);
#else
    return false;
#endif
}

static void OledReadShootTelemetry(float *total_bullets, bool *firing_active)
{
    *total_bullets = 0.0f;
    *firing_active = false;
#if (SHOOT_TYPE == SHOOT_FRIC_TRIGGER)
    const Shoot_s *shoot = ShootGetState();
    if (shoot != NULL) {
        const bool jam_recovering =
            shoot->runtime.request != SHOOT_REQUEST_STOP &&
            (shoot->runtime.jam_state == SHOOT_JAM_BACKOFF ||
             shoot->runtime.jam_state == SHOOT_JAM_SETTLING);
        *total_bullets = shoot->feedback.trigger_bullets;
        *firing_active = shoot->runtime.enabled && shoot->runtime.armed &&
            (shoot->runtime.mode == LOAD_SINGLE ||
             shoot->runtime.mode == LOAD_CONTINUOUS ||
             jam_recovering);
    }
#endif
}

static const char *OledStateText(
    const OledVisionShootTimer_t *timer,
    bool vision_takeover,
    bool firing_active)
{
    if (firing_active) return "FIRE";
    if (vision_takeover) return "AIM ";
    if (timer != NULL && timer->active && timer->shot_seen) return "HOLD";
    if (timer != NULL && timer->has_completed) return "DONE";
    return "IDLE";
}

/**
  * @brief          oled任务：10Hz 刷新发弹量与“视觉接管→发射完毕”耗时
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
void oled_task(void const * argument)
{
    uint8_t last_oled_error = 1U;
    uint8_t refresh_tick = 0U;

    (void)argument;
    OledVisionShootTimerReset(&oled_shoot_timer);
    osDelay(500);
    OLED_init();

    while (1)
    {
        const uint32_t now_ms = HAL_GetTick();
        const bool vision_takeover = OledReadVisionTakeover();
        float total_bullets = 0.0f;
        bool firing_active = false;
        OledReadShootTelemetry(&total_bullets, &firing_active);

        /* 100Hz 步进计时器，保证 10ms 级时间分辨率。 */
        OledVisionShootTimerStep(
            &oled_shoot_timer, now_ms, vision_takeover, firing_active, total_bullets);

        if (OLED_check_ack()) {
            detect_hook(OLED_TOE);
        }

        const uint8_t now_oled_error = toe_is_error(OLED_TOE);
        if (last_oled_error == 1U && now_oled_error == 0U) {
            OLED_init();
        }

        if (now_oled_error == 0U) {
            refresh_tick++;
            if (refresh_tick >= OLED_REFRESH_DIV) {
                refresh_tick = 0U;
                const float display_bullets =
                    OledVisionShootTimerDisplayBullets(&oled_shoot_timer, total_bullets);
                const long bul10 = OledFloatToTenths(display_bullets);
                const long bul_abs = bul10 < 0L ? -bul10 : bul10;
                const char *sign = bul10 < 0L ? "-" : "";
                const uint32_t time_ms = OledVisionShootTimerDisplayMs(&oled_shoot_timer, now_ms);
                const uint32_t time_cs = (time_ms + 5U) / 10U;  // 四舍五入到 0.01s
                const char *state_str = OledStateText(&oled_shoot_timer, vision_takeover, firing_active);

                OLED_operate_gram(PEN_CLEAR);
                /* 6x12 字体，每行最多 21 字符，避免超出 OLED_printf 内部 22 字节缓冲。 */
                OLED_printf(0, 2,  "BUL:%s%ld.%01ld", sign, bul_abs / 10L, bul_abs % 10L);
                OLED_printf(0, 22, "TIME:%lu.%02lus",
                            (unsigned long)(time_cs / 100U),
                            (unsigned long)(time_cs % 100U));
                OLED_printf(0, 42, "ST:%s", state_str);
                OLED_refresh_gram();
            }
        }

        last_oled_error = now_oled_error;
        osDelay(OLED_CONTROL_TIME);
    }
}

#endif  // OLED_TIMER_STANDALONE

