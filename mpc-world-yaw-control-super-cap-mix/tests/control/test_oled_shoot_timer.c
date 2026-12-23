/* 独立测试文件：OLED 本轮发弹量与耗时（15s 静默收尾）单元测试。
 * 验证：
 *   1. 初始状态显示 0ms / 0.0 颗；
 *   2. 一轮 5s 测试内出现多次短停/重瞄/续打，中途绝不清零，持续累计整段发弹量与耗时；
 *   3. 停火后 15s 静默窗口内显示固定在“起始→最后一发”耗时（不把静默等待算进去）；
 *   4. 连续停火满 15s 后锁存结果，视觉无开火退出不覆盖上次结果；
 *   5. 隔 2~3 分钟后进行第二次测试，自动归零重新统计。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "oled_task.h"

static bool NearF(float a, float b)
{
    return fabsf(a - b) < 1e-3f;
}

int main(void)
{
    OledVisionShootTimer_t timer;
    OledVisionShootTimerReset(&timer);

    /* 1. 初始状态 */
    assert(OledVisionShootTimerDisplayMs(&timer, 100U) == 0U);
    assert(NearF(OledVisionShootTimerDisplayBullets(&timer, 5.0f), 0.0f));
    assert(!timer.active && !timer.has_completed);

    /* 2. 第一轮测试 @1000ms 启动，5s 内分两段共打 20 颗弹，中间短停 600ms */
    OledVisionShootTimerStep(&timer, 1000U, true, false, 5.0f);
    assert(timer.active && !timer.shot_seen);
    assert(OledVisionShootTimerDisplayMs(&timer, 1200U) == 200U);

    /* 第一段开火 @1300ms..3000ms，打了 10 颗 */
    OledVisionShootTimerStep(&timer, 1300U, true, true, 6.0f);
    OledVisionShootTimerStep(&timer, 3000U, true, true, 15.0f);
    assert(OledVisionShootTimerDisplayMs(&timer, 3000U) == 2000U);
    assert(NearF(OledVisionShootTimerDisplayBullets(&timer, 15.0f), 10.0f));

    /* 中途短停 600ms（<15s）：绝不清零，且停火瞬间显示维持 2000ms */
    OledVisionShootTimerStep(&timer, 3100U, false, false, 15.0f);
    assert(timer.active && timer.shot_seen);
    assert(OledVisionShootTimerDisplayMs(&timer, 3500U) == 2000U);
    assert(NearF(OledVisionShootTimerDisplayBullets(&timer, 15.0f), 10.0f));

    /* 续打第二段 @3600ms..6000ms，再打 10 颗（累计 20 颗，总耗时 5000ms） */
    OledVisionShootTimerStep(&timer, 3600U, true, true, 16.0f);
    OledVisionShootTimerStep(&timer, 6000U, true, true, 25.0f);
    assert(OledVisionShootTimerDisplayMs(&timer, 6000U) == 5000U);
    assert(NearF(OledVisionShootTimerDisplayBullets(&timer, 25.0f), 20.0f));

    /* 3. 停火后 15s 静默窗口内（6000ms..20999ms）：仍显示 5000ms / 20.0 颗，不累加等待时间 */
    OledVisionShootTimerStep(&timer, 6100U, false, false, 25.0f);
    assert(timer.active);
    assert(OledVisionShootTimerDisplayMs(&timer, 15000U) == 5000U);
    assert(NearF(OledVisionShootTimerDisplayBullets(&timer, 25.0f), 20.0f));

    /* 4. 连续停火满 15s（6000 + 15000 = 21000ms）：正式锁存 5000ms / 20.0 颗 */
    OledVisionShootTimerStep(&timer, 21000U, false, false, 25.0f);
    assert(!timer.active && timer.has_completed);
    assert(OledVisionShootTimerDisplayMs(&timer, 100000U) == 5000U);
    assert(NearF(OledVisionShootTimerDisplayBullets(&timer, 25.0f), 20.0f));

    /* 视觉接管但未开火退出：不覆盖上次 5000ms / 20.0 颗 */
    OledVisionShootTimerStep(&timer, 120000U, true, false, 25.0f);
    assert(timer.active && !timer.shot_seen);
    OledVisionShootTimerStep(&timer, 120500U, false, false, 25.0f);
    assert(!timer.active);
    assert(OledVisionShootTimerDisplayMs(&timer, 121000U) == 5000U);
    assert(NearF(OledVisionShootTimerDisplayBullets(&timer, 25.0f), 20.0f));

    /* 5. 间隔 3 分钟后进行第二次测试（手动开火也支持）：自动归零并统计新结果 4200ms / 18.0 颗 */
    OledVisionShootTimerStep(&timer, 200000U, false, true, 25.0f);
    assert(timer.active && timer.shot_seen);
    assert(NearF(OledVisionShootTimerDisplayBullets(&timer, 25.0f), 0.0f));
    OledVisionShootTimerStep(&timer, 204200U, false, true, 43.0f);
    OledVisionShootTimerStep(&timer, 204300U, false, false, 43.0f);
    assert(OledVisionShootTimerDisplayMs(&timer, 210000U) == 4200U);
    assert(NearF(OledVisionShootTimerDisplayBullets(&timer, 43.0f), 18.0f));
    OledVisionShootTimerStep(&timer, 219200U, false, false, 43.0f);
    assert(!timer.active && timer.has_completed);
    assert(OledVisionShootTimerDisplayMs(&timer, 250000U) == 4200U);
    assert(NearF(OledVisionShootTimerDisplayBullets(&timer, 43.0f), 18.0f));

    printf("PASS OLED 15s idle-window shoot timer\n");
    return 0;
}
