/* 独立测试文件：连发停火补齐当前弹槽边界计算单元测试。 */
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#define TEST_PI 3.14159265358979323846f

static bool NearF(float a, float b)
{
    return fabsf(a - b) < 1e-4f;
}

static float ComputeFinishSlotDelta(float signed_total_angle_rad,
                                    float signed_advanced_rad,
                                    unsigned bullet_num,
                                    float external_ratio, float deadband_rad,
                                    float tolerance_rad)
{
    if (!isfinite(signed_total_angle_rad) || !isfinite(signed_advanced_rad) ||
        bullet_num == 0U ||
        !isfinite(external_ratio) || external_ratio <= 0.0f ||
        !isfinite(deadband_rad) || deadband_rad < 0.0f ||
        !isfinite(tolerance_rad) || tolerance_rad < 0.0f) {
        return 0.0f;
    }
    const float step = 2.0f * TEST_PI / ((float)bullet_num * external_ratio);
    if (!isfinite(step) || step <= tolerance_rad) return 0.0f;

    const float advanced = signed_advanced_rad > 0.0f ? signed_advanced_rad : 0.0f;
    if (advanced < step - tolerance_rad) {
        return step - advanced;
    }

    float rem = fmodf(signed_total_angle_rad, step);
    if (rem < 0.0f) rem += step;
    if (rem <= deadband_rad) return 0.0f;

    const float delta = step - rem;
    if (delta <= tolerance_rad) return 0.0f;
    return delta;
}

int main(void)
{
    const float deg = TEST_PI / 180.0f;
    const float step = 36.0f * deg; /* 10 槽拨弹盘，每格 36° */
    const float deadband = 5.0f * deg;
    const float tol = 0.01f;

    /* 1. 短开火窗口（AIM->FIRE->AIM）：只转了 0° 或 2°（不足 1 格），保底补齐送出 1 颗完整弹 */
    assert(NearF(ComputeFinishSlotDelta(20.0f * step + 0.0f * deg, 0.0f * deg, 10U, 1.0f, deadband, tol), 36.0f * deg));
    assert(NearF(ComputeFinishSlotDelta(20.0f * step + 2.0f * deg, 2.0f * deg, 10U, 1.0f, deadband, tol), 34.0f * deg));
    assert(NearF(ComputeFinishSlotDelta(20.0f * step + 20.0f * deg, 20.0f * deg, 10U, 1.0f, deadband, tol), 16.0f * deg));

    /* 2. 已完整发出 >=1 颗后，刚过槽位 2°（<= 5° 死区）：不再多打下一颗，返回 0 */
    assert(NearF(ComputeFinishSlotDelta(23.0f * step + 2.0f * deg, 3.0f * step + 2.0f * deg, 10U, 1.0f, deadband, tol), 0.0f));

    /* 3. 已发出 >=1 颗后走到半槽 20°：补齐剩余 16° 送完当前弹 */
    assert(NearF(ComputeFinishSlotDelta(23.0f * step + 20.0f * deg, 3.0f * step + 20.0f * deg, 10U, 1.0f, deadband, tol), 16.0f * deg));

    /* 4. 已发出 >=1 颗且距下一槽位 0.2°（<= tolerance）：无需补转，返回 0 */
    assert(NearF(ComputeFinishSlotDelta(23.0f * step + 35.8f * deg, 3.0f * step + 35.8f * deg, 10U, 1.0f, deadband, tol), 0.0f));

    /* 5. 非法输入（NaN / bullet_num=0）：安全返回 0 */
    assert(NearF(ComputeFinishSlotDelta(NAN, 0.0f, 10U, 1.0f, deadband, tol), 0.0f));
    assert(NearF(ComputeFinishSlotDelta(1.0f, 0.0f, 0U, 1.0f, deadband, tol), 0.0f));

    printf("PASS shoot finish-slot delta tests\n");
    return 0;
}
