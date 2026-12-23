/* 独立测试文件：底盘功率模型与功率限幅单元验证（可随时从 tests/control 回收）。
 * 验证：
 *   1. M3508 10 A (8192) 输出轴转矩为 3.00 N·m（确保未重复乘 19.2 减速比）；
 *   2. 额定 10 A / 9000 rpm 单电机预测功率在合理范围 [150, 175] W；
 *   3. 四轮轻载巡航（2000 / 1000 rpm）总功率 < 30 W，80 W 上限下不触发限幅；
 *   4. 四轮重载加速（12000 / 4000 rpm）超 80 W 时触发限幅、保持各轮符号且压回 <= 80.5 W；
 *   5. 非法 power_limit_w (NAN) 被安全拦截（feasible == 0）。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "power.h"

int main(void)
{
    PowerControllerConfig cfg;
    PowerControllerConfigDefault(&cfg);

    /* 1. 10 A 对应 8192/16384，M3508 输出轴转矩应为 0.30 * 10 = 3.00 N·m */
    const float torque_10a = PowerCurrentCommandToTorque(&cfg, 8192);
    assert(fabsf(torque_10a - 3.0f) < 0.01f);

    /* 2. 10 A / 9000 rpm（输出轴约 468.75 rpm = 49.09 rad/s）单电机总功率约 160 W */
    const float single_p = PowerComputeSingleMotor(&cfg, 8192, 9000.0f);
    assert(single_p >= 150.0f && single_p <= 175.0f);

    /* 3. 四轮轻载巡航：2000 raw (2.44 A) @ 1000 rpm，总功率应远低于 80 W */
    PowerControllerInput light = {
        .target_rpm = {1050.0f, 1050.0f, -1050.0f, -1050.0f},
        .speed_rpm = {1000.0f, 1000.0f, -1000.0f, -1000.0f},
        .current_command = {2000, 2000, -2000, -2000},
    };
    PowerControllerOutput out;
    cfg.power_limit_w = 80.0f;
    PowerControllerApply(&cfg, &light, NULL, NULL, &out);
    assert(out.power_before_w < 30.0f);
    assert(out.limited == 0U && out.feasible == 1U);
    for (size_t i = 0; i < POWER_MOTOR_COUNT; ++i)
        assert(out.current_command[i] == light.current_command[i]);

    /* 4. 四轮重载加速：12000 raw @ 4000 rpm，超 80 W 时应限幅压回 <= 80.5 W 且保持方向 */
    PowerControllerInput heavy = {
        .target_rpm = {6000.0f, 6000.0f, -6000.0f, -6000.0f},
        .speed_rpm = {4000.0f, 4000.0f, -4000.0f, -4000.0f},
        .current_command = {12000, 12000, -12000, -12000},
    };
    PowerControllerApply(&cfg, &heavy, NULL, NULL, &out);
    assert(out.power_before_w > 80.0f);
    assert(out.limited == 1U && out.feasible == 1U);
    assert(isfinite(out.power_after_w) && out.power_after_w <= 80.5f);
    assert(out.current_command[0] > 0 && out.current_command[0] < heavy.current_command[0]);
    assert(out.current_command[1] > 0 && out.current_command[1] < heavy.current_command[1]);
    assert(out.current_command[2] < 0 && out.current_command[2] > heavy.current_command[2]);
    assert(out.current_command[3] < 0 && out.current_command[3] > heavy.current_command[3]);
    const float heavy_before = out.power_before_w;
    const float heavy_after = out.power_after_w;

    /* 5. 非法功率上限拦截 */
    cfg.power_limit_w = NAN;
    PowerControllerApply(&cfg, &light, NULL, NULL, &out);
    assert(out.feasible == 0U);

    printf("PASS chassis power limit: tau10A=%.3f N.m, P10A=%.1f W, P_light=%.1f W, P_heavy=%.1f->%.1f W\n",
           torque_10a, single_p, PowerComputeTotal(&cfg, light.current_command, light.speed_rpm),
           heavy_before, heavy_after);
    return 0;
}
