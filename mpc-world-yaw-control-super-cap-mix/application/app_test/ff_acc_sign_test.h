#ifndef FF_ACC_SIGN_TEST_H
#define FF_ACC_SIGN_TEST_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 上板加速度前馈符号实车测试（独立于主干控制逻辑）。
 *
 * 用法：
 *   1. 本文件把 FF_ACC_SIGN_TEST_ENABLE 置 1；
 *   2. 编译并烧录 Gimbal-Vision-Debug；
 *   3. 等 home=READY 后：左拨杆上 + 右拨杆下 进入测试；
 *   4. 右摇杆上下 = pitch tff（与视觉 +pitch_acc→torque_ff 同入口）；
 *      右摇杆左右 = yaw iff（与视觉 +yaw_acc→voltage FF 同入口）；
 *   5. 看 RTT [ff-acc]：SAME=响应与指令同号，OPP=反了；
 *   6. 测完务必改回 0，恢复正常固件。
 */
#ifndef FF_ACC_SIGN_TEST_ENABLE
#define FF_ACC_SIGN_TEST_ENABLE 0 /* 测完保持 0；pitch tff 符号已合入 Lingzu IMU track */
#endif

#define FF_ACC_SIGN_TEST_PITCH_TFF_NM (0.80f)
#define FF_ACC_SIGN_TEST_YAW_IFF (1800.0f)
#define FF_ACC_SIGN_TEST_STICK_GATE (0.25f)
#define FF_ACC_SIGN_TEST_LOG_MS 100U

/**
 * @brief 若本周期接管 pitch/yaw 执行器则返回 true，并写出小 Yaw 槽电流。
 * @param yaw_slot_out 非空时写入已含 DOUBLE_YAW_SMALL_DIRECTION 的槽值
 */
bool FfAccSignTestControlStep(int16_t *yaw_slot_out);

#endif /* FF_ACC_SIGN_TEST_H */
