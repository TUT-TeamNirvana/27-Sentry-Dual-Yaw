#ifndef FF_VEL_SIGN_TEST_H
#define FF_VEL_SIGN_TEST_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 上板速度前馈符号实车测试（独立文件，不改主干控制律）。
 *
 * 用法：
 *   1. FF_VEL_SIGN_TEST_ENABLE=1，FF_ACC_SIGN_TEST_ENABLE=0；
 *   2. 编译烧录 Gimbal-Vision-Debug；
 *   3. home=READY 后：左上 + 右下进入；
 *   4. 右摇杆上下 = pitch rate_cmd（与视觉 +pitch_vel→WorldPitch rate_cmd 同入口）；
 *      右摇杆左右 = yaw ω_cmd（与视觉 +yaw_vel 进世界角速度同号约定）；
 *   5. RTT [ff-vel]：SAME=跟指令同号，OPP=反了；
 *   6. 测完改回 0。
 */
#ifndef FF_VEL_SIGN_TEST_ENABLE
#define FF_VEL_SIGN_TEST_ENABLE 0
#endif

#define FF_VEL_SIGN_TEST_PITCH_RATE (1.50f) /* rad/s，IMU 系 rate_cmd */
#define FF_VEL_SIGN_TEST_YAW_RATE (1.50f)   /* rad/s，世界 yaw 角速度指令 */
#define FF_VEL_SIGN_TEST_YAW_RATE_KP (8000.0f)
#define FF_VEL_SIGN_TEST_STICK_GATE (0.25f)
#define FF_VEL_SIGN_TEST_LOG_MS 100U

bool FfVelSignTestControlStep(int16_t *yaw_slot_out);

#endif /* FF_VEL_SIGN_TEST_H */
