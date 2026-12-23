#ifndef STANDARDROBOTPP_MASTER_SHOOT_TEST_H
#define STANDARDROBOTPP_MASTER_SHOOT_TEST_H

/*
 * 摩擦轮与拨弹盘连续发射测试开关：
 * 1：忽略正常射击输入，持续启用摩擦轮，达到就绪转速后连续拨弹。
 * 0：恢复 shoot_fric_trigger.c 中的正常遥控器/上位机控制逻辑。
 *
 * 掉线、安全档和热量保护是否生效由 SHOOT_TEST_BYPASS_SAFETY 决定。
 */
#define SHOOT_FORCE_FRIC_TEST 0

/*
 * 临时旁路发射安全裁决，仅在 SHOOT_FORCE_FRIC_TEST=1 时生效。
 * 开启后不检查遥控器、安全档、热量及电机离线状态，上电即启动连续发射测试。
 */
#define SHOOT_TEST_BYPASS_SAFETY 0

#if SHOOT_FORCE_FRIC_TEST
void ShootTestApplyFrictionMode(void);
#endif

#endif  // STANDARDROBOTPP_MASTER_SHOOT_TEST_H
