#ifndef __DEVELOP_TASK_H
#define __DEVELOP_TASK_H

/*
 * __DEVELOP=0时FreeRTOS不会创建develop_task，测试代码不会运行。
 * __DEVELOP=1时在这里选择唯一测试模式：
 *   DEVELOP_TEST_NONE / DEVELOP_TEST_SUPCAP / DEVELOP_TEST_MOTOR
 * 电机种类和目标值由move_test.h中的MOTOR_TEST_MODE及相关宏选择；
 * DEVELOP_TEST_MOTOR只负责遥控/强制使能授权，CAN控制仍由底盘任务发送。
 */
#define DEVELOP_TEST_NONE   0U
#define DEVELOP_TEST_SUPCAP 1U
#define DEVELOP_TEST_MOTOR  2U

#ifndef DEVELOP_TEST_MODE
#define DEVELOP_TEST_MODE DEVELOP_TEST_NONE
#endif

/* 默认必须右拨杆上拨才使能；设为0后由FORCE_ENABLE编译宏决定。 */
#ifndef DEVELOP_TEST_USE_REMOTE_ENABLE
#define DEVELOP_TEST_USE_REMOTE_ENABLE 0U
#endif

#ifndef DEVELOP_TEST_FORCE_ENABLE
#define DEVELOP_TEST_FORCE_ENABLE 1U
#endif

extern void develop_task(void const * pvParameters);
#endif
