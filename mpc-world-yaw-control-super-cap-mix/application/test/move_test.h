/**
 * @file move_test.h
 * @brief Motor bench tests integrated with the chassis task.
 *
 * Select exactly one test through MOTOR_TEST_MODE. The selected test starts
 * only when MoveTestRun() is called by the application.
 */
#ifndef MOVE_TEST_H
#define MOVE_TEST_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    DM_J4310_TX_NONE = 0U,
    DM_J4310_TX_SPEED = 1U,
    DM_J4310_TX_ENABLE = 2U,
    DM_J4310_TX_DISABLE = 3U,
} DMJ4310TxKind_e;

typedef struct {
    float feedback_speed_rad_s;
    float target_speed_rad_s;
    uint32_t speed_tx_count;
    uint32_t enable_tx_count;
    uint32_t disable_tx_count;
    uint32_t tx_fail_count;
    uint16_t tx_std_id;
    uint8_t tx_data[8];
    uint8_t tx_dlc;
    uint8_t tx_kind;
    uint8_t tx_status;
    uint8_t motor_state;
    bool motor_offline;
} DMJ4310NativeSpeedLog_t;

/* These are macros (rather than only enum members) because MOTOR_TEST_MODE is
 * evaluated by the preprocessor to compile out every unselected test path. */
#define MOTOR_TEST_NONE 0U                   /* 无测试：正常构建不启动任何电机 */
#define MOTOR_TEST_M3508_SPEED 1U            /* M3508 电机转速环测试 */
#define MOTOR_TEST_M2006_SPEED 2U            /* M2006 电机转速环测试 */
#define MOTOR_TEST_LINGZU_SPEED 3U           /* Lingzu 电机转速环测试 */
#define MOTOR_TEST_LINGZU_AND_M3508_SPEED 4U /* Lingzu + M3508 联动转速测试 */
#define MOTOR_TEST_DM_J8009P_SPEED 5U        /* DM J8009P 电机转速环测试 */
#define MOTOR_TEST_GM6020_SPEED 6U           /* GM6020 电机转速环测试 */
#define MOTOR_TEST_M2006_AND_M3508_SPEED 7 /* M2006(C610)+M3508(C620) 联动转速测试 */
#define MOTOR_TEST_M3508_ID1_TO_ID4_SPEED 8/* ID 1~4 M3508 同时转速环测试 */
#define MOTOR_TEST_LINGZU_MOTION_HOLD_ZERO 9 /* Lingzu 运控模式保持零位 */
#define MOTOR_TEST_GM6020_HOLD_ZERO 10       /* GM6020 串级位置环保持零位 */
#define MOTOR_TEST_DM_J4310_NATIVE_SPEED 11  /* DM-J4310 驱动器原生速度模式 */

#ifndef MOTOR_TEST_MODE
#define MOTOR_TEST_MODE MOTOR_TEST_NONE /* 正式工程：关闭全部台架测试 */
#endif

/* CAN 总线编号与电机 ID 配置；ID 从 1 开始，CAN 总线沿用框架的 1/2 约定。 */
#ifndef MOTOR_TEST_DJI_CAN
#define MOTOR_TEST_DJI_CAN 1U /* DJI 电机所在 CAN 总线 */
#endif
#ifndef MOTOR_TEST_DJI_ID
#define MOTOR_TEST_DJI_ID 1U /* DJI 电机 CAN ID */
#endif
#ifndef MOTOR_TEST_M2006_ID
#define MOTOR_TEST_M2006_ID 3U /* M2006 (C610 电调) 电机 CAN ID */
#endif
#ifndef MOTOR_TEST_M3508_ID
#define MOTOR_TEST_M3508_ID 4U /* M3508 (C620 电调) 电机 CAN ID */
#endif
#ifndef MOTOR_TEST_M2006_CAN
#define MOTOR_TEST_M2006_CAN 1U /* M2006 (C610 电调) 所在 CAN 总线 */
#endif
#ifndef MOTOR_TEST_M3508_CAN
#define MOTOR_TEST_M3508_CAN 1U /* M3508 (C620 电调) 所在 CAN 总线 */
#endif
#ifndef MOTOR_TEST_LINGZU_CAN
#define MOTOR_TEST_LINGZU_CAN 1U /* Lingzu 电机所在 CAN 总线 */
#endif
#ifndef MOTOR_TEST_LINGZU_ID
#define MOTOR_TEST_LINGZU_ID 4U /* Lingzu 电机 CAN ID */
#endif
#ifndef MOTOR_TEST_DM_CAN
#define MOTOR_TEST_DM_CAN 1U /* DM 电机所在 CAN 总线 */
#endif
#ifndef MOTOR_TEST_DM_ID
#define MOTOR_TEST_DM_ID 5U /* 上位机参数 ESC_ID=5 */
#endif
#ifndef MOTOR_TEST_DM_J4310_FEEDBACK_ID
/* 上位机参数 MST_ID=0，驱动器反馈帧标准 ID 为 0x000。 */
#define MOTOR_TEST_DM_J4310_FEEDBACK_ID 0x000U
#endif
#ifndef MOTOR_TEST_GM6020_CAN
#define MOTOR_TEST_GM6020_CAN 1U /* GM6020 电机所在 CAN 总线 */
#endif
#ifndef MOTOR_TEST_GM6020_ID
#define MOTOR_TEST_GM6020_ID 4U /* GM6020 电机 CAN ID */
#endif

#ifndef MOTOR_TEST_M3508_TARGET_RPM
#define MOTOR_TEST_M3508_TARGET_RPM 3000.0f /* M3508 目标转速 (RPM) */
#endif
#ifndef MOTOR_TEST_M2006_TARGET_RPM
#define MOTOR_TEST_M2006_TARGET_RPM 500.0f /* M2006 目标转速 (RPM) */
#endif
#ifndef MOTOR_TEST_LINGZU_TARGET_RPM
#define MOTOR_TEST_LINGZU_TARGET_RPM 30.0f /* Lingzu 目标转速 (RPM) */
#endif
#ifndef MOTOR_TEST_LINGZU_HOLD_KP
#define MOTOR_TEST_LINGZU_HOLD_KP 1.0f /* 运控模式零位保持刚度 */
#endif
#ifndef MOTOR_TEST_LINGZU_HOLD_KD
#define MOTOR_TEST_LINGZU_HOLD_KD 1.0f /* 运控模式零位保持阻尼 */
#endif
#ifndef MOTOR_TEST_DM_TARGET_RPM
#define MOTOR_TEST_DM_TARGET_RPM 100.0f /* DM J8009P 目标转速 (RPM) */
#endif
#ifndef MOTOR_TEST_DM_J4310_TARGET_RAD_S
#define MOTOR_TEST_DM_J4310_TARGET_RAD_S 2.0f /* J4310 原生速度目标 (rad/s) */
#endif
#ifndef MOTOR_TEST_DM_J4310_MAX_SPEED_RAD_S
#define MOTOR_TEST_DM_J4310_MAX_SPEED_RAD_S 30.0f /* 上位机参数 VMAX=30 rad/s */
#endif
#ifndef MOTOR_TEST_DM_J4310_REDUCTION_RATIO
#define MOTOR_TEST_DM_J4310_REDUCTION_RATIO 10.0f /* 上位机参数 Gr=10 */
#endif
#ifndef MOTOR_TEST_DM_J4310_VOFA_PERIOD_MS
#define MOTOR_TEST_DM_J4310_VOFA_PERIOD_MS 20U /* VOFA速度反馈周期，50 Hz */
#endif
#ifndef MOTOR_TEST_GM6020_TARGET_RPM
#define MOTOR_TEST_GM6020_TARGET_RPM 100.0f /* GM6020 目标转速 (RPM) */
#endif
#ifndef MOTOR_TEST_GM6020_POSITION_KP
#define MOTOR_TEST_GM6020_POSITION_KP 8.0f /* GM6020 位置外环比例系数 */
#endif
#ifndef MOTOR_TEST_GM6020_POSITION_KD
#define MOTOR_TEST_GM6020_POSITION_KD 0.05f /* GM6020 位置外环微分系数 */
#endif
#ifndef MOTOR_TEST_GM6020_HOLD_MAX_SPEED
#define MOTOR_TEST_GM6020_HOLD_MAX_SPEED 6.0f /* 位置外环最大目标速度 (rad/s) */
#endif

bool MoveTestIsEnabled(void);
void MoveTestSetEnabled(bool enabled);
void MoveTestRun(void);

/* Retained individual entries for debugger/manual use. Call every 2 ms. */
void M3508SpeedLoopTest(float target_speed_rpm);
void M3508Id1ToId4SpeedLoopTest(float target_speed_rpm);
void M2006SpeedLoopTest(float target_speed_rpm);
void M2006M3508SpeedLoopTest(float m2006_target_rpm, float m3508_target_rpm);
void LingzuSpeedLoopTest(float target_speed_rpm);
void LingzuMotionHoldZeroTest(bool enabled);
void LingzuM3508SpeedLoopTest(float target_speed_rpm);
void DMJ8009PSpeedLoopTest(float target_speed_rpm);
void DMJ4310NativeSpeedTest(float target_speed_rad_s, bool enabled);
bool DMJ4310NativeSpeedGetFeedback(float *speed_rad_s);
bool DMJ4310NativeSpeedReadLog(DMJ4310NativeSpeedLog_t *log);
void GM6020SpeedLoopTest(float target_speed_rpm);
void GM6020PositionHoldZeroTest(bool enabled);

#endif /* MOVE_TEST_H */
