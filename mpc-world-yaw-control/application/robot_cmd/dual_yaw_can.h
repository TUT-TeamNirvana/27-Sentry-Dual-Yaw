#ifndef DUAL_YAW_CAN_H
#define DUAL_YAW_CAN_H

#include "board_config.h"
#include <stdbool.h>
#include <stdint.h>

/*=============================================================================
 * 1. 11-bit Standard ID 编码规则：
 *    StdId = 0x400 | (type << 6) | (target_id << 3) | index
 *    - type = 4 (DUAL_YAW_STATE_TYPE):   下板 -> 上板 (index = 0..7)
 *    - type = 5 (DUAL_YAW_COMMAND_TYPE): 上板 -> 下板 (index = 0..7)
 *
 * 2. 单帧格式约定 (DLC = 8)：
 *    - Byte 0..5: 物理量使用 PutScaled(data + offset, val, scale) 存为小端 int16_t
 *    - Byte 6:    valid 标志位 / 协议版本位 (DUAL_YAW_WIRE_V2) / 状态枚举
 *    - Byte 7:    自增序号 seq (复用 SequenceFresh 防丢包与防重放)
 *============================================================================*/
#define DUAL_YAW_STATE_TYPE             4U
#define DUAL_YAW_COMMAND_TYPE           5U

/* 下板 -> 上板 (DUAL_YAW_STATE_TYPE = 4) 帧索引定义 (0..7) */
#define DUAL_YAW_STATE_IDX_STATUS       0U  /* 下板控制状态与标志位 (10 ms) */
#define DUAL_YAW_STATE_IDX_BIG_YAW_FDB  1U  /* 下板大 Yaw 姿态反馈 (10 ms) */
#define DUAL_YAW_STATE_IDX_REFEREE      2U  /* 裁判系统枪口热量与弹速反馈 (20 ms，错峰发送) */
#define DUAL_YAW_STATE_IDX_READINESS    3U  /* 底盘初始化与传感器就绪标志 (20 ms，错峰发送) */

/* 上板 -> 下板 (DUAL_YAW_COMMAND_TYPE = 5) 帧索引定义 (0..7) */
#define DUAL_YAW_CMD_IDX_NAVIGATION     0U  /* 底盘系平移/旋转速度目标 (10 ms) */
#define DUAL_YAW_CMD_IDX_BIG_YAW        1U  /* 大 Yaw 航向角目标指令 (10 ms) */
#define DUAL_YAW_CMD_IDX_UPPER_STATE    2U  /* 上板发射机构与自瞄状态同步 (20 ms，错峰发送) */

/* 分频调度周期与相位偏移（单位 ms，配合 2ms 任务节拍错开 CAN2 3 个硬件邮箱）：
 * - 高频运动控制帧 (index 0, 1): 10 ms 周期，相位 0 ms（同 tick 最多发 2 帧）
 * - 低频扩展状态帧 (index 2):    20 ms 周期，相位 4 ms（与高频帧严格错开）
 * - 上板遥控器转发帧 (RC 0, 1):  16 ms 周期，相位 2 ms（若遇同 tick 已发帧则顺延下一 tick） */
#define DUAL_YAW_PERIOD_MS              10U
#define DUAL_YAW_RATE_PERIOD_MS         2U   /* 下板底盘角速度高频上报周期 2ms (500Hz) */
#define DUAL_YAW_FAST_PERIOD_MS         10U
#define DUAL_YAW_SLOW_PERIOD_MS         20U
#define DUAL_YAW_FAST_PHASE_MS          0U
#define DUAL_YAW_SLOW_PHASE_MS          4U
#define DUAL_YAW_READINESS_PHASE_MS     6U
#define DUAL_YAW_RC_PHASE_MS            2U

/* 单次 2ms 调度周期内允许塞入 CAN2 发送邮箱的最大帧数（STM32 CAN 仅 3 个发送邮箱） */
#define DUAL_YAW_MAX_TX_PER_STEP        2U

/* 板间帧有效期（250 ms 超时保护） */
#define DUAL_YAW_TIMEOUT_MS             250U

/* 定点数压缩比例因子 */
#define DUAL_YAW_ANGLE_SCALE            10000.0f
#define DUAL_YAW_SPEED_SCALE            1000.0f
#define DUAL_YAW_RATE_SCALE             1000.0f
#define DUAL_YAW_HEAT_SCALE             1.0f
#define DUAL_YAW_BULLET_SPEED_SCALE     100.0f
#define DUAL_YAW_WIRE_V2                0x80U

enum {
    BOARD_RC_ONLINE = 1U << 0,
    BOARD_CHASSIS_ARMED = 1U << 1,
    BOARD_REFEREE_ONLINE = 1U << 2,
    BOARD_GIMBAL_POWER_ALLOWED = 1U << 3,
    BOARD_CHASSIS_INITIALIZED = 1U << 4
};
/* BOARD_MODE_RESERVED 为已删除的底盘跟随模式占位，保留线上取值以免改动协议编号。 */
enum { BOARD_MODE_DISABLED, BOARD_MODE_NORMAL, BOARD_MODE_RESERVED, BOARD_MODE_SPIN };
enum {
    BIG_YAW_FEEDBACK_VALID = 1U << 0, /* 帧有效（现为下板底盘角速度遥测） */
    BIG_YAW_MOTOR_ONLINE = 1U << 1,   /* 历史：下板大Yaw电机在线；电机迁上板后可不再置位 */
    BIG_YAW_READY = 1U << 2,
    BIG_YAW_RATE_VALID = 1U << 3,
    BIG_YAW_RATE_DEGRADED = 1U << 4,
    BIG_YAW_RATE_DISAGREE = 1U << 5
};
enum { BIG_YAW_REQUEST_HOLD, BIG_YAW_REQUEST_AIM, BIG_YAW_REQUEST_SCAN };

/* 上板状态同步帧 (index = 2) 标志位 */
enum {
    UPPER_STATE_VALID       = 1U << 0,
    UPPER_SHOOT_ENABLED     = 1U << 1,
    UPPER_FRIC_READY        = 1U << 2,
    UPPER_AUTO_AIM_ACTIVE   = 1U << 3,
    UPPER_PITCH_ONLINE      = 1U << 4
};

/*-------------------- 下板 -> 上板 (type = 4) 快照结构体 --------------------*/

/* index = 0: 下板控制状态 */
typedef struct {
    int16_t pitch_channel;
    uint8_t flags;
    uint8_t mode;
    uint8_t seq;
    uint32_t received_ms;
} BoardControlStatus_t;

/* index = 1: 下板大 Yaw 反馈 */
typedef struct {
    float chassis_rate_rad_s;
    float relative_angle_rad;
    float platform_rate_rad_s;
    uint8_t flags;
    uint8_t seq;
    uint32_t sample_ms;
} BigYawFeedback_t;

/* index = 2: 下板裁判系统热量与弹速快照（20 ms 低频错峰帧） */
typedef struct {
    float shooter_heat;
    float shooter_heat_limit;
    float bullet_speed_m_s;
    uint8_t team_color; /* 0: 红, 1: 蓝, 2: 未知 */
    bool valid;
    uint8_t seq;
    uint32_t received_ms;
} BoardRefereeState_t;

/* index = 3: 底盘就绪标志（下板 -> 上板，20 ms 错峰帧）。
 * 底盘 initialized 在首条指令后即置位，不代表传感器就绪，故单独携带电机与 IMU 状态。 */
enum {
    CHASSIS_READY_INITIALIZED = 1U << 0,
    CHASSIS_READY_MOTORS_ONLINE = 1U << 1,
    CHASSIS_READY_IMU = 1U << 2
};
typedef struct {
    uint8_t flags;
    uint8_t seq;
    uint32_t received_ms;
} BoardChassisReadiness_t;

/*-------------------- 上板 -> 下板 (type = 5) 快照结构体 --------------------*/

/* index = 0: 底盘导航速度指令 */
typedef struct {
    float vx_m_s;
    float vy_m_s;
    float wz_rad_s;
    uint8_t mode;
    bool valid;
    uint8_t seq;
    uint32_t received_ms;
} BoardNavigation_t;

/* index = 1: 大 Yaw 相对编码器角目标与速度前馈指令 */
typedef struct {
    float relative_target_rad;
    float rate_ff_rad_s;
    uint8_t request;
    bool valid;
    uint8_t seq;
    uint32_t received_ms;
} BigYawCommand_t;

/* index = 2: 上板发射与云台状态同步指令（20 ms 低频错峰帧） */
typedef struct {
    float small_yaw_angle_rad;
    float pitch_angle_rad;
    float bullet_freq_hz;
    uint8_t flags;
    bool valid;
    uint8_t seq;
    uint32_t received_ms;
} BoardUpperState_t;

typedef struct {
    uint32_t accepted; /* Queued in hardware; peer reception is checked separately. */
    uint32_t busy;
    uint32_t errors;
} BoardLinkTxDiagnostics_t;
void BoardLinkReadTxDiagnostics(BoardLinkTxDiagnostics_t *out);

/*-------------------- 1. Pack / Unpack (8字节单帧定点编解码) --------------------*/
bool BoardLinkPackStatus(const BoardControlStatus_t *value, uint8_t data[8]);
bool BoardLinkPackFeedback(const BigYawFeedback_t *value, uint8_t data[8]);
bool BoardLinkPackRefereeState(const BoardRefereeState_t *value, uint8_t data[8]);
bool BoardLinkPackChassisReadiness(const BoardChassisReadiness_t *value, uint8_t data[8]);
bool BoardLinkUnpackChassisReadiness(const uint8_t data[8], BoardChassisReadiness_t *value);
bool BoardLinkPackNavigation(const BoardNavigation_t *value, uint8_t data[8]);
bool BoardLinkPackYawCommand(const BigYawCommand_t *value, uint8_t data[8]);
bool BoardLinkPackUpperState(const BoardUpperState_t *value, uint8_t data[8]);

bool BoardLinkUnpackStatus(const uint8_t data[8], BoardControlStatus_t *value);
bool BoardLinkUnpackFeedback(const uint8_t data[8], BigYawFeedback_t *value);
bool BoardLinkUnpackRefereeState(const uint8_t data[8], BoardRefereeState_t *value);
bool BoardLinkUnpackNavigation(const uint8_t data[8], BoardNavigation_t *value);
bool BoardLinkUnpackYawCommand(const uint8_t data[8], BigYawCommand_t *value);
bool BoardLinkUnpackUpperState(const uint8_t data[8], BoardUpperState_t *value);

/*-------------------- 2. Publish (控制任务只写内存快照，不触碰CAN2) ------------*/
void BoardLinkPublishStatus(const BoardControlStatus_t *value);
void BoardLinkPublishBigYawFeedback(const BigYawFeedback_t *value);
void BoardLinkPublishRefereeState(const BoardRefereeState_t *value);
void BoardLinkPublishChassisReadiness(const BoardChassisReadiness_t *value);
void BoardLinkPublishNavigation(const BoardNavigation_t *value);
void BoardLinkPublishBigYawCommand(const BigYawCommand_t *value);
void BoardLinkPublishUpperState(const BoardUpperState_t *value);

/*-------------------- 3. SendLoop & HandleRx (唯一发送调度与中断接收) ----------*/
/* 返回本轮实际写入 CAN2 发送邮箱的帧数，供调用方做邮箱限流判断 */
uint8_t BoardLinkSendLoop(void);
bool BoardLinkHandleRx(uint16_t std_id, const uint8_t data[8]);

/*-------------------- 4. Get (消费者读取快照并执行超时校验) --------------------*/
bool BoardLinkGetStatus(BoardControlStatus_t *out);
bool BoardLinkGetBigYawFeedback(BigYawFeedback_t *out);
bool BoardLinkGetRefereeState(BoardRefereeState_t *out);
bool BoardLinkGetChassisReadiness(BoardChassisReadiness_t *out);
bool BoardLinkGetNavigation(BoardNavigation_t *out);
bool BoardLinkGetBigYawCommand(BigYawCommand_t *out);
bool BoardLinkGetUpperState(BoardUpperState_t *out);
bool BoardLinkPeerOnline(void);

#endif /* DUAL_YAW_CAN_H */
