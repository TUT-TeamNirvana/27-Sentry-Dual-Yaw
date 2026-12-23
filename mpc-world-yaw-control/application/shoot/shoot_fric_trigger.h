#ifndef SHOOT_FRIC_TRIGGER_H
#define SHOOT_FRIC_TRIGGER_H

#include "robot_param.h"

#if (SHOOT_TYPE == SHOOT_FRIC_TRIGGER)

#include <stdbool.h>
#include <stdint.h>

#include "motor.h"
#include "pid.h"
#include "remote_control.h"

typedef enum {
    LOAD_STOP = 0,
    LOAD_SINGLE,
    LOAD_CONTINUOUS,
    LOAD_REVERSE,
} LoadMode_e;

typedef enum {
    FRIC_NOT_READY = 0,
    FRIC_READY,
} FricState_e;

typedef enum {
    SHOOT_REQUEST_STOP = 0,
    SHOOT_REQUEST_SINGLE,
    SHOOT_REQUEST_CONTINUOUS,
} ShootRequest_e;

typedef enum {
    SHOOT_JAM_NORMAL = 0,
    SHOOT_JAM_BACKOFF,
    SHOOT_JAM_SETTLING,
    SHOOT_JAM_FAULT,
} ShootJamState_e;

typedef enum {
    SHOOT_FAULT_NONE = 0,
    SHOOT_FAULT_RETRY_LIMIT,
    SHOOT_FAULT_BACKOFF_TIMEOUT,
} ShootFault_e;

typedef struct {
    fp32 trigger_angle;
    fp32 trigger_total_angle;
    fp32 last_single_angle;
    fp32 trigger_bullets;
    fp32 trigger_speed;
    fp32 fric_speed_left;
    fp32 fric_speed_right;
} ShootFeedback_t;

typedef struct {
    fp32 trigger_angle;
    fp32 trigger_speed;
    fp32 fric_speed_left;
    fp32 fric_speed_right;
    fp32 bullet_frequency;
} ShootReference_t;

typedef struct {
    int16_t fric_current_left;
    int16_t fric_current_right;
    int16_t trigger_current;
} ShootOutput_t;

typedef struct {
    uint8_t bullet_num;
    fp32 trigger_external_ratio;
    fp32 trigger_motor_ratio;
    fp32 fric_ready_speed;
    fp32 single_tolerance;
} ShootConfig_t;

typedef struct {
    bool enabled;
    bool armed;
    bool fric_at_speed;
    bool heat_allowed;
    bool referee_online;
    bool referee_seen;
    bool single_active;
    bool finish_slot_active;
    bool mouse_left_last;
    bool trigger_ecd_initialized;
    bool trigger_was_offline;
    bool block_tracking;
    bool healthy_tracking;
    ShootRequest_e request;
    LoadMode_e mode;
    FricState_e fric_state;
    ShootJamState_e jam_state;
    ShootFault_e fault;
    uint8_t recovery_attempts;
    uint16_t mouse_hold_time;
    int16_t last_ecd;
    int16_t ecd_count;
    int64_t trigger_total_ecd;
    uint16_t heat_limit;
    uint16_t heat;
    uint32_t block_started_ms;
    uint32_t load_phase_started_ms;
    uint32_t finish_slot_started_ms;
    uint32_t jam_phase_started_ms;
    uint32_t healthy_started_ms;
    uint32_t jam_count;
    fp32 backoff_start_angle;
    fp32 backoff_target_angle;
    fp32 single_start_total_angle;
    fp32 continuous_start_total_angle;
    fp32 block_origin_angle;
    fp32 block_min_delta;
    fp32 block_max_delta;
    fp32 effective_trigger_speed;
} ShootRuntime_t;

typedef struct {
    const RC_ctrl_t *rc;
    ShootConfig_t config;
    ShootFeedback_t feedback;
    ShootReference_t reference;
    ShootOutput_t output;
    ShootRuntime_t runtime;

    Motor_s fric_motor[2];
    Motor_s trigger_motor;
    pid_type_def trigger_angle_pid;
    pid_type_def trigger_speed_pid;
    pid_type_def fric_pid[2];
} Shoot_s;

void ShootInit(void);
void ShootSetMode(void);
void ShootHandleException(void);
void ShootObserver(void);
void ShootReference(void);
void ShootConsole(void);
void ShootSendCmd(void);

/* 遥控器、自瞄和测试代码统一通过这些接口发出控制请求。 */
void ShootEnable(bool enable);
void ShootArm(bool arm);
void ShootSetFrequency(fp32 bullet_frequency);
void ShootRequestSingle(void);
void ShootRequestContinuous(bool enable);
void ShootStop(void);
const Shoot_s *ShootGetState(void);
/* 计算连发正常停止后补齐到下一个完整弹槽边界的剩余角度 (rad)；
 * 若本次开火窗口推进不足 1 格，则保底补齐至完整发出 1 颗弹；已发出 >=1 颗时按死区收尾。 */
fp32 ShootComputeFinishSlotDelta(fp32 signed_total_angle_rad,
                                 fp32 signed_advanced_rad,
                                 uint8_t bullet_num,
                                 fp32 external_ratio,
                                 fp32 deadband_rad,
                                 fp32 tolerance_rad);

#endif
#endif
