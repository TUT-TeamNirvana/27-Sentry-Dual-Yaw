/**
 * @file double_yaw_control.c
 * @brief 双Yaw上下板控制器，按 ROBOT_BOARD_ROLE 分别编译。
 *
 * 上板直连GM6020小Yaw和遥控器，从CAN2接收下板大Yaw姿态，
 * 将整机航向目标分配给大小Yaw。协议与hua_gimbal的dual_yaw_task一致。
 */

#include "double_yaw_control.h"

#include "robot_param.h"

#if (GIMBAL_TYPE == GIMBAL_DOUBLE_YAW) && (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL)

#include <math.h>
#include <string.h>

#include "dual_yaw_can.h"
#include "CAN_cmd_damiao.h"
#include "CAN_cmd_dji.h"
#include "CAN_cmd_lingzu.h"
#include "CAN_receive.h"
#include "IMU.h"
#include "cmsis_os.h"
#include "gimbal.h"
#include "motor.h"
#include "pitch_test.h"
#include "ff_acc_sign_test.h"
#include "ff_vel_sign_test.h"
#if PC_LINK_ENABLE
#include "pc_usb_link.h"
#include "world_yaw_calibration.h"
#include <stdio.h>
#endif
#include "gimbal_yaw_double.h"
#include "pid.h"
#include "remote_control.h"
#include "bsp_can.h"
#include "bsp_log.h"

#define DOUBLE_YAW_PI 3.14159265358979323846f
#define DOUBLE_YAW_ECD_TO_RAD 0.000766990394f

/* 上板诊断日志：1 Hz 打印云台各子状态，用于上车前/上车后定位“为什么不动”。
 * 只读状态、不参与控制；上线稳定后把 DOUBLE_YAW_DIAG_LOG 置 0 即可全部消失。 */
#ifndef DOUBLE_YAW_DIAG_LOG
#define DOUBLE_YAW_DIAG_LOG 1
#endif

#if DOUBLE_YAW_DIAG_LOG
/* SEGGER_RTT_printf 不支持 %f，统一放大成整数打印。 */
#define DIAG_MRAD(v) ((long)((v) * 1000.0f))
#endif

enum {
    DOUBLE_YAW_BIG_VALID = 1U << 0,
    DOUBLE_YAW_BIG_ONLINE = 1U << 1,
    DOUBLE_YAW_BIG_READY = 1U << 2,
    DOUBLE_YAW_RATE_VALID = 1U << 3,
};

typedef enum {
    DOUBLE_YAW_HOME_WAIT,
    DOUBLE_YAW_HOME_CENTER,
    DOUBLE_YAW_HOME_READY,
    DOUBLE_YAW_HOME_ERROR,
} DoubleYawHomeState_e;

#if DOUBLE_YAW_DIAG_LOG
static const char *HomeStateName(DoubleYawHomeState_e s)
{
    switch (s) {
    case DOUBLE_YAW_HOME_WAIT:   return "WAIT";
    case DOUBLE_YAW_HOME_CENTER: return "CENTER";
    case DOUBLE_YAW_HOME_READY:  return "READY";
    case DOUBLE_YAW_HOME_ERROR:  return "ERROR";
    default:                     return "?";
    }
}
#endif

typedef struct {
    uint8_t flags;
    uint8_t mode;
    uint8_t seq;
    uint32_t received_ms;
    bool seen;
} DoubleYawBoardStatus_t;

typedef struct {
    float chassis_rate;
    float relative_angle;
    uint8_t flags;
    uint8_t seq;
    uint32_t received_ms;
    bool seen;
} DoubleYawBigFeedback_t;

typedef struct {
    Motor_s motor;
    pid_type_def angle_pid;
    pid_type_def speed_pid;
    RC_ctrl_t rc;
#if PC_LINK_ENABLE
    PcUsbSnapshot pc;
    IMUAttitude_t attitude;
    WorldYawPose world_pose;
    WorldYawState world;
    WorldYawOutput world_output;
    WorldPitchState world_pitch;
    WorldPitchOutput world_pitch_output;
    bool world_pose_valid;
    bool world_selected;
    bool world_alignment_valid;
    bool world_epoch_seen;
    uint32_t world_epoch;
    float manual_pitch_imu_ref;
    bool manual_pitch_imu_ref_valid;
    bool pitch_imu_cmd_active; /* this cycle: WorldPitch output drives Lingzu */
#endif

    float encoder_angle;
    float motor_speed;
    float imu_yaw_angle;
    float imu_yaw_rate;

    float manual_heading;
    float axis_target;
    float small_target;
    float speed_feedforward;   /* kv * yaw_vel，叠到速度环给定 */
    float current_feedforward; /* ka * yaw_acc，叠到电流指令 */
    float output;
    bool active;
    bool was_active;
    bool was_auto_target;


    DoubleYawHomeState_e home_state;
    uint32_t home_started_ms;
    uint32_t home_settled_ms;
    bool pitch_home_ready;          /* pitch IMU 已回到 FLU 水平并稳定 */
    uint32_t pitch_home_settled_ms;
    bool init_complete;             /* 全部电机/传感器/编码器初始化完成，才允许遥感输入 */
    uint8_t chassis_ready_flags;    /* 下板就绪标志（CHASSIS_READY_*），超时为 0 */
    bool peer_seen;
    bool peer_was_online;

    DoubleYawBoardStatus_t status;
    DoubleYawBigFeedback_t feedback;
    bool rc_online;
    bool timing_ok;
    float dt;
    uint32_t now;
    uint32_t last_update_ms;
    uint32_t elapsed_ms;      /* 本周期与上周期实际间隔，仅供诊断 */

    float big_target;
    float big_yaw_rate_ff;    /* 小 Yaw 期望角速度前馈 (rad/s) */
    float chassis_rate_ff;    /* 底盘实测 IMU 转速与角加速度超前反向补偿 (rad/s) */
    float prev_chassis_rate_rad_s;
    float chassis_accel_lpf_rad_s2;
    uint32_t prev_chassis_rate_ms;
    uint8_t prev_chassis_rate_seq;
    bool chassis_rate_diff_init;
    bool big_yaw_search_hold; /* true=Mode3 搜索锁角；false=按小 Yaw 编码器归中 */
    bool command_valid;
    BoardNavigation_t navigation;
    float spin_phase_rad;
    float spin_wz_output_rad_s;
    BoardNavigation_t held_nav;   /* 最近一次有效的小陀螺导航，用于对板链路瞬断时保持 */
    uint32_t held_nav_ms;
    bool held_nav_valid;
    bool spin_wave_active;
    bool spin_profile_engaged;
    float pitch_target_joint;
    float pitch_velocity_joint;
#if PC_LINK_ENABLE
    uint8_t last_visual_mode;
    float last_search_relative;
    bool search_latched;
    float search_world_goal;        /* Mode3 锁存的世界目标角（上板世界系，rad） */
    bool search_world_goal_valid;   /* 锁存时 world_pose 有效；无效则退回相对角锁存 */
    uint32_t search_settled_ms;     /* Mode3 到达目标且世界系降速后的持续稳定起始时间戳 */
    bool search_settle_timing;
    bool nv1_authorized;            /* NV1 导航控制权是否放行 */
    bool nv1_active;                /* 本周期 NV1 速度有效且通过变换 */
    float nv1_theta_rad;            /* 雷达随动的大 Yaw 相对底盘角 (rad) */
    float nv1_gimbal_vx;            /* NV1 原始云台水平系 vx (m/s) */
    float nv1_gimbal_vy;            /* NV1 原始云台水平系 vy (m/s) */
    float nv1_base_vx;              /* 一次变换后的车体系 vx_base (m/s) */
    float nv1_base_vy;              /* 一次变换后的车体系 vy_base (m/s) */
#endif
} DoubleYawControl_t;

typedef struct {
    float ff_lpf_rad_s;
    float last_rate_cmd_rad_s;
    bool follow_active;
    float rebound_guard_s;
} BigYawControllerState_t;

typedef struct {
    Motor_s motor;
    GimbalYawDoubleDebug_t debug;
    BigYawControllerState_t ctrl;
    bool encoder_seen;
    float previous_motor_position;
    uint32_t last_state_command_ms;
    uint32_t last_fault_clear_ms;
    uint32_t home_started_ms;
    uint32_t home_settled_ms;
    uint32_t last_raw_online_ms;
    bool ever_online;
    bool prev_motor_online;
} BigYawLocal_t;

static DoubleYawControl_t double_yaw;
static BigYawLocal_t big_yaw;

_Static_assert(BIG_YAW_ID >= 1U && BIG_YAW_ID <= DM_NUM,
               "Big yaw DM4310 ID is outside the receive cache");
_Static_assert(BIG_YAW_CAN == 1U || BIG_YAW_CAN == 2U,
               "Big yaw CAN must be 1 or 2");
_Static_assert(BIG_YAW_FEEDBACK_ID <= 0x7FFU,
               "Big yaw feedback ID must be an 11-bit standard CAN ID");
_Static_assert(BIG_YAW_DIRECTION == 1 || BIG_YAW_DIRECTION == -1,
               "Big yaw direction must be +1 or -1");
_Static_assert(BIG_YAW_SPEED_MAX_RAD_S <= BIG_YAW_DRIVER_VMAX_RAD_S,
               "Big yaw speed limit exceeds the configured DM4310 VMAX");
#if PC_LINK_ENABLE
static float Clamp(float value, float minimum, float maximum);
static char world_trace_buffer[4096];
static bool world_trace_ready;
static void PublishWorldTrace(bool tx_ok)
{
    if(!world_trace_ready)return;
    static uint32_t last_trace_ms;
    static bool trace_printed;
    if (trace_printed && (uint32_t)(double_yaw.now - last_trace_ms) < 10U) return;
    trace_printed = true;
    last_trace_ms = double_yaw.now;
    char row[512];
    const WorldYawOutput *o=&double_yaw.world_output;
    const WorldYawPose *p=&double_yaw.world_pose;
    /* Integer SI*1000 CSV, no printf-float dependency or blocking writes. */
#define TRACE_MILLI(x) ((long)(isfinite(x)?Clamp((x)*1000.0f,-2000000000.0f,2000000000.0f):0))
    const int n=snprintf(row,sizeof(row),
        "WY,%lu,%lu,%u,%u,%lu,%lu,%u,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
        (unsigned long)double_yaw.now,(unsigned long)double_yaw.attitude.sample_ms,
        (unsigned)double_yaw.last_visual_mode,(unsigned)o->status,
        (unsigned long)double_yaw.pc.command_count,
        (unsigned long)(double_yaw.now-double_yaw.pc.command_received_ms),
        (unsigned)o->limited,(unsigned)double_yaw.world_pose_valid,(unsigned)tx_ok,
        TRACE_MILLI(p->yaw),TRACE_MILLI(p->yaw_rate),TRACE_MILLI(p->pitch),
        TRACE_MILLI(double_yaw.encoder_angle),TRACE_MILLI(double_yaw.motor_speed),
        TRACE_MILLI(double_yaw.pc.command.yaw),TRACE_MILLI(double_yaw.pc.command.yaw_vel),
        TRACE_MILLI(double_yaw.pc.command.yaw_acc),TRACE_MILLI(o->angle_reference),
        TRACE_MILLI(o->world_rate_target),TRACE_MILLI(o->relative_rate_reference),
        TRACE_MILLI(o->damping_ff),TRACE_MILLI(o->inertia_ff),
        (long)double_yaw.output,TRACE_MILLI(double_yaw.big_target),
        TRACE_MILLI(big_yaw.debug.relative_angle_rad));
    if(n>0 && (size_t)n<sizeof(row))SEGGER_RTT_Write(2,row,(unsigned)n);

    /* Pitch IMU outer loop: WP CSV for angle_kp / rate cascade tuning. */
    const WorldPitchOutput *wp=&double_yaw.world_pitch_output;
    /* WP: pc_pitch,pc_vel,pc_acc,mapped,angle_ref,imu,err,imu_rate,rate_ref,rate_cmd,joint,toff */
    const int np=snprintf(row,sizeof(row),
        "WP,%lu,%u,%u,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
        (unsigned long)double_yaw.now,
        (unsigned)wp->status,(unsigned)wp->tracking,(unsigned)wp->limited,
        (unsigned)double_yaw.pitch_imu_cmd_active,
        TRACE_MILLI(double_yaw.pc.command.pitch),
        TRACE_MILLI(double_yaw.pc.command.pitch_vel),
        TRACE_MILLI(double_yaw.pc.command.pitch_acc),
        TRACE_MILLI(DOUBLE_YAW_VISION_PITCH_SIGN * double_yaw.pc.command.pitch),
        TRACE_MILLI(wp->angle_reference),
        TRACE_MILLI(p->pitch),
        TRACE_MILLI(wp->imu_error),
        TRACE_MILLI(p->pitch_rate),
        TRACE_MILLI(wp->rate_reference),
        TRACE_MILLI(wp->rate_cmd),
        TRACE_MILLI(LingzuPitchJointPosition()),
        TRACE_MILLI(wp->torque_ff));
#undef TRACE_MILLI
    if(np>0 && (size_t)np<sizeof(row))SEGGER_RTT_Write(2,row,(unsigned)np);
}
#endif

/* 返回 true 表示误差超出小Yaw软限位，多余量已分给大Yaw。 */
static bool AllocateTargets(float target_heading);

_Static_assert(DOUBLE_YAW_SMALL_ID >= 1U && DOUBLE_YAW_SMALL_ID <= 7U,
               "Double yaw GM6020 ID must be 1..7");
_Static_assert(DOUBLE_YAW_RC_CHANNEL < 5U, "Invalid double yaw RC channel");
_Static_assert(DOUBLE_YAW_PITCH_RC_CHANNEL < 5U, "Invalid Pitch RC channel");
_Static_assert(DOUBLE_YAW_PITCH_RC_POSITION_MODE == 0 ||
               DOUBLE_YAW_PITCH_RC_POSITION_MODE == 1,
               "Pitch RC position mode must be 0 or 1");
_Static_assert(DOUBLE_YAW_PITCH_RC_MAX_RATE > 0.0f,
               "Pitch RC maximum rate must be positive");
_Static_assert(DOUBLE_YAW_REQUIRE_PEER == 0 || DOUBLE_YAW_REQUIRE_PEER == 1,
               "DOUBLE_YAW_REQUIRE_PEER must be 0 or 1");

static float WrapAngle(float value)
{
    if (!isfinite(value)) return 0.0f;
    return remainderf(value, 2.0f * DOUBLE_YAW_PI);
}

static BoardUpperState_t upper_state_snapshot;

bool GimbalReadUpperState(BoardUpperState_t *out)
{
    if (out == NULL) return false;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = upper_state_snapshot;
    __set_PRIMASK(mask);
    return out->valid;
}

static float Clamp(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

/* ==================== 上板本地大 Yaw（CAN2 DM-J4310）控制与驱动 ==================== */

static void BigYawControllerReset(BigYawControllerState_t *state)
{
    if (state == NULL) return;
    state->ff_lpf_rad_s = 0.0f;
    state->last_rate_cmd_rad_s = 0.0f;
    state->follow_active = false;
    state->rebound_guard_s = 0.0f;
}

static float BigYawApplySoftDeadband(float error_rad, float deadband_rad)
{
    if (!isfinite(error_rad)) return 0.0f;
    if (deadband_rad <= 0.0f) return error_rad;
    if (error_rad > deadband_rad) return error_rad - deadband_rad;
    if (error_rad < -deadband_rad) return error_rad + deadband_rad;
    return 0.0f;
}

/* 方案 B 纯算法步进：单处连续软死区 + 比例项 + 一阶低通前馈 + 底盘反向补偿 + 加速度斜坡限幅。
 * 去掉离散伪微分(-Kd*v)与死区反向急刹，适配大 Yaw 载弹大惯量。 */
static float BigYawStepControl(BigYawControllerState_t *state,
                               float angle_error_rad,
                               float small_rate_ff_rad_s,
                               float chassis_comp_rad_s,
                               float dt_s,
                               bool use_deadband,
                               GimbalYawDoubleDebug_t *dbg)
{
    if (state == NULL || !isfinite(dt_s) || dt_s <= 0.0f) return 0.0f;
    if (!isfinite(angle_error_rad)) angle_error_rad = 0.0f;
    if (!isfinite(small_rate_ff_rad_s)) small_rate_ff_rad_s = 0.0f;
    if (!isfinite(chassis_comp_rad_s)) chassis_comp_rad_s = 0.0f;

    float eff_err = angle_error_rad;
    if (use_deadband) {
        const float abs_err = fabsf(angle_error_rad);
        if (state->rebound_guard_s > 0.0f) {
            state->rebound_guard_s = fmaxf(0.0f, state->rebound_guard_s - dt_s);
        }
        if (!state->follow_active) {
            const float wake_threshold = BIG_YAW_SOFT_DEADBAND_RAD
                + (state->rebound_guard_s > 0.0f ? BIG_YAW_FOLLOW_REBOUND_MARGIN_RAD : 0.0f);
            if (abs_err > wake_threshold) {
                state->follow_active = true;
                state->rebound_guard_s = 0.0f;
            }
        } else if (abs_err <= BIG_YAW_FOLLOW_EXIT_DEADBAND_RAD) {
            state->follow_active = false;
            state->rebound_guard_s = BIG_YAW_FOLLOW_REBOUND_GUARD_S;
        }
        eff_err = state->follow_active
            ? BigYawApplySoftDeadband(angle_error_rad, BIG_YAW_FOLLOW_REF_DEADBAND_RAD)
            : 0.0f;
    } else {
        state->follow_active = false;
        state->rebound_guard_s = 0.0f;
    }
    const float kp = use_deadband ? BIG_YAW_ANGLE_KP : BIG_YAW_SEARCH_KP;
    const float brake_accel = use_deadband
        ? BIG_YAW_FOLLOW_BRAKE_ACCEL_RAD_S2
        : BIG_YAW_SEARCH_BRAKE_ACCEL_RAD_S2;
    float soft_scale = 1.0f;
    if (use_deadband && BIG_YAW_FOLLOW_SOFT_ZONE_RAD > 0.0f) {
        soft_scale = Clamp(fabsf(eff_err) / BIG_YAW_FOLLOW_SOFT_ZONE_RAD, 0.0f, 1.0f);
    }
    float p_term = kp * eff_err * soft_scale;
    if (brake_accel > 0.0f) {
        const float v_brake = sqrtf(2.0f * brake_accel * fabsf(eff_err));
        p_term = Clamp(p_term, -v_brake, v_brake);
    }

    /* 追随模式下仅当越过死区且小 Yaw 速度与误差同号（确实继续向外甩）时才喂前馈，
     * 死区内及折返瞬间前馈目标归零，避免高频左右点动把大 Yaw 激震。 */
    float gated_small_ff = Clamp(
        small_rate_ff_rad_s, -BIG_YAW_RATE_FF_MAX_RAD_S, BIG_YAW_RATE_FF_MAX_RAD_S);
    if (use_deadband && (eff_err == 0.0f || (eff_err * gated_small_ff) <= 0.0f)) {
        gated_small_ff = 0.0f;
    }
    if (BIG_YAW_FF_LPF_TAU_S > 0.0f) {
        const float alpha = dt_s / (BIG_YAW_FF_LPF_TAU_S + dt_s);
        state->ff_lpf_rad_s += alpha * (gated_small_ff - state->ff_lpf_rad_s);
    } else {
        state->ff_lpf_rad_s = gated_small_ff;
    }

    const float clamped_chassis_ff = Clamp(
        chassis_comp_rad_s, -BIG_YAW_SPIN_RATE_FF_MAX_RAD_S, BIG_YAW_SPIN_RATE_FF_MAX_RAD_S);
    /* 小 Yaw 速度前馈在短程缓坡内按线性过渡，避免平方衰减把刚出死区的前馈过度压死；底盘补偿不衰减。 */
    const float scaled_small_ff = state->ff_lpf_rad_s * soft_scale;
    const float ff_term = BIG_YAW_RATE_FF_KV * scaled_small_ff + clamped_chassis_ff;
    const float raw_rate = p_term + ff_term;
    const float target_rate = Clamp(
        raw_rate, -BIG_YAW_SPEED_MAX_RAD_S, BIG_YAW_SPEED_MAX_RAD_S);

    const bool is_braking =
        (state->last_rate_cmd_rad_s > 0.0f && target_rate < state->last_rate_cmd_rad_s) ||
        (state->last_rate_cmd_rad_s < 0.0f && target_rate > state->last_rate_cmd_rad_s);
    const float slew_limit = is_braking ? BIG_YAW_DECEL_MAX_RAD_S2 : BIG_YAW_ACCEL_MAX_RAD_S2;
    const float max_dv = slew_limit * dt_s;
    const float dv = Clamp(target_rate - state->last_rate_cmd_rad_s, -max_dv, max_dv);
    const float out_rate = Clamp(
        state->last_rate_cmd_rad_s + dv, -BIG_YAW_SPEED_MAX_RAD_S, BIG_YAW_SPEED_MAX_RAD_S);
    state->last_rate_cmd_rad_s = out_rate;

    if (dbg != NULL) {
        dbg->angle_error_rad = angle_error_rad;
        dbg->rate_ff_rad_s = state->ff_lpf_rad_s + clamped_chassis_ff;
        dbg->p_term_rad_s = p_term;
        dbg->d_term_rad_s = 0.0f;
        dbg->ff_term_rad_s = ff_term;
        dbg->pid_raw_rad_s = raw_rate;
        dbg->joint_rate_target_rad_s = out_rate;
        dbg->follow_hold = use_deadband && (eff_err == 0.0f);
        dbg->rate_limited = fabsf(raw_rate) > BIG_YAW_SPEED_MAX_RAD_S + 1e-5f;
    }
    return out_rate;
}

bool GimbalYawDoubleReadDebug(GimbalYawDoubleDebug_t *out)
{
    if (out == NULL) return false;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = big_yaw.debug;
    __set_PRIMASK(mask);
    return big_yaw.debug.initialized;
}

static void BigYawLocalInit(uint32_t now)
{
    memset(&big_yaw, 0, sizeof(big_yaw));
    MotorInit(&big_yaw.motor, BIG_YAW_ID, BIG_YAW_CAN, DM_4310,
              BIG_YAW_DIRECTION, BIG_YAW_REDUCTION_RATIO, DM_MODE_SPEED);
    big_yaw.debug.initialized = true;
    big_yaw.debug.configured = BIG_YAW_OUTPUT_ENABLE != 0;
    big_yaw.debug.tx_ok = true;
    big_yaw.debug.home_state = BIG_YAW_HOME_WAIT;
    big_yaw.last_state_command_ms = now - BIG_YAW_STATE_COMMAND_PERIOD_MS;
    big_yaw.last_fault_clear_ms = now - BIG_YAW_FAULT_CLEAR_PERIOD_MS;
    big_yaw.home_started_ms = now;
    big_yaw.home_settled_ms = now;
}

static void BigYawLocalObserve(uint32_t now)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    GetMotorMeasure(&big_yaw.motor);
    __set_PRIMASK(mask);

    const bool raw_online = !big_yaw.motor.offline &&
        isfinite(big_yaw.motor.fdb.pos) && isfinite(big_yaw.motor.fdb.vel);
    big_yaw.debug.driver_state = big_yaw.motor.fdb.state;

    /* 50ms 在线去抖：DM4310 10ms 周期反馈遇 1~2ms 调度抖动时不误判离线。 */
    if (raw_online) {
        big_yaw.last_raw_online_ms = now;
        big_yaw.ever_online = true;
    }
    big_yaw.debug.motor_online = raw_online ||
        (big_yaw.ever_online && isfinite(big_yaw.motor.fdb.pos) &&
         isfinite(big_yaw.motor.fdb.vel) &&
         (uint32_t)(now - big_yaw.last_raw_online_ms) < BIG_YAW_ONLINE_DEBOUNCE_MS);
    if (big_yaw.prev_motor_online && !big_yaw.debug.motor_online) {
        big_yaw.debug.offline_count++;
    }
    big_yaw.prev_motor_online = big_yaw.debug.motor_online;
    if (big_yaw.debug.motor_online &&
        big_yaw.motor.fdb.state != DM_STATE_ENABLE &&
        big_yaw.motor.fdb.state != DM_STATE_DISABLE) {
        big_yaw.debug.last_fault_state = big_yaw.motor.fdb.state;
    }

    if (big_yaw.debug.motor_online) {
        if (!big_yaw.encoder_seen) {
            big_yaw.debug.accumulated_angle_rad = BIG_YAW_MOTOR_SIGN *
                (big_yaw.motor.fdb.pos - BIG_YAW_MECHANICAL_ZERO_XOUT_RAD);
            big_yaw.encoder_seen = true;
        } else {
            big_yaw.debug.accumulated_angle_rad += BIG_YAW_MOTOR_SIGN *
                remainderf(big_yaw.motor.fdb.pos - big_yaw.previous_motor_position,
                           DM_P_MAX - DM_P_MIN);
        }
        big_yaw.previous_motor_position = big_yaw.motor.fdb.pos;
        big_yaw.debug.joint_vel_rad_s = BIG_YAW_MOTOR_SIGN * big_yaw.motor.fdb.vel;
    } else {
        big_yaw.debug.joint_vel_rad_s = 0.0f;
    }

    /* PMAX = 4π（量程 8π 为 2π 整数倍），直接对当前绝对位置取 WrapAngle，多圈与丢包均永久零漂移。 */
    big_yaw.debug.relative_angle_rad = big_yaw.encoder_seen
        ? WrapAngle(BIG_YAW_MOTOR_SIGN *
                    (big_yaw.previous_motor_position - BIG_YAW_MECHANICAL_ZERO_XOUT_RAD))
        : 0.0f;
    big_yaw.debug.last_update_ms = now;
    big_yaw.debug.timing_ok = double_yaw.timing_ok;
    big_yaw.debug.peer_online = double_yaw.status.seen;
    if (big_yaw.debug.peer_online) big_yaw.debug.peer_seen = true;

    const bool rate_ok =
        (double_yaw.feedback.flags & DOUBLE_YAW_RATE_VALID) &&
        !(double_yaw.feedback.flags & BIG_YAW_RATE_DEGRADED);
    big_yaw.debug.imu_ready = rate_ok;
    big_yaw.debug.chassis_rate_rad_s = rate_ok ? double_yaw.feedback.chassis_rate : 0.0f;
    big_yaw.debug.platform_rate_rad_s =
        big_yaw.debug.chassis_rate_rad_s + big_yaw.debug.joint_vel_rad_s;

    big_yaw.debug.ready = big_yaw.debug.configured && big_yaw.debug.motor_online &&
        big_yaw.motor.fdb.state == DM_STATE_ENABLE &&
        big_yaw.debug.home_state == BIG_YAW_HOME_READY;
}

static void BigYawLocalUpdateHome(uint32_t now)
{
    if (big_yaw.debug.home_state == BIG_YAW_HOME_READY) return;

    const bool local_ready = big_yaw.debug.configured && big_yaw.debug.motor_online &&
        big_yaw.motor.fdb.state == DM_STATE_ENABLE && double_yaw.timing_ok;

    if (big_yaw.debug.home_state == BIG_YAW_HOME_ERROR) {
        if (local_ready) {
            big_yaw.debug.home_state = BIG_YAW_HOME_WAIT;
            big_yaw.debug.home_fault = 0U;
        }
        return;
    }
    if (!local_ready) {
        big_yaw.debug.home_state = BIG_YAW_HOME_WAIT;
        return;
    }
    if (big_yaw.debug.home_state == BIG_YAW_HOME_WAIT) {
        big_yaw.debug.home_state = BIG_YAW_HOME_CENTER;
        big_yaw.home_started_ms = now;
        big_yaw.home_settled_ms = now;
    }
    if (fabsf(big_yaw.debug.relative_angle_rad) > BIG_YAW_HOME_TOLERANCE_RAD ||
        fabsf(big_yaw.motor.fdb.vel) > BIG_YAW_HOME_STOP_RATE_RAD_S) {
        big_yaw.home_settled_ms = now;
    }
    if ((uint32_t)(now - big_yaw.home_started_ms) >= BIG_YAW_HOME_TIMEOUT_MS) {
        big_yaw.debug.home_state = BIG_YAW_HOME_ERROR;
        big_yaw.debug.home_fault = 1U;
    } else if ((uint32_t)(now - big_yaw.home_settled_ms) >= BIG_YAW_HOME_SETTLE_MS) {
        big_yaw.debug.home_state = BIG_YAW_HOME_READY;
        big_yaw.debug.ready = true;
    }
}

static void BigYawLocalSendCmd(uint32_t now)
{
    const bool driver_fault = big_yaw.debug.motor_online &&
        big_yaw.motor.fdb.state != DM_STATE_ENABLE &&
        big_yaw.motor.fdb.state != DM_STATE_DISABLE;
    const bool comm_loss_fault = big_yaw.debug.motor_online &&
        big_yaw.motor.fdb.state == DM_STATE_COMMUNICATION_LOSS;
    const bool rc_allowed = !VISION_REMOTE_INTERLOCK_ENABLE || double_yaw.rc_online;
    const bool allow_driver = big_yaw.debug.configured && !driver_fault && rc_allowed;

    big_yaw.debug.tx_ok = true;
    if (comm_loss_fault && big_yaw.debug.configured && rc_allowed) {
        /* 仅对通讯丢失（0x0D）自动限频清错；过压/过流/过温等硬件保护仍保持失能。 */
        big_yaw.motor.set.vel = 0.0f;
        if ((uint32_t)(now - big_yaw.last_fault_clear_ms) >=
            BIG_YAW_FAULT_CLEAR_PERIOD_MS) {
            big_yaw.debug.tx_ok = DmClearErrChecked(&big_yaw.motor) == HAL_OK;
            big_yaw.last_fault_clear_ms = now;
        }
    } else if (!allow_driver) {
        big_yaw.motor.set.vel = 0.0f;
        if (big_yaw.debug.motor_online && big_yaw.motor.fdb.state == DM_STATE_ENABLE)
            big_yaw.debug.tx_ok = DmSpeedCtrlChecked(&big_yaw.motor) == HAL_OK;
        if ((uint32_t)(now - big_yaw.last_state_command_ms) >=
            BIG_YAW_STATE_COMMAND_PERIOD_MS) {
            big_yaw.debug.tx_ok =
                (DmDisableChecked(&big_yaw.motor) == HAL_OK) && big_yaw.debug.tx_ok;
            big_yaw.last_state_command_ms = now;
        }
    } else if (!big_yaw.debug.motor_online ||
               big_yaw.motor.fdb.state == DM_STATE_DISABLE) {
        big_yaw.motor.set.vel = 0.0f;
        big_yaw.debug.tx_ok = DmSpeedCtrlChecked(&big_yaw.motor) == HAL_OK;
        if ((uint32_t)(now - big_yaw.last_state_command_ms) >=
            BIG_YAW_STATE_COMMAND_PERIOD_MS) {
            big_yaw.debug.tx_ok =
                (DmEnableChecked(&big_yaw.motor) == HAL_OK) && big_yaw.debug.tx_ok;
            big_yaw.last_state_command_ms = now;
        }
    } else {
        big_yaw.debug.tx_ok = DmSpeedCtrlChecked(&big_yaw.motor) == HAL_OK;
    }

    if (!big_yaw.debug.tx_ok) {
        big_yaw.debug.tx_fail_count++;
        big_yaw.debug.armed = false;
        BigYawControllerReset(&big_yaw.ctrl);
        if (big_yaw.debug.home_state == BIG_YAW_HOME_CENTER) {
            big_yaw.debug.home_state = BIG_YAW_HOME_WAIT;
            big_yaw.debug.home_fault = 3U;
        }
    }
}

#if defined(__GNUC__)
__attribute__((unused))
#endif
static float SpinWaveTarget(float phase_rad)
{
    if (!isfinite(phase_rad)) return 0.0f;
    return Clamp(CHASSIS_SPIN_WZ_CENTER +
                 CHASSIS_SPIN_WZ_AMPLITUDE * sinf(phase_rad),
                 CHASSIS_SPIN_WZ_MIN, CHASSIS_SPIN_WZ_MAX);
}

static float UpdateSpinYawRate(bool active, float desired_non_spin,
                               float dt_s, bool force_stop)
{
    if (force_stop || !isfinite(dt_s) || dt_s <= 0.0f ||
        !isfinite(desired_non_spin)) {
        double_yaw.spin_phase_rad = -0.5f * DOUBLE_YAW_PI;
        double_yaw.spin_wz_output_rad_s = 0.0f;
        double_yaw.spin_wave_active = false;
        double_yaw.spin_profile_engaged = false;
        return 0.0f;
    }

    if (active && !double_yaw.spin_wave_active) {
        double_yaw.spin_phase_rad = -0.5f * DOUBLE_YAW_PI;
        double_yaw.spin_profile_engaged = true;
    }

    const float spin_target = CHASSIS_SPIN_WAVE_ENABLE
        ? SpinWaveTarget(double_yaw.spin_phase_rad)
        : CHASSIS_SPIN_WZ;
    const float desired = active ? spin_target : desired_non_spin;
    const float max_step = CHASSIS_SPIN_SLEW_RATE * dt_s;
    const float error = desired - double_yaw.spin_wz_output_rad_s;
    if (fabsf(error) <= max_step) {
        double_yaw.spin_wz_output_rad_s = desired;
        if (!active) double_yaw.spin_profile_engaged = false;
    } else {
        double_yaw.spin_wz_output_rad_s += copysignf(max_step, error);
    }

    double_yaw.spin_wave_active = active;
    if (active && CHASSIS_SPIN_WAVE_ENABLE) {
        double_yaw.spin_phase_rad = WrapAngle(double_yaw.spin_phase_rad +
            (2.0f * DOUBLE_YAW_PI / CHASSIS_SPIN_PERIOD_S) * dt_s);
    } else if (!active && !double_yaw.spin_profile_engaged) {
        double_yaw.spin_phase_rad = -0.5f * DOUBLE_YAW_PI;
    }
    return double_yaw.spin_wz_output_rad_s;
}

#if PC_LINK_ENABLE
/* world_pose 已是机械 FLU（INS 经 board_rotate 对齐）。 */
static bool ReadVisionMechanicalAttitude(float *yaw, float *pitch)
{
    if (!yaw || !pitch || !double_yaw.world_pose_valid) return false;
    *yaw = double_yaw.world_pose.yaw;
    *pitch = double_yaw.world_pose.pitch;
    return true;
}
#endif

/* 键鼠模式入口开关：为 0 时左上拨杆不再进入键鼠模式（相关代码保留，待重新映射后再启用）。 */
#ifndef KEYBOARD_MODE_ENTRY_ENABLE
#define KEYBOARD_MODE_ENTRY_ENABLE 0
#endif
static bool KeyboardEntryActive(void)
{
    return KEYBOARD_MODE_ENTRY_ENABLE && switch_is_up(double_yaw.rc.rc.s[RC_SW_LEFT]);
}

/* 遥感输入总开关：遥控在线且全部初始化完成（见 GimbalInitComplete）后才放行。 */
static bool RcInputEnabled(void)
{
    return double_yaw.rc_online && double_yaw.init_complete;
}

static float RemoteAxis(uint8_t channel)
{
    if (!RcInputEnabled()) return 0.0f;
    float value = (float)double_yaw.rc.rc.ch[channel];
    if (fabsf(value) <= DOUBLE_YAW_RC_DEADBAND) return 0.0f;
    value += value > 0.0f ? -DOUBLE_YAW_RC_DEADBAND : DOUBLE_YAW_RC_DEADBAND;
    return Clamp(value / (DOUBLE_YAW_RC_MAX - DOUBLE_YAW_RC_DEADBAND), -1.0f, 1.0f);
}



static void ReadBoardSnapshots(void)
{
    BoardControlStatus_t status;
    BigYawFeedback_t feedback;
    memset(&double_yaw.status, 0, sizeof(double_yaw.status));
    memset(&double_yaw.feedback, 0, sizeof(double_yaw.feedback));
    if (BoardLinkGetStatus(&status)) {
        double_yaw.status.flags = status.flags;
        double_yaw.status.mode = status.mode;
        double_yaw.status.seq = status.seq;
        double_yaw.status.received_ms = status.received_ms;
        double_yaw.status.seen = true;
    }
    if (BoardLinkGetBigYawFeedback(&feedback)) {
        double_yaw.feedback.chassis_rate = feedback.chassis_rate_rad_s;
        double_yaw.feedback.relative_angle = feedback.relative_angle_rad;
        double_yaw.feedback.flags = feedback.flags;
        double_yaw.feedback.seq = feedback.seq;
        double_yaw.feedback.received_ms = feedback.sample_ms;
        double_yaw.feedback.seen = true;
    }
    BoardChassisReadiness_t readiness;
    double_yaw.chassis_ready_flags =
        BoardLinkGetChassisReadiness(&readiness) ? readiness.flags : 0U;
}

static float ManualAxis(void)
{
    return RemoteAxis(DOUBLE_YAW_RC_CHANNEL);
}

static void UpdateManualPitchTarget(void)
{
    const float pitch_axis =
        double_yaw.rc_online ? RemoteAxis(DOUBLE_YAW_PITCH_RC_CHANNEL) : 0.0f;
#if DOUBLE_YAW_PITCH_RC_POSITION_MODE
    /* Stick → absolute joint angle. Center=0, +axis→UPPER, −axis→LOWER.
     * Velocity feedforward stays 0 so MIT holds a fixed pose (IMU isolation). */
    double_yaw.pitch_velocity_joint = 0.0f;
    const float joint_pos =
        (pitch_axis >= 0.0f) ? (pitch_axis * GIMBAL_UPPER_LIMIT_PITCH)
                             : ((-pitch_axis) * GIMBAL_LOWER_LIMIT_PITCH);
    double_yaw.pitch_target_joint =
        Clamp(joint_pos, GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
#if PC_LINK_ENABLE
    /* Manual RC uses joint MIT only; invalidate IMU ref so SendCmd stays joint. */
    double_yaw.manual_pitch_imu_ref_valid = false;
#endif
#else
    double_yaw.pitch_velocity_joint = pitch_axis * DOUBLE_YAW_PITCH_RC_MAX_RATE;
#if PC_LINK_ENABLE
    /* 参考在 GimbalReference 里被置为 FLU 水平 0，这里只积分摇杆。 */
    if (double_yaw.world_pose_valid && double_yaw.manual_pitch_imu_ref_valid) {
        /* Stick + → joint +（抬头）；FLU pitch 低头为正，IMU_TO_JOINT=-1。 */
        const float imu_stick_rate =
            DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN * double_yaw.pitch_velocity_joint;
        double_yaw.manual_pitch_imu_ref = Clamp(
            double_yaw.manual_pitch_imu_ref + imu_stick_rate * double_yaw.dt,
            double_yaw_world_pitch_config.imu_min,
            double_yaw_world_pitch_config.imu_max);
        if ((double_yaw.manual_pitch_imu_ref >= double_yaw_world_pitch_config.imu_max &&
             imu_stick_rate > 0.0f) ||
            (double_yaw.manual_pitch_imu_ref <= double_yaw_world_pitch_config.imu_min &&
             imu_stick_rate < 0.0f)) {
            double_yaw.pitch_velocity_joint = 0.0f;
        }
    }
#endif
    double_yaw.pitch_target_joint = Clamp(
        double_yaw.pitch_target_joint +
            double_yaw.pitch_velocity_joint * double_yaw.dt,
        GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
    if ((double_yaw.pitch_target_joint >= GIMBAL_UPPER_LIMIT_PITCH &&
         double_yaw.pitch_velocity_joint > 0.0f) ||
        (double_yaw.pitch_target_joint <= GIMBAL_LOWER_LIMIT_PITCH &&
         double_yaw.pitch_velocity_joint < 0.0f)) {
        double_yaw.pitch_velocity_joint = 0.0f;
    }
#endif
}

#if PC_LINK_ENABLE
/* vision_stamp: age/extrapolate from last PC packet; else stamp as fresh (RC). */
static void RunWorldPitchCommand(float angle, float rate, float accel,
                                 bool command_valid, bool vision_stamp)
{
    const WorldPitchInput input = {
        .now_ms = double_yaw.now,
        .received_ms = (command_valid && vision_stamp) ?
            double_yaw.pc.command_received_ms : double_yaw.now,
        .frame = (command_valid && vision_stamp) ?
            double_yaw.pc.command_count : double_yaw.now,
        .dt = double_yaw.dt,
        .angle = angle,
        .rate = rate,
        .accel = accel,
        .imu_pitch = double_yaw.world_pose.pitch,
        .imu_pitch_rate = double_yaw.world_pose.pitch_rate,
        .command_valid = command_valid,
        .feedback_valid = double_yaw.world_pose_valid,
    };
    WorldPitchStep(&double_yaw.world_pitch, &double_yaw_world_pitch_config, &input,
                   &double_yaw.world_pitch_output);
    double_yaw.pitch_imu_cmd_active = double_yaw.world_pitch_output.valid;
}

/* 上电与手动：IMU pitch 参考从 FLU 水平 0 起，不锁重力下垂角。 */
static void RunManualPitchImu(void)
{
#if !DOUBLE_YAW_PITCH_RC_POSITION_MODE
    if (!double_yaw.world_pose_valid) return;
    if (!double_yaw.manual_pitch_imu_ref_valid) {
        double_yaw.manual_pitch_imu_ref = 0.0f;
        double_yaw.manual_pitch_imu_ref_valid = true;
    }
    /* 摇杆已积进角度，这里速度给 0，避免和角度积分重复。 */
    RunWorldPitchCommand(double_yaw.manual_pitch_imu_ref, 0.0f, 0.0f, true, false);
#else
    (void)0;
#endif
}
#endif

static void ResetControl(void)
{
#if PC_LINK_ENABLE
    WorldYawReset(&double_yaw.world);
    memset(&double_yaw.world_output, 0, sizeof(double_yaw.world_output));
    double_yaw.world_selected = false;
    double_yaw.world_alignment_valid = false;
    double_yaw.search_latched = false;
    double_yaw.search_world_goal_valid = false;
    double_yaw.search_settle_timing = false;
#endif
    double_yaw.active = false;
    double_yaw.was_active = false;
    double_yaw.command_valid = false;
    double_yaw.big_yaw_rate_ff = 0.0f;
    double_yaw.chassis_rate_ff = 0.0f;
    double_yaw.prev_chassis_rate_rad_s = 0.0f;
    double_yaw.chassis_accel_lpf_rad_s2 = 0.0f;
    double_yaw.prev_chassis_rate_ms = 0U;
    double_yaw.prev_chassis_rate_seq = 0U;
    double_yaw.chassis_rate_diff_init = false;
    double_yaw.big_yaw_search_hold = false;
    if (big_yaw.debug.home_state != BIG_YAW_HOME_CENTER) {
        BigYawControllerReset(&big_yaw.ctrl);
    }
    big_yaw.debug.armed = false;
    big_yaw.motor.set.vel = 0.0f;
    double_yaw.output = 0.0f;
    double_yaw.speed_feedforward = 0.0f;
    double_yaw.current_feedforward = 0.0f;
    double_yaw.axis_target = double_yaw.imu_yaw_angle;
    PID_clear(&double_yaw.angle_pid);
    PID_clear(&double_yaw.speed_pid);
#if PC_LINK_ENABLE
    WorldPitchReset(&double_yaw.world_pitch);
    memset(&double_yaw.world_pitch_output, 0, sizeof(double_yaw.world_pitch_output));
    double_yaw.pitch_imu_cmd_active = false;
    double_yaw.manual_pitch_imu_ref_valid = false;
#endif
}

/**
 * @brief          施发灵足的三条握手命令：选运控模式 / 使能 / 开主动上报
 * @note           返回值不丢弃，失败由调用方决定是否重试。
 * @retval         true 三条都发出去了
 */
void GimbalInit(void)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    const fp32 angle_pid[3] = {
        DOUBLE_YAW_ANGLE_KP, DOUBLE_YAW_ANGLE_KI, DOUBLE_YAW_ANGLE_KD};
    const fp32 speed_pid[3] = {
        DOUBLE_YAW_SPEED_KP, DOUBLE_YAW_SPEED_KI, DOUBLE_YAW_SPEED_KD};

    PID_init(&double_yaw.angle_pid, PID_POSITION, angle_pid,
             DOUBLE_YAW_SPEED_MAX, DOUBLE_YAW_ANGLE_IOUT_MAX);
    PID_init(&double_yaw.speed_pid, PID_POSITION, speed_pid,
             DOUBLE_YAW_VOLTAGE_MAX, DOUBLE_YAW_SPEED_IOUT_MAX);
    MotorInit(&double_yaw.motor, DOUBLE_YAW_SMALL_ID, DOUBLE_YAW_SMALL_CAN,
              DJI_M6020, DOUBLE_YAW_SMALL_DIRECTION, 1.0f, DJI_VOLTAGE_MODE);
    LingzuPitchInit();

    double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
    double_yaw.last_update_ms = HAL_GetTick();
    BigYawLocalInit(double_yaw.last_update_ms);
#if PC_LINK_ENABLE
    world_trace_ready=SEGGER_RTT_ConfigUpBuffer(2,"world_yaw_csv",world_trace_buffer,
        sizeof(world_trace_buffer),SEGGER_RTT_MODE_NO_BLOCK_SKIP)==0;
    if (!WorldYawConfigValid(&double_yaw_world_config))
        LOGERROR("[worldyaw] calibration invalid: MPC yaw and visual fire are inhibited");
    WorldPitchReset(&double_yaw.world_pitch);
    if (!WorldPitchConfigValid(&double_yaw_world_pitch_config))
        LOGERROR("[worldpitch] calibration invalid: MPC pitch IMU cascade inhibited");
#endif
}

void GimbalSetMode(void)
{
    /* 双Yaw运行条件在Reference中由回零、遥控和对板状态共同判定。 */
}

/**
 * @brief          更新云台状态量（观测器）
 * @param[in]      none
 * @retval         none
 * @note           1. 计算控制周期 dt 与链路时序健康状态；
 *                 2. 采集 MiniPC、下板大 Yaw、本地电机与 IMU 反馈；
 *                 3. 小Yaw世界角直接取上板IMU，编码器仅保留机械关节角；
 */
void GimbalObserver(void)
{
    /* 计算本次与上次调用的时间间隔，作为本周期积分/微分的时间步长 dt。 */
    const uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - double_yaw.last_update_ms;
    if (elapsed == 0U) elapsed = DOUBLE_YAW_CONTROL_PERIOD_MS;   // 同一 tick 内重复调用时用额定周期兜底
    double_yaw.last_update_ms = now;
    double_yaw.elapsed_ms = elapsed;
    double_yaw.now = now;
    /* 链路时序是否健康：实际间隔是否在允许的最大间隔内。 */
    double_yaw.timing_ok = elapsed <= DOUBLE_YAW_CONTROL_MAX_GAP_MS;
    /* 时间步长钳位到合理范围，防止调度抖动或断流导致 dt 异常。 */
    double_yaw.dt = Clamp((float)elapsed * 0.001f, 0.0005f,
                          DOUBLE_YAW_CONTROL_MAX_GAP_MS * 0.001f);

    /* 1. 下板大Yaw反馈；2. 本地小Yaw编码器与C板IMU。 */
#if PC_LINK_ENABLE
    PcUsbRead(&double_yaw.pc);
#endif
    ReadBoardSnapshots();            // 读取下板状态与底盘 IMU 角速度
    BigYawLocalObserve(now);         // 读取上板 CAN2 本地大 Yaw(DM4310) 反馈

    GetMotorMeasure(&double_yaw.motor);   // 本地小 Yaw(GM6020) 反馈
    /* 编码器 ecd 换算为小 Yaw 相对中位的关节角(rad)，并按方向归算。 */
    double_yaw.encoder_angle = WrapAngle(DOUBLE_YAW_SMALL_DIRECTION *
        ((float)double_yaw.motor.fdb.ecd - DOUBLE_YAW_SMALL_MID_ECD) *
        DOUBLE_YAW_ECD_TO_RAD);
    double_yaw.motor_speed = DOUBLE_YAW_SMALL_DIRECTION * double_yaw.motor.fdb.vel;
    double_yaw.imu_yaw_angle = WrapAngle(
        DOUBLE_YAW_IMU_YAW_SIGN * GetImuAngle(AX_YAW));
    double_yaw.imu_yaw_rate = DOUBLE_YAW_IMU_YAW_SIGN * GetImuVelocity(AX_YAW);
#if PC_LINK_ENABLE
    const bool attitude_ok = IMU_ReadAttitude(&double_yaw.attitude);
    if (double_yaw.world_epoch_seen && double_yaw.world_epoch != double_yaw.attitude.epoch) {
        WorldYawReset(&double_yaw.world);
        WorldPitchReset(&double_yaw.world_pitch);
        double_yaw.world_alignment_valid = false;
        double_yaw.manual_pitch_imu_ref_valid = false;
    }
    double_yaw.world_epoch = double_yaw.attitude.epoch;
    double_yaw.world_epoch_seen = attitude_ok;
    double_yaw.world_pose_valid = attitude_ok && WorldYawObserve(
        double_yaw.attitude.q, double_yaw.attitude.gyro, LingzuPitchJointPosition(),
        double_yaw.encoder_angle, &double_yaw.world_pose);
#endif

}

#if PC_LINK_ENABLE
static bool VisionAuthorized(void)
{
#if VISION_REMOTE_INTERLOCK_ENABLE
    /* 左中=视觉跟随不发弹；左上=视觉跟随并发弹；左下=纯遥控不授权视觉。 */
    const uint16_t left = double_yaw.rc.rc.s[RC_SW_LEFT];
    return double_yaw.rc_online &&
        (switch_is_mid(left) || switch_is_up(left));
#else
    /* 临时视觉联调：合法且未超时的MiniPC指令无需遥控器授权。 */
    return true;
#endif
}
#endif

/* S(小Yaw/枪管)系速度转B(底盘)系。
 *
 * 双Yaw串联关系：
 *   theta_SB = theta_大Yaw相对底盘 + theta_小Yaw相对大Yaw
 *
 * 遥控器平移目标按小Yaw方向解释。已知S系相对B系逆时针为正的
 * 夹角theta_SB，坐标表达转换为：
 *
 *   v_B = R(theta_SB) * v_S
 *       = [ cos -sin ] [vx_S]
 *         [ sin  cos ] [vy_S]
 *
 * wz绕两坐标系共同的Z轴，符号约定一致时无需旋转。 */
/* 对板链路（反馈/状态/角速度有效位）瞬断时保持上一拍小陀螺导航，宽限时间内不清零相位，
 * 避免 wz 一步跳 0 让下板满电流急刹；遥控掉线、小 Yaw 掉线、周期超时等本机故障不走此路径。 */
#ifndef DOUBLE_YAW_NAV_HOLD_MS
#define DOUBLE_YAW_NAV_HOLD_MS 150U
#endif

static bool HoldNavigationOnLinkGlitch(void)
{
    if (!double_yaw.held_nav_valid || !double_yaw.rc_online ||
        double_yaw.motor.offline || !double_yaw.timing_ok) return false;
    if ((uint32_t)(double_yaw.now - double_yaw.held_nav_ms) >= DOUBLE_YAW_NAV_HOLD_MS) {
        double_yaw.held_nav_valid = false;
        return false;
    }
    double_yaw.navigation = double_yaw.held_nav;
    return true;
}

#if PC_LINK_ENABLE
/* 台架验收前默认开启底盘执行器隔离：1=仅解码/仲裁/变换并打印RTT，不驱动下板底盘；
 * 台架验收通过后改为 0 即可放行 NV1 平移速度到底盘。 */
#ifndef NV1_ACTUATOR_ISOLATE
#define NV1_ACTUATOR_ISOLATE 1
#endif
#endif

static void UpdateRemoteNavigation(void)
{
    memset(&double_yaw.navigation, 0, sizeof(double_yaw.navigation));
#if PC_LINK_ENABLE
    double_yaw.nv1_authorized = false;
    double_yaw.nv1_active = false;
    double_yaw.nv1_theta_rad = 0.0f;
    double_yaw.nv1_gimbal_vx = 0.0f;
    double_yaw.nv1_gimbal_vy = 0.0f;
    double_yaw.nv1_base_vx = 0.0f;
    double_yaw.nv1_base_vy = 0.0f;
#endif
    if (!RcInputEnabled()) {
        /* 初始化未完成：遥感与键鼠全部屏蔽，导航置无效，底盘保持不动。 */
        double_yaw.held_nav_valid = false;
        (void)UpdateSpinYawRate(false, 0.0f, double_yaw.dt, true);
        return;
    }
    if (!double_yaw.rc_online || double_yaw.motor.offline || !double_yaw.timing_ok ||
        (DOUBLE_YAW_REQUIRE_PEER && !double_yaw.status.seen)) {
        if (HoldNavigationOnLinkGlitch()) return;
        double_yaw.held_nav_valid = false;
        (void)UpdateSpinYawRate(false, 0.0f, double_yaw.dt, true);
        return;
    }

    const uint16_t right_switch = double_yaw.rc.rc.s[RC_SW_RIGHT];
    const bool keyboard = KeyboardEntryActive();
    const bool keyboard_blocked = keyboard && !switch_is_down(right_switch);
    double_yaw.navigation.mode = BOARD_MODE_NORMAL;
    double_yaw.navigation.valid = true;

    float vx_small = RemoteAxis(RC_CH_LEFT_VERTICAL);
    float vy_small = -RemoteAxis(RC_CH_LEFT_HORIZONTAL);
    if (keyboard_blocked) {
        vx_small = 0.0f;
        vy_small = 0.0f;
    } else if (keyboard) {
        const uint16_t keys = double_yaw.rc.key.v;
        vx_small = (float)(!!(keys & KEY_PRESSED_OFFSET_W) - !!(keys & KEY_PRESSED_OFFSET_S));
        vy_small = (float)(!!(keys & KEY_PRESSED_OFFSET_A) - !!(keys & KEY_PRESSED_OFFSET_D));
        double_yaw.navigation.wz_rad_s = CHASSIS_RC_MAX_VELOCITY *
            (float)(!!(keys & KEY_PRESSED_OFFSET_Q) - !!(keys & KEY_PRESSED_OFFSET_E));
    }
    vx_small *= DOUBLE_YAW_CHASSIS_RC_MAX_SPEED;
    vy_small *= DOUBLE_YAW_CHASSIS_RC_MAX_SPEED;
    const float length = hypotf(vx_small, vy_small);
    if (length > DOUBLE_YAW_CHASSIS_RC_MAX_SPEED) {
        vx_small *= DOUBLE_YAW_CHASSIS_RC_MAX_SPEED / length;
        vy_small *= DOUBLE_YAW_CHASSIS_RC_MAX_SPEED / length;
    }

    const float small_yaw_to_body = WrapAngle(
        big_yaw.debug.relative_angle_rad + double_yaw.encoder_angle);
    const float c = cosf(small_yaw_to_body);
    const float s = sinf(small_yaw_to_body);
    double_yaw.navigation.vx_m_s = c * vx_small - s * vy_small;
    double_yaw.navigation.vy_m_s = s * vx_small + c * vy_small;
    if (!keyboard && switch_is_up(right_switch)) {
        double_yaw.navigation.mode = BOARD_MODE_SPIN;
        if (!(double_yaw.feedback.flags & DOUBLE_YAW_RATE_VALID) ||
            (double_yaw.feedback.flags & BIG_YAW_RATE_DEGRADED)) {
            if (HoldNavigationOnLinkGlitch()) return;
            double_yaw.held_nav_valid = false;
            double_yaw.navigation.valid = false;
            (void)UpdateSpinYawRate(false, 0.0f, double_yaw.dt, true);
            return;
        }
        double_yaw.navigation.wz_rad_s = UpdateSpinYawRate(
            true, 0.0f, double_yaw.dt, false);
        double_yaw.held_nav = double_yaw.navigation;
        double_yaw.held_nav_ms = double_yaw.now;
        double_yaw.held_nav_valid = true;
    }
    if (double_yaw.navigation.mode != BOARD_MODE_SPIN) {
        double_yaw.held_nav_valid = false;
        if (double_yaw.spin_profile_engaged || double_yaw.spin_wave_active) {
            double_yaw.navigation.wz_rad_s = UpdateSpinYawRate(
                false, double_yaw.navigation.wz_rad_s, double_yaw.dt, false);
        } else {
            double_yaw.spin_wz_output_rad_s = double_yaw.navigation.wz_rad_s;
        }
    }

#if PC_LINK_ENABLE
    /* NV1 导航平移接入：
     * - 雷达随动大 Yaw 平台，相对底盘角 theta = big_yaw.debug.relative_angle_rad（俯视逆时针为正）。
     * - 仅在电控允许（非急停 + 视觉授权档 + 人工平移摇杆/WASD 为零）且双时钟有效时生效。
     * - 仅更新平移 (vx, vy)，不改变云台、小陀螺 wz、射击或遥控模式；失效时立即撤销不沿用旧目标。 */
    const bool manual_translating =
        fabsf(vx_small) > 1e-4f || fabsf(vy_small) > 1e-4f;
    const bool nav_authorized =
        VisionAuthorized() && !manual_translating &&
        big_yaw.debug.ready && isfinite(big_yaw.debug.relative_angle_rad);
    double_yaw.nv1_authorized = nav_authorized;

    float nv_vx = 0.0f, nv_vy = 0.0f;
    const bool nv_valid = (PcUsbReadNavVelocity(&nv_vx, &nv_vy) != 0);
    if (nav_authorized && nv_valid) {
        const float theta = big_yaw.debug.relative_angle_rad;
        float vx_b = 0.0f, vy_b = 0.0f;
        if (nv1_gimbal_to_base(theta, nv_vx, nv_vy, &vx_b, &vy_b)) {
            const float nav_speed = hypotf(vx_b, vy_b);
            if (nav_speed > DOUBLE_YAW_CHASSIS_RC_MAX_SPEED && nav_speed > 1e-6f) {
                const float scale = DOUBLE_YAW_CHASSIS_RC_MAX_SPEED / nav_speed;
                vx_b *= scale;
                vy_b *= scale;
            }
            double_yaw.nv1_active = true;
            double_yaw.nv1_theta_rad = theta;
            double_yaw.nv1_gimbal_vx = nv_vx;
            double_yaw.nv1_gimbal_vy = nv_vy;
            double_yaw.nv1_base_vx = vx_b;
            double_yaw.nv1_base_vy = vy_b;
#if !NV1_ACTUATOR_ISOLATE
            double_yaw.navigation.vx_m_s = vx_b;
            double_yaw.navigation.vy_m_s = vy_b;
#endif
        }
    }
#endif
}

#if PC_LINK_ENABLE
static void PublishPcPose(void)
{
    const fp32 *quaternion = double_yaw.attitude.q;
    float vision_yaw, vision_pitch;
    if (!ReadVisionMechanicalAttitude(&vision_yaw, &vision_pitch)) return;
    SpGimbalState state = {
        .mode = VisionAuthorized() ? SP_VISION_AIM : SP_VISION_IDLE,
        .yaw = vision_yaw,
        .yaw_vel = double_yaw.world_pose.yaw_rate,
        /* Uplink euler must match FLU/q (下正上负). Do NOT apply VISION_PITCH_SIGN
         * here — that sign only remaps MiniPC downlink commands into IMU frame. */
        .pitch = vision_pitch,
        .pitch_vel = double_yaw.world_pose.pitch_rate,
        .bullet_speed = 24.0f,
    };
    memcpy(state.q, quaternion, sizeof(state.q));
    BoardRefereeState_t referee;
    if (BoardLinkGetRefereeState(&referee) &&
        isfinite(referee.bullet_speed_m_s) && referee.bullet_speed_m_s > 0.0f)
        state.bullet_speed = referee.bullet_speed_m_s;
    PcUsbSetState(&state);
}

static bool ApplyVisionCommand(void)
{
    if (!VisionAuthorized() || !big_yaw.debug.ready) return false;
    const SpVisionCommand *command = &double_yaw.pc.command;
    const bool aiming = double_yaw.pc.command_valid &&
        (command->mode == SP_VISION_AIM || command->mode == SP_VISION_AIM_FIRE);
    /* Loss of vision after acquisition stays in controlled hold; a real mode=0
     * or loss of operator authorization explicitly returns to manual. */
    if (aiming || (double_yaw.world_selected && !double_yaw.pc.online)) {
        if (!double_yaw.world_selected) {
            WorldYawReset(&double_yaw.world);
            double_yaw.world_alignment_valid = false;
            PID_clear(&double_yaw.angle_pid);
            PID_clear(&double_yaw.speed_pid);
        }
        double_yaw.world_selected = true;
        const bool lower_fresh = (uint32_t)(double_yaw.now-double_yaw.feedback.received_ms) <
            WORLD_YAW_REFERENCE_MAX_AGE_MS;
        if (!double_yaw.world_alignment_valid && double_yaw.world_pose_valid && lower_fresh)
            double_yaw.world_alignment_valid = true;
        /* 位置线性外推与速度前馈 KV 解耦：
         * WorldYaw/WorldPitch 内按 t_extrap ∈ [0, 30ms] 做 angle + rate*t 外推，
         * 此处把 (1 - KV)*vel*t 补入 angle，使位置始终按 100% 真实视觉速度线性外推，
         * 而速度前馈仍独立受 KV 缩放（调小或关闭 KV 也不会破坏 64Hz→500Hz 外推）。 */
        const float t_extrap = aiming
            ? Clamp((float)(double_yaw.now - double_yaw.pc.command_received_ms) * 0.001f,
                    0.0f, 0.030f)
            : 0.0f;
        const float yaw_angle_cmd = (isfinite(command->yaw) && isfinite(command->yaw_vel))
            ? WrapAngle(command->yaw +
                        (1.0f - DOUBLE_YAW_VISION_YAW_VEL_FF_KV) * command->yaw_vel * t_extrap)
            : command->yaw;
        /* ka=0 时禁止把视觉 acc 送进外推（否则仍会抬 rate_ref，前馈名义关闭仍咔哒）。 */
        const float yaw_acc_cmd = (DOUBLE_YAW_VISION_YAW_ACC_FF_KA > 0.0f)
                                      ? command->yaw_acc
                                      : 0.0f;
        const float pitch_acc_cmd = (DOUBLE_YAW_VISION_PITCH_ACC_FF_KA > 0.0f)
                                        ? command->pitch_acc
                                        : 0.0f;
        const WorldYawInput input = {
            .now_ms=double_yaw.now, .received_ms=double_yaw.pc.command_received_ms,
            .frame=double_yaw.pc.command_count, .dt=double_yaw.dt,
            /* 角速度前馈 yaw_kv；角加速度经 WorldYaw.j_yaw(=YAW_ACC_FF_KA) 进惯性前馈。 */
            .angle=yaw_angle_cmd,
            .rate=DOUBLE_YAW_VISION_YAW_VEL_FF_KV * command->yaw_vel,
            .accel=yaw_acc_cmd,
            .joint_angle=double_yaw.encoder_angle, .joint_rate=double_yaw.motor_speed,
            .command_valid=aiming,
            .feedback_valid=double_yaw.world_pose_valid && double_yaw.world_alignment_valid &&
                !double_yaw.motor.offline && lower_fresh,
            .pose=double_yaw.world_pose};
        WorldYawStep(&double_yaw.world, &double_yaw_world_config, &input, &double_yaw.world_output);
        double_yaw.command_valid = double_yaw.world_output.valid;
        /* 大 Yaw 不在这里写目标。自瞄时小 Yaw 锁世界航向，
         * 大 Yaw 仍由 UpdateBigYawTarget 按编码器角归中。 */
        if (double_yaw.world_pose_valid) {
            if (aiming) {
                const float mapped_pitch = DOUBLE_YAW_VISION_PITCH_SIGN * command->pitch;
                const float mapped_pitch_vel = DOUBLE_YAW_VISION_PITCH_SIGN * command->pitch_vel;
                const float pitch_angle_cmd = (isfinite(mapped_pitch) && isfinite(mapped_pitch_vel))
                    ? (mapped_pitch +
                       (1.0f - DOUBLE_YAW_VISION_PITCH_VEL_FF_KV) * mapped_pitch_vel * t_extrap)
                    : mapped_pitch;
                /* Pitch：位置按 100% 真实速度线性外推，速度前馈独立由 pitch_kv 缩放。 */
                RunWorldPitchCommand(
                    pitch_angle_cmd,
                    DOUBLE_YAW_VISION_PITCH_VEL_FF_KV * mapped_pitch_vel,
                    DOUBLE_YAW_VISION_PITCH_SIGN * pitch_acc_cmd,
                    true, true);
                double_yaw.manual_pitch_imu_ref =
                    double_yaw.world_pitch_output.angle_reference;
                double_yaw.manual_pitch_imu_ref_valid = true;
            } else {
                /* Vision hold: decelerate IMU pitch reference without encoder loop. */
                RunWorldPitchCommand(0.0f, 0.0f, 0.0f, false, false);
            }
        }
        double_yaw.speed_feedforward = 0.0f;
        double_yaw.current_feedforward = 0.0f;
        /* 自瞄时小 Yaw 在 ±12° 软死区内屏蔽视觉速度前馈给大 Yaw（超过后 4° 线性平滑接入），
         * 防止打对方小陀螺高频切板时把正负 yaw_vel 灌进大 Yaw 引起晃动；我方底盘补偿不受影响。 */
        const float vision_ff_scale = Clamp(
            (fabsf(double_yaw.encoder_angle) - BIG_YAW_SOFT_DEADBAND_RAD) / 0.069813170f,
            0.0f, 1.0f);
        double_yaw.big_yaw_rate_ff = (aiming && isfinite(command->yaw_vel))
            ? (vision_ff_scale * Clamp(command->yaw_vel, -BIG_YAW_RATE_FF_MAX_RAD_S,
                                       BIG_YAW_RATE_FF_MAX_RAD_S))
            : 0.0f;
        double_yaw.search_latched = false;
        double_yaw.search_world_goal_valid = false;
        double_yaw.search_settle_timing = false;
    } else if (double_yaw.pc.command_valid && command->mode == SP_VISION_SEARCH) {
        if (double_yaw.world_selected || double_yaw.last_visual_mode != SP_VISION_SEARCH) {
            WorldYawReset(&double_yaw.world);
            memset(&double_yaw.world_output,0,sizeof(double_yaw.world_output));
            double_yaw.world_selected = false;
            double_yaw.world_alignment_valid = false;
            double_yaw.axis_target = double_yaw.imu_yaw_angle;
            PID_clear(&double_yaw.angle_pid);
            PID_clear(&double_yaw.speed_pid);
        }
        const bool first_latch = !double_yaw.search_latched ||
            double_yaw.last_visual_mode != SP_VISION_SEARCH;
        const bool rel_changed = fabsf(WrapAngle(
            command->big_yaw_yaw - double_yaw.last_search_relative)) > 0.0087266463f;
        /* 转向途中严禁被其他副相机新帧或 30fps 延迟帧重锁叠加：
         * 必须到位（误差 <= 8°）、世界系角速度停稳（指令与实测均 <= 0.5 rad/s）并连续稳定 120 ms 后才允许重锁。 */
        float rem_err = 0.0f;
        if (!first_latch) {
            rem_err = (double_yaw.search_world_goal_valid && double_yaw.world_pose_valid)
                ? fabsf(WrapAngle(double_yaw.search_world_goal - double_yaw.world_pose.platform_yaw))
                : fabsf(WrapAngle(double_yaw.big_target - big_yaw.debug.relative_angle_rad));
        }
        const float cmd_world_rate =
            big_yaw.debug.joint_rate_target_rad_s - double_yaw.chassis_rate_ff;
        const float meas_world_rate =
            big_yaw.debug.joint_vel_rad_s +
            (double_yaw.feedback.seen ? double_yaw.feedback.chassis_rate : 0.0f);
        const bool settled_now = !first_latch &&
            (rem_err <= BIG_YAW_SEARCH_SETTLE_RAD) &&
            (fabsf(cmd_world_rate) <= BIG_YAW_SEARCH_RELATCH_MAX_RATE_RAD_S) &&
            (fabsf(meas_world_rate) <= BIG_YAW_SEARCH_RELATCH_MAX_RATE_RAD_S);
        if (settled_now) {
            if (!double_yaw.search_settle_timing) {
                double_yaw.search_settle_timing = true;
                double_yaw.search_settled_ms = double_yaw.now;
            }
        } else {
            double_yaw.search_settle_timing = false;
        }
        const bool relatch_ready = double_yaw.search_settle_timing &&
            ((uint32_t)(double_yaw.now - double_yaw.search_settled_ms) >=
             BIG_YAW_SEARCH_RELATCH_HOLD_MS);
        const bool should_latch = first_latch || (rel_changed && relatch_ready);
        if (should_latch) {
            double_yaw.big_target = WrapAngle(
                big_yaw.debug.relative_angle_rad + command->big_yaw_yaw);
            double_yaw.last_search_relative = command->big_yaw_yaw;
            double_yaw.search_latched = true;
            double_yaw.search_settle_timing = false;
            /* world_pose 有效时同时锁存世界目标，之后由 UpdateBigYawTarget 每拍换算；
             * 无效则退回相对角锁存。 */
            double_yaw.search_world_goal_valid = double_yaw.world_pose_valid;
            if (double_yaw.search_world_goal_valid) {
                double_yaw.search_world_goal = WrapAngle(
                    double_yaw.world_pose.platform_yaw + command->big_yaw_yaw);
            }
        }
        /* 搜寻帧小 Yaw 对齐大 Yaw 正前方（enc→0）：大 Yaw 最终朝向目标时，小 Yaw 也指向目标；
         * 中途运动不约束。 */
        double_yaw.small_target = WrapAngle(
            double_yaw.imu_yaw_angle - double_yaw.encoder_angle);
        double_yaw.speed_feedforward = 0.0f;
        double_yaw.current_feedforward = 0.0f;
        double_yaw.big_yaw_rate_ff = 0.0f;
        /* Mode3 pitch: 副相机 30fps(~33ms) 超过 WorldPitch 30ms 高频帧龄门限；
         * 外层已有 SP_VISION_TIMEOUT_MS(200ms) 保护，此处用 vision_stamp=false 避免永远卡在 HOLDING。 */
        const float search_pitch = Clamp(
            DOUBLE_YAW_VISION_PITCH_SIGN * command->big_yaw_pitch,
            double_yaw_world_pitch_config.imu_min,
            double_yaw_world_pitch_config.imu_max);
        if (double_yaw.world_pose_valid)
            RunWorldPitchCommand(search_pitch, 0.0f, 0.0f, true, false);
        double_yaw.manual_pitch_imu_ref = search_pitch;
        double_yaw.manual_pitch_imu_ref_valid = true;
#if PC_LINK_ENABLE
        if (!double_yaw.world_selected) double_yaw.command_valid = true;
#else
        double_yaw.command_valid = true;
#endif
    } else {
        return false;
    }
    double_yaw.last_visual_mode = command->mode;
    return true;
}
#endif

static void UpdateHome(void)
{
    const bool board_ok = double_yaw.status.seen;
    const bool enabled =
        (!VISION_REMOTE_INTERLOCK_ENABLE || double_yaw.rc_online) &&
        !double_yaw.motor.offline &&
        double_yaw.timing_ok &&
        (!DOUBLE_YAW_REQUIRE_PEER || board_ok);

    if (double_yaw.home_state == DOUBLE_YAW_HOME_READY) return;

    /* ERROR 可恢复：条件恢复后重新回中，避免卡死导致遥控全无。 */
    if (double_yaw.home_state == DOUBLE_YAW_HOME_ERROR) {
        if (enabled) {
            double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
            double_yaw.output = 0.0f;
            PID_clear(&double_yaw.speed_pid);
        }
        return;
    }

    if (!enabled) {
        double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
        double_yaw.output = 0.0f;
        PID_clear(&double_yaw.speed_pid);
        return;
    }
    if (double_yaw.home_state == DOUBLE_YAW_HOME_WAIT) {
        double_yaw.home_state = DOUBLE_YAW_HOME_CENTER;
        double_yaw.home_started_ms = double_yaw.home_settled_ms = double_yaw.now;
    }
    if ((uint32_t)(double_yaw.now - double_yaw.home_started_ms) >= DOUBLE_YAW_HOME_TIMEOUT_MS) {
        /* 超时不永久锁死：回到 WAIT 下一圈再试。 */
        double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
        double_yaw.output = 0.0f;
        PID_clear(&double_yaw.speed_pid);
        return;
    }
    if (fabsf(double_yaw.encoder_angle) > DOUBLE_YAW_HOME_TOLERANCE_RAD ||
        fabsf(double_yaw.motor_speed) > DOUBLE_YAW_HOME_STOP_SPEED) {
        double_yaw.home_settled_ms = double_yaw.now;
    } else if ((uint32_t)(double_yaw.now - double_yaw.home_settled_ms) >=
               DOUBLE_YAW_HOME_SETTLE_MS) {
        double_yaw.home_state = DOUBLE_YAW_HOME_READY;
        double_yaw.output = 0.0f;
        PID_clear(&double_yaw.speed_pid);
    }
}

/* pitch 上电回水平：EL05 MIT 就绪后，RunManualPitchImu 已把 IMU 参考设为 FLU 水平 0 并闭环拉过去；
 * 这里只负责判断俯仰角与俯仰角速度是否持续稳定。EL05 失去 MIT 就绪则清除，需重新回零。 */
#if PC_LINK_ENABLE
static void UpdatePitchHome(void)
{
    if (!LingzuPitchMitReady()) {
        double_yaw.pitch_home_ready = false;
        double_yaw.pitch_home_settled_ms = double_yaw.now;
        WorldPitchReset(&double_yaw.world_pitch);
        memset(&double_yaw.world_pitch_output, 0, sizeof(double_yaw.world_pitch_output));
        double_yaw.manual_pitch_imu_ref_valid = false;
        return;
    }
    if (double_yaw.pitch_home_ready) return;
    const bool level = double_yaw.world_pose_valid &&
        fabsf(double_yaw.world_pose.pitch) <= DOUBLE_YAW_PITCH_HOME_TOLERANCE_RAD &&
        fabsf(double_yaw.world_pose.pitch_rate) <= DOUBLE_YAW_PITCH_HOME_STOP_RATE_RAD_S;
    if (!level) {
        double_yaw.pitch_home_settled_ms = double_yaw.now;
    } else if ((uint32_t)(double_yaw.now - double_yaw.pitch_home_settled_ms) >=
               DOUBLE_YAW_PITCH_HOME_SETTLE_MS) {
        double_yaw.pitch_home_ready = true;
        LOGINFO("[pitchhome] level reached: pitch=%ld mrad",
                (long)(double_yaw.world_pose.pitch * 1000.0f));
    }
}
#else
static void UpdatePitchHome(void)
{
    /* 无 PC 链路时没有 IMU 俯仰参考，不做 pitch 回零。 */
    double_yaw.pitch_home_ready = true;
}
#endif

/* 初始化未完成项位掩码，0 表示全部完成。 */
enum {
    INIT_WAIT_SMALL_HOME = 1U << 0,  /* 小 Yaw GM6020 编码器回零 */
    INIT_WAIT_PITCH_MIT  = 1U << 1,  /* EL05 pitch 编码器/MIT 就绪 */
    INIT_WAIT_PITCH_HOME = 1U << 2,  /* pitch IMU 回到水平 */
    INIT_WAIT_IMU        = 1U << 3,  /* 上板 IMU 有效 */
    INIT_WAIT_PEER       = 1U << 4,  /* 下板状态帧在线（反馈帧仅为角速度遥测，不卡门控） */
    INIT_WAIT_BIG_HOME   = 1U << 5,  /* 上板本地大 Yaw DM4310 编码器回零 */
    INIT_WAIT_CHASSIS    = 1U << 6   /* 底盘初始化、轮电机编码器、底盘 IMU */
};

static uint8_t InitBlockers(void)
{
    uint8_t mask = 0U;
    if (double_yaw.home_state != DOUBLE_YAW_HOME_READY) mask |= INIT_WAIT_SMALL_HOME;
    if (big_yaw.debug.home_state != BIG_YAW_HOME_READY) mask |= INIT_WAIT_BIG_HOME;
    if (!LingzuPitchMitReady()) mask |= INIT_WAIT_PITCH_MIT;
    if (!double_yaw.pitch_home_ready) mask |= INIT_WAIT_PITCH_HOME;
#if PC_LINK_ENABLE
    if (!double_yaw.world_pose_valid) mask |= INIT_WAIT_IMU;
#endif
    if (DOUBLE_YAW_REQUIRE_PEER) {
        /* 大 Yaw 已迁上板：peer 只看下板 status；角速度反馈缺失只影响前馈，不挡初始化。 */
        if (!double_yaw.status.seen) {
            mask |= INIT_WAIT_PEER;
        }
        const uint8_t chassis_all = CHASSIS_READY_INITIALIZED |
            CHASSIS_READY_MOTORS_ONLINE | CHASSIS_READY_IMU;
        if ((double_yaw.chassis_ready_flags & chassis_all) != chassis_all) {
            mask |= INIT_WAIT_CHASSIS;
        }
    }
    return mask;
}

static bool GimbalInitComplete(void)
{
    return InitBlockers() == 0U;
}

#if DOUBLE_YAW_DIAG_LOG
/* 初始化门控诊断：未完成时 1 Hz 打印还在等待哪一项，完成时打印一次。 */
static void DiagInitBlockers(void)
{
    static uint32_t last_ms;
    static uint8_t printed;
    static uint8_t reported_done;
    const uint32_t now = double_yaw.now;
    if (double_yaw.init_complete) {
        printed = 0U;
        if (!reported_done) {
            reported_done = 1U;
            LOGINFO("[init] complete: RC input enabled");
        }
        return;
    }
    reported_done = 0U;
    if (printed && (uint32_t)(now - last_ms) < 1000U) return;
    printed = 1U;
    last_ms = now;
    const uint8_t blk = InitBlockers();
    LOGINFO("[init] waiting mask=0x%02X small=%u pitch_mit=%u pitch_home=%u imu=%u "
            "peer=%u big=%u chassis_flags=0x%02X",
            (unsigned)blk,
            (unsigned)!!(blk & INIT_WAIT_SMALL_HOME),
            (unsigned)!!(blk & INIT_WAIT_PITCH_MIT),
            (unsigned)!!(blk & INIT_WAIT_PITCH_HOME),
            (unsigned)!!(blk & INIT_WAIT_IMU),
            (unsigned)!!(blk & INIT_WAIT_PEER),
            (unsigned)!!(blk & INIT_WAIT_BIG_HOME),
            (unsigned)double_yaw.chassis_ready_flags);
}
#endif

static bool AllocateTargets(float target_heading)
{
    const float err = WrapAngle(target_heading - double_yaw.imu_yaw_angle);
    /* 目标不能超过编码器还剩的行程，否则角度环会顶着限位继续要力矩。 */
    const float room_pos = DOUBLE_YAW_SMALL_LIMIT_RAD - double_yaw.encoder_angle;
    const float room_neg = DOUBLE_YAW_SMALL_LIMIT_RAD + double_yaw.encoder_angle;
    const float small_share = Clamp(err, -room_neg, room_pos);
    const float excess = err - small_share;
    double_yaw.small_target =
        WrapAngle(double_yaw.imu_yaw_angle + small_share);
    return fabsf(excess) > 1.0e-6f;
}

/* 底盘实测 IMU 转速 + 角加速度超前补偿（方案 2）：
 *   v_comp = -wz_imu - K_lead * alpha_imu_lpf
 * 下板每 2ms(500Hz) 上报底盘 IMU 角速度；仅在收到新帧(seq 变化)时按真实帧间隔做差分，
 * 再经一阶低通抑制陀螺仪高频噪声，同时覆盖主动小陀螺变速与被动受撞击旋转。 */
static float ChassisRateFeedforward(float *target_rate)
{
    const bool spin = double_yaw.navigation.mode == BOARD_MODE_SPIN;
    const bool rate_ok =
        double_yaw.feedback.seen &&
        (double_yaw.feedback.flags & DOUBLE_YAW_RATE_VALID) &&
        !(double_yaw.feedback.flags & BIG_YAW_RATE_DEGRADED) &&
        isfinite(double_yaw.feedback.chassis_rate);
    if (!rate_ok) {
        double_yaw.chassis_rate_diff_init = false;
        double_yaw.chassis_accel_lpf_rad_s2 = 0.0f;
        *target_rate = 0.0f;
        return 0.0f;
    }

    const float rate = double_yaw.feedback.chassis_rate;
    if (!double_yaw.chassis_rate_diff_init) {
        double_yaw.prev_chassis_rate_rad_s = rate;
        double_yaw.prev_chassis_rate_ms = double_yaw.feedback.received_ms;
        double_yaw.prev_chassis_rate_seq = double_yaw.feedback.seq;
        double_yaw.chassis_accel_lpf_rad_s2 = 0.0f;
        double_yaw.chassis_rate_diff_init = true;
    } else if (double_yaw.feedback.seq != double_yaw.prev_chassis_rate_seq) {
        const uint32_t dt_ms = double_yaw.feedback.received_ms - double_yaw.prev_chassis_rate_ms;
        if (dt_ms > 0U && dt_ms <= 50U) {
            const float dt_fb = (float)dt_ms * 0.001f;
            const float raw_accel = Clamp(
                (rate - double_yaw.prev_chassis_rate_rad_s) / dt_fb,
                -BIG_YAW_CHASSIS_ACCEL_MAX_RAD_S2, BIG_YAW_CHASSIS_ACCEL_MAX_RAD_S2);
            const float alpha = dt_fb / (BIG_YAW_CHASSIS_ACCEL_LPF_TAU_S + dt_fb);
            double_yaw.chassis_accel_lpf_rad_s2 +=
                alpha * (raw_accel - double_yaw.chassis_accel_lpf_rad_s2);
        } else if (dt_ms > 50U) {
            double_yaw.chassis_accel_lpf_rad_s2 = 0.0f;
        }
        double_yaw.prev_chassis_rate_rad_s = rate;
        double_yaw.prev_chassis_rate_ms = double_yaw.feedback.received_ms;
        double_yaw.prev_chassis_rate_seq = double_yaw.feedback.seq;
    }

    const float accel_lead = -BIG_YAW_CHASSIS_ACCEL_LEAD_S * double_yaw.chassis_accel_lpf_rad_s2;
    if (!spin && fabsf(rate) <= BIG_YAW_FF_WAKE_RATE_RAD_S && fabsf(accel_lead) <= 0.08f) {
        *target_rate = 0.0f;
        return 0.0f;
    }
    *target_rate = -rate;
    return Clamp(-rate + accel_lead,
        -BIG_YAW_SPIN_RATE_FF_MAX_RAD_S, BIG_YAW_SPIN_RATE_FF_MAX_RAD_S);
}

/* 更新大 Yaw 参考模式与底盘反向速度前馈：
 * - 追随模式：GimbalConsole 直接以本地小 Yaw 编码器角为误差，经连续软死区+加速度限幅输出；
 * - 搜索模式（Mode3）：保持锁存的扫描目标角（世界系或相对角）。 */
static void UpdateBigYawTarget(bool hold_search_target)
{
    float chassis_target_rate;
    double_yaw.chassis_rate_ff = ChassisRateFeedforward(&chassis_target_rate);
    double_yaw.big_yaw_search_hold = hold_search_target;
    if (hold_search_target) {
        double_yaw.big_yaw_rate_ff = 0.0f;
#if PC_LINK_ENABLE
        if (double_yaw.search_world_goal_valid && double_yaw.world_pose_valid) {
            /* 世界目标持有：每拍把世界目标换算成本地大 Yaw 相对角，底盘转动/小 Yaw 微动后仍按世界系纠偏。 */
            double_yaw.big_target = WrapAngle(
                big_yaw.debug.relative_angle_rad +
                WrapAngle(double_yaw.search_world_goal -
                          double_yaw.world_pose.platform_yaw));
            return;
        }
#endif
        if (chassis_target_rate == 0.0f) return;
        double_yaw.big_target = WrapAngle(
            double_yaw.big_target + chassis_target_rate * double_yaw.dt);
        return;
    }
    double_yaw.big_target = WrapAngle(
        big_yaw.debug.relative_angle_rad + double_yaw.encoder_angle);
}

#if DOUBLE_YAW_DIAG_LOG
/* 1 Hz 云台全景。刻意放在所有提前 return 之前，保证任何状态下都有一条。
 * 关注的顺序：rc=遥控 → yaw=小Yaw反馈 → home=回零 → pitch=灵足 → peer=下板 → nav=是否在发底盘指令 */
static void LogDiag(void)
{
    static uint32_t last_ms;
    static uint8_t printed;
    const uint32_t now = double_yaw.now;
    if (printed && (uint32_t)(now - last_ms) < 1000U) return;
    printed = 1;
    last_ms = now;

    LOGINFO(
        "[gimbal] rc=%u yaw_off=%u enc=%ld home=%s "
        "peer_seen=%u peer_now=%u nav=%u act=%u go=%u",
        (unsigned)double_yaw.rc_online,
        (unsigned)double_yaw.motor.offline,
        DIAG_MRAD(double_yaw.encoder_angle),
        HomeStateName(double_yaw.home_state),
        (unsigned)double_yaw.peer_seen,
        (unsigned)double_yaw.status.seen,
        (unsigned)double_yaw.navigation.valid,
        (unsigned)double_yaw.active,
        (unsigned)(double_yaw.home_state == DOUBLE_YAW_HOME_READY ? 1 : 0));

    LOGINFO(
        "[bigyaw] on=%u st=%u home=%u rdy=%u arm=%u rel=%ld e=%ld p=%ld ff=%ld out=%ld fv=%ld tx=%u tf=%lu off=%lu fst=0x%X",
        (unsigned)big_yaw.debug.motor_online,
        (unsigned)big_yaw.debug.driver_state,
        (unsigned)big_yaw.debug.home_state,
        (unsigned)big_yaw.debug.ready,
        (unsigned)big_yaw.debug.armed,
        DIAG_MRAD(big_yaw.debug.relative_angle_rad),
        DIAG_MRAD(big_yaw.debug.angle_error_rad),
        DIAG_MRAD(big_yaw.debug.p_term_rad_s),
        DIAG_MRAD(big_yaw.debug.ff_term_rad_s),
        DIAG_MRAD(big_yaw.debug.joint_rate_target_rad_s),
        DIAG_MRAD(big_yaw.debug.joint_vel_rad_s),
        (unsigned)big_yaw.debug.tx_ok,
        (unsigned long)big_yaw.debug.tx_fail_count,
        (unsigned long)big_yaw.debug.offline_count,
        (unsigned)big_yaw.debug.last_fault_state);

    /* Pitch RC 位置闭环诊断：stick/tgt/meas 同号且中位能稳住 → 关节/MIT OK；
     * 若 tgt 固定仍慢抬头 → 非 IMU，查关节方向/重力/MIT；imu 仅作对照。 */
    LOGINFO(
        "[pitch-rc] pos=%u stick=%ld tgt=%ld meas=%ld imu=%ld imu_drv=%u",
        (unsigned)DOUBLE_YAW_PITCH_RC_POSITION_MODE,
        DIAG_MRAD(double_yaw.rc_online ?
            RemoteAxis(DOUBLE_YAW_PITCH_RC_CHANNEL) : 0.0f),
        DIAG_MRAD(double_yaw.pitch_target_joint),
        DIAG_MRAD(LingzuPitchJointPosition()),
#if PC_LINK_ENABLE
        DIAG_MRAD(double_yaw.world_pose_valid ? double_yaw.world_pose.pitch : 0.0f),
        (unsigned)double_yaw.pitch_imu_cmd_active
#else
        0L,
        0U
#endif
    );
#if PC_LINK_ENABLE
    LOGINFO(
        "[pc-pitch] mode=%u raw=%ld vel=%ld acc=%ld map=%ld ref=%ld imu=%ld rref=%ld rcmd=%ld",
        (unsigned)double_yaw.pc.command.mode,
        DIAG_MRAD(double_yaw.pc.command.pitch),
        DIAG_MRAD(double_yaw.pc.command.pitch_vel),
        DIAG_MRAD(double_yaw.pc.command.pitch_acc),
        DIAG_MRAD(DOUBLE_YAW_VISION_PITCH_SIGN * double_yaw.pc.command.pitch),
        DIAG_MRAD(double_yaw.world_pitch_output.angle_reference),
        DIAG_MRAD(double_yaw.world_pose_valid ? double_yaw.world_pose.pitch : 0.0f),
        DIAG_MRAD(double_yaw.world_pitch_output.rate_reference),
        DIAG_MRAD(double_yaw.world_pitch_output.rate_cmd));
    LOGINFO(
        "[pc-yaw] auth=%u sel=%u st=%u vld=%u age=%lu raw=%ld imu=%ld wtgt=%ld out=%ld",
        (unsigned)VisionAuthorized(),
        (unsigned)double_yaw.world_selected,
        (unsigned)double_yaw.world_output.status,
        (unsigned)double_yaw.world_output.valid,
        (unsigned long)(double_yaw.now - double_yaw.pc.command_received_ms),
        DIAG_MRAD(double_yaw.pc.command.yaw),
        DIAG_MRAD(double_yaw.world_pose_valid ? double_yaw.world_pose.yaw : 0.0f),
        DIAG_MRAD(double_yaw.world_output.world_rate_target),
        (long)double_yaw.world_output.voltage);
    {
        const float *q = double_yaw.attitude.q;
        LOGINFO(
            "[q] flu=%ld,%ld,%ld,%ld",
            DIAG_MRAD(q[0]), DIAG_MRAD(q[1]), DIAG_MRAD(q[2]), DIAG_MRAD(q[3]));
    }
    LOGINFO(
        "[nv1-ctrl] iso=%u auth=%u act=%u th=%ld gv=%ld,%ld bv=%ld,%ld",
        (unsigned)NV1_ACTUATOR_ISOLATE,
        (unsigned)double_yaw.nv1_authorized,
        (unsigned)double_yaw.nv1_active,
        DIAG_MRAD(double_yaw.nv1_theta_rad),
        (long)(double_yaw.nv1_gimbal_vx * 1000.0f),
        (long)(double_yaw.nv1_gimbal_vy * 1000.0f),
        (long)(double_yaw.nv1_base_vx * 1000.0f),
        (long)(double_yaw.nv1_base_vy * 1000.0f));
#endif

    /* 灵足收发诊断。判读顺序：
     *   1. tx_ok 不涨            → 帧压根没进邮箱
     *   2. tx_ok 涨但 rx_tot=0   → 仅确认入队，检查仲裁重发、应答、接线和电机状态
     *   3. rx_tot 涨但 rx_t2=0   → 电机在回，但不是类型2（协议理解错）
     *   4. rx_t2 涨但 pitch_off=1→ 类型2 收到了，但 motor_id 解析/索引不对
     * rx_mid 是最近一条类型2解出来的 motor_id，正常应等于 GIMBAL_DIRECT_PITCH_ID。
     * last_id 是最近一条扩展帧的原始 ExtId，十六进制打印。 */
    LOGINFO("[lingzu] tx_ok=%lu tx_busy=%lu tx_err=%lu can1_exp=%lu rx_tot=%lu rx_t2=%lu rx_mid=%lu last_id=%08lX",
        (unsigned long)LingzuTxOk, (unsigned long)LingzuTxBusy,
        (unsigned long)LingzuTxErr, (unsigned long)can1_tx_expired,
        (unsigned long)LingzuExtRxTotal,
        (unsigned long)LingzuExtRxType2, (unsigned long)LingzuExtRxMotorId,
        (unsigned long)LingzuLastExtId);
}

/* 导航故障边沿诊断：任何一拍导致 UpdateRemoteNavigation 清零小陀螺的条件成立时，
 * 在 0→非0 的上升沿立即打印一行，用来定位“小陀螺突然清零→底盘卡一下”的真正触发源。
 * mask 位：见 NavFault 枚举。不影响控制。 */
enum {
    NAVF_RC       = 1U << 0,  /* 遥控离线 */
    NAVF_MOTOR    = 1U << 1,  /* 小 Yaw GM6020 离线 */
    NAVF_TIMING   = 1U << 2,  /* 控制周期间隔超过 DOUBLE_YAW_CONTROL_MAX_GAP_MS */
    NAVF_FB       = 1U << 3,  /* 下板 0x551 反馈 seen=0 */
    NAVF_STATUS   = 1U << 4,  /* 下板状态帧 seen=0 */
    NAVF_RATE     = 1U << 5,  /* 小陀螺中底盘角速度无效/降级 */
    NAVF_HOME     = 1U << 6,  /* 回零状态非 READY */
    NAVF_NOTREADY = 1U << 7,  /* 下板 BIG_READY 缺失 */
    NAVF_TXFAIL   = 1U << 8,  /* GM6020 CAN 发送失败 */
    NAVF_COUNT    = 9U,
};

static void DiagNavFault(uint32_t mask, float spin_before)
{
    static uint32_t prev_mask;
    static uint32_t count[NAVF_COUNT];
    static uint32_t max_gap;
    if (double_yaw.elapsed_ms > max_gap && double_yaw.elapsed_ms < 100000U)
        max_gap = double_yaw.elapsed_ms;
    const uint32_t rising = mask & ~prev_mask;
    prev_mask = mask;
    if (!rising) return;
    for (uint32_t i = 0; i < NAVF_COUNT; ++i)
        if (rising & (1U << i)) count[i]++;
    LOGINFO(
        "[navfault] t=%lu mask=0x%03lX gap=%lu maxgap=%lu rc=%u moff=%u fbs=%u sts=%u "
        "fl=0x%02X home=%s mode=%u spin_mrad=%ld "
        "cnt rc/mo/ti/fb/st/ra/ho/nr/tx=%lu/%lu/%lu/%lu/%lu/%lu/%lu/%lu/%lu",
        (unsigned long)double_yaw.now, (unsigned long)mask,
        (unsigned long)double_yaw.elapsed_ms, (unsigned long)max_gap,
        (unsigned)double_yaw.rc_online, (unsigned)double_yaw.motor.offline,
        (unsigned)double_yaw.feedback.seen, (unsigned)double_yaw.status.seen,
        (unsigned)double_yaw.feedback.flags,
        HomeStateName(double_yaw.home_state),
        (unsigned)double_yaw.navigation.mode, DIAG_MRAD(spin_before),
        (unsigned long)count[0], (unsigned long)count[1], (unsigned long)count[2],
        (unsigned long)count[3], (unsigned long)count[4], (unsigned long)count[5],
        (unsigned long)count[6], (unsigned long)count[7], (unsigned long)count[8]);
}

static uint32_t NavFaultMask(void)
{
    uint32_t mask = 0U;
    if (!double_yaw.rc_online) mask |= NAVF_RC;
    if (double_yaw.motor.offline) mask |= NAVF_MOTOR;
    if (!double_yaw.timing_ok) mask |= NAVF_TIMING;
#if DOUBLE_YAW_REQUIRE_PEER
    if (!double_yaw.feedback.seen) mask |= NAVF_FB;
    if (!double_yaw.status.seen) mask |= NAVF_STATUS;
#endif
    if (!big_yaw.debug.ready) mask |= NAVF_NOTREADY;
    if (double_yaw.rc_online && !KeyboardEntryActive() &&
        switch_is_up(double_yaw.rc.rc.s[RC_SW_RIGHT]) &&
        (!(double_yaw.feedback.flags & DOUBLE_YAW_RATE_VALID) ||
         (double_yaw.feedback.flags & BIG_YAW_RATE_DEGRADED)))
        mask |= NAVF_RATE;
    return mask;
}
#define DIAG_NAV_FAULT(mask, spin) DiagNavFault((mask), (spin))
#else
#define DIAG_NAV_FAULT(mask, spin) ((void)0)
#endif

void GimbalReference(void)
{
    /* 每周期清除手动速度，自瞄、失联或未就绪时不沿用上一帧摇杆输入。 */
    double_yaw.pitch_velocity_joint = 0.0f;
    double_yaw.rc_online = RC_ReadSnapshot(&double_yaw.rc);
#if DOUBLE_YAW_DIAG_LOG
    LogDiag();
#endif
    const bool board_ok = double_yaw.status.seen;
#if DOUBLE_YAW_REQUIRE_PEER
    if (board_ok) double_yaw.peer_seen = true;
    if (double_yaw.peer_was_online && !board_ok &&
        double_yaw.home_state != DOUBLE_YAW_HOME_ERROR) {
        if (double_yaw.home_state != DOUBLE_YAW_HOME_READY)
            double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
        ResetControl();
    }
    double_yaw.peer_was_online = board_ok;
#else
    /* 上板单机测试：忽略下板从未上线或运行中掉线，不复位回零与控制状态。 */
    (void)board_ok;
#endif
#if PC_LINK_ENABLE
    PublishPcPose();
#endif

    UpdateHome();
    BigYawLocalUpdateHome(double_yaw.now);
    UpdatePitchHome();
    /* 上电初始化门控：全部完成后锁存，运行中 IMU/下板/底盘掉线不再屏蔽遥感与视觉，
     * 由各自的失效保护（链路超时、IMU 降级、底盘超时）处理。 */
    if (!double_yaw.init_complete) double_yaw.init_complete = GimbalInitComplete();
#if DOUBLE_YAW_DIAG_LOG
    DiagInitBlockers();
#endif
#if PC_LINK_ENABLE
    double_yaw.pitch_imu_cmd_active = false;
#endif
    /* 初始化/回零未完成：不吃遥控，避免 pitch/航向/底盘指令积分饱和。 */
    if (double_yaw.home_state != DOUBLE_YAW_HOME_READY) {
        DIAG_NAV_FAULT(NAVF_HOME | NavFaultMask(), double_yaw.spin_wz_output_rad_s);
        memset(&double_yaw.navigation, 0, sizeof(double_yaw.navigation));
        (void)UpdateSpinYawRate(false, 0.0f, double_yaw.dt, true);
        double_yaw.pitch_velocity_joint = 0.0f;
        double_yaw.command_valid = false;
        double_yaw.active = false;
        double_yaw.was_active = false;
#if PC_LINK_ENABLE
        /* 回中期间只做水平保持，不积分摇杆。 */
        RunManualPitchImu();
#endif
        return;
    }

    DIAG_NAV_FAULT(NavFaultMask(), double_yaw.spin_wz_output_rad_s);
    UpdateRemoteNavigation();
    if (RcInputEnabled()) UpdateManualPitchTarget();
    /* 裁判系统在线且云台 24V 供电被切断（如阵亡）时主动清零全部控制积分与斜坡；
     * 无裁判系统（BOARD_REFEREE_ONLINE==0）时放行，不影响实验室调试。 */
    const bool gimbal_power_ok =
        !double_yaw.status.seen ||
        !(double_yaw.status.flags & BOARD_REFEREE_ONLINE) ||
        (double_yaw.status.flags & BOARD_GIMBAL_POWER_ALLOWED);
    double_yaw.active =
        (!VISION_REMOTE_INTERLOCK_ENABLE || double_yaw.rc_online) &&
        !double_yaw.motor.offline &&
        big_yaw.debug.ready &&
        double_yaw.timing_ok &&
        gimbal_power_ok &&
        (!DOUBLE_YAW_REQUIRE_PEER || board_ok) &&
        (double_yaw.navigation.mode != BOARD_MODE_SPIN ||
         (double_yaw.feedback.seen &&
          (double_yaw.feedback.flags & DOUBLE_YAW_RATE_VALID) &&
          !(double_yaw.feedback.flags & BIG_YAW_RATE_DEGRADED)));
    if (!double_yaw.active) {
        ResetControl();
        return;
    }

    if (!double_yaw.was_active) {
        double_yaw.manual_heading = double_yaw.imu_yaw_angle;
        double_yaw.axis_target = double_yaw.imu_yaw_angle;
        double_yaw.big_target = big_yaw.debug.relative_angle_rad;
        double_yaw.big_yaw_rate_ff = 0.0f;
        double_yaw.chassis_rate_ff = 0.0f;
        double_yaw.big_yaw_search_hold = false;
        BigYawControllerReset(&big_yaw.ctrl);
        double_yaw.pitch_target_joint = LingzuPitchJointPosition();
        double_yaw.pitch_velocity_joint = 0.0f;
#if PC_LINK_ENABLE
        /* pitch 未回到水平前不锁当前（可能下垂的）姿态，参考保持 FLU 水平 0 让回零闭环跑完。 */
        if (double_yaw.world_pose_valid && double_yaw.pitch_home_ready) {
            double_yaw.manual_pitch_imu_ref = double_yaw.world_pose.pitch;
            double_yaw.manual_pitch_imu_ref_valid = true;
        }
        WorldPitchReset(&double_yaw.world_pitch);
#endif
        PID_clear(&double_yaw.angle_pid);
        PID_clear(&double_yaw.speed_pid);
    }

#if PC_LINK_ENABLE
    /* PC 自瞄同样要等全部初始化完成，未完成前不驱动云台。 */
    if (double_yaw.init_complete && ApplyVisionCommand()) {
        double_yaw.was_auto_target = true;
    } else
#endif
    {
#if PC_LINK_ENABLE
        if (double_yaw.was_auto_target) {
            double_yaw.manual_heading = double_yaw.imu_yaw_angle;
            double_yaw.was_auto_target = false;
            WorldYawReset(&double_yaw.world);
            memset(&double_yaw.world_output,0,sizeof(double_yaw.world_output));
            double_yaw.world_selected = false;
            double_yaw.world_alignment_valid = false;
            double_yaw.axis_target = double_yaw.imu_yaw_angle;
            PID_clear(&double_yaw.angle_pid);
            PID_clear(&double_yaw.speed_pid);
            /* 退出自瞄时 pitch 参考咬住当前 IMU，避免卡在未追到的旧 angle_ref。 */
            if (double_yaw.world_pose_valid) {
                double_yaw.manual_pitch_imu_ref = double_yaw.world_pose.pitch;
                double_yaw.manual_pitch_imu_ref_valid = true;
            }
            WorldPitchReset(&double_yaw.world_pitch);
            memset(&double_yaw.world_pitch_output, 0,
                   sizeof(double_yaw.world_pitch_output));
        }
        double_yaw.search_latched = false;
        double_yaw.search_world_goal_valid = false;
        double_yaw.search_settle_timing = false;
        double_yaw.last_visual_mode = SP_VISION_IDLE;
#endif
        /* 手动 pitch 由 IMU 闭环跟踪参考（上电为 0）。位置遥控诊断才走关节 MIT。 */
#if PC_LINK_ENABLE
        RunManualPitchImu();
#endif
        /* Positive horizontal input commands clockwise (negative yaw). */
        const bool keyboard = KeyboardEntryActive();
        const float yaw_step = !RcInputEnabled() ? 0.0f : keyboard ?
            (switch_is_down(double_yaw.rc.rc.s[RC_SW_RIGHT]) ?
             (float)double_yaw.rc.mouse.x / MOUSE_SENSITIVITY : 0.0f) :
            ManualAxis() * DOUBLE_YAW_RC_MAX_RATE * double_yaw.dt;
        const float lead_before = WrapAngle(
            double_yaw.manual_heading - double_yaw.imu_yaw_angle);
        float lead = lead_before - yaw_step;
        lead = Clamp(lead, -DOUBLE_YAW_RC_MAX_LEAD_RAD, DOUBLE_YAW_RC_MAX_LEAD_RAD);
        double_yaw.manual_heading = WrapAngle(double_yaw.imu_yaw_angle + lead);
        /* 前馈取实际航向变化率：被 ±3 rad 限幅卡住时为 0，不再按摇杆满速前馈。 */
        const float manual_rate = (double_yaw.dt > 1.0e-5f)
            ? (WrapAngle(lead - lead_before) / double_yaw.dt) : 0.0f;
        double_yaw.big_yaw_rate_ff = Clamp(
            manual_rate, -BIG_YAW_RATE_FF_MAX_RAD_S, BIG_YAW_RATE_FF_MAX_RAD_S);
        double_yaw.speed_feedforward = 0.0f;
        double_yaw.current_feedforward = 0.0f;
#if !PC_LINK_ENABLE
        /* PC 构建由 RunManualPitchImu 的 IMU 力矩独占；这里再写会覆盖。 */
        LingzuPitchSetTorqueFeedforward(GIMBAL_PITCH_MOTION_TORQUE_FF);
#endif
        AllocateTargets(double_yaw.manual_heading);
        double_yaw.command_valid = true;
    }
#if PC_LINK_ENABLE
    /* 手动和自瞄都按小 Yaw 编码器归中。SEARCH 锁存扫描角时不覆盖。 */
    UpdateBigYawTarget(double_yaw.search_latched && !double_yaw.world_selected);
#else
    UpdateBigYawTarget(false);
    double_yaw.command_valid = true;
#endif
    double_yaw.was_active = true;
}

/**
 * @brief          计算云台控制量（控制器）
 * @param[in]      none
 * @retval         none
 * @note           1. 小 Yaw：回中态做速度闭环，激活态做位置+速度级联闭环；
 *                 2. 末端机械限位保护，仅允许向中位退回；
 */
void GimbalConsole(void)
{
    if (double_yaw.home_state == DOUBLE_YAW_HOME_CENTER) {
        /* 回中态：GM6020 motor_speed 为整数 RPM 量化，用温和比例 + 平滑积分破静摩擦 + 输出斜率限幅。 */
        const float dt = fmaxf(double_yaw.dt, 0.001f);
        const float speed_target = Clamp(-DOUBLE_YAW_HOME_KP * double_yaw.encoder_angle,
            -DOUBLE_YAW_HOME_MAX_RATE, DOUBLE_YAW_HOME_MAX_RATE);
        const float speed_err = speed_target - double_yaw.motor_speed;
        /* 已进容差内或目标速度换向（过零）时清积分，避免越过中位反冲。 */
        if (fabsf(double_yaw.encoder_angle) <= DOUBLE_YAW_HOME_TOLERANCE_RAD ||
            double_yaw.speed_pid.Iout * speed_target < 0.0f) {
            double_yaw.speed_pid.Iout = 0.0f;
        } else {
            double_yaw.speed_pid.Iout = Clamp(
                double_yaw.speed_pid.Iout + DOUBLE_YAW_HOME_SPEED_KI_S * speed_err * dt,
                -DOUBLE_YAW_HOME_SPEED_IOUT_MAX, DOUBLE_YAW_HOME_SPEED_IOUT_MAX);
        }
        const float raw_out = Clamp(
            DOUBLE_YAW_HOME_SPEED_KP * speed_err + double_yaw.speed_pid.Iout,
            -DOUBLE_YAW_VOLTAGE_MAX, DOUBLE_YAW_VOLTAGE_MAX);
        const float max_dv = DOUBLE_YAW_HOME_OUTPUT_SLEW * dt;
        double_yaw.output += Clamp(raw_out - double_yaw.output, -max_dv, max_dv);
        double_yaw.output = Clamp(
            double_yaw.output, -DOUBLE_YAW_VOLTAGE_MAX, DOUBLE_YAW_VOLTAGE_MAX);
    }
#if PC_LINK_ENABLE
    else if (double_yaw.active && double_yaw.world_selected) {
        /* 世界系电压指令限斜率，抑制进自瞄/换目标时的 6020 咔哒。 */
        float v = double_yaw.world_output.valid ? double_yaw.world_output.voltage : 0.0f;
        const float dt = fmaxf(double_yaw.dt, 0.001f);
        const float max_dv = 250000.0f * dt;
        const float dv = v - double_yaw.output;
        if (dv > max_dv) v = double_yaw.output + max_dv;
        else if (dv < -max_dv) v = double_yaw.output - max_dv;
        double_yaw.output = v;
    }
#endif
    else if (double_yaw.active) {
        /* 激活态：axis_target 以限速斜坡逼近 small_target，再做位置环+速度环级联。 */
        const float max_step = DOUBLE_YAW_REFERENCE_SLEW * double_yaw.dt;
        const float target_error = WrapAngle(
            double_yaw.small_target - double_yaw.axis_target);
        double_yaw.axis_target += Clamp(target_error, -max_step, max_step);   // 目标角限速平滑
        double_yaw.axis_target = WrapAngle(double_yaw.axis_target);
        const float wrapped_axis_target = double_yaw.imu_yaw_angle +
            WrapAngle(double_yaw.axis_target - double_yaw.imu_yaw_angle);
        /* v_ref = PIDpos + kv * yaw_vel */
        float speed_target = PID_calc(&double_yaw.angle_pid,
            double_yaw.imu_yaw_angle, wrapped_axis_target) +
            double_yaw.speed_feedforward;
        speed_target = Clamp(speed_target, -DOUBLE_YAW_SPEED_MAX, DOUBLE_YAW_SPEED_MAX);
        /* 编码器已经在限位上时，不再往外要速度，并清掉往外的速度环积分。 */
        if (double_yaw.encoder_angle >= DOUBLE_YAW_SMALL_LIMIT_RAD) {
            if (speed_target > 0.0f) speed_target = 0.0f;
            if (double_yaw.speed_pid.Iout > 0.0f) double_yaw.speed_pid.Iout = 0.0f;
        } else if (double_yaw.encoder_angle <= -DOUBLE_YAW_SMALL_LIMIT_RAD) {
            if (speed_target < 0.0f) speed_target = 0.0f;
            if (double_yaw.speed_pid.Iout < 0.0f) double_yaw.speed_pid.Iout = 0.0f;
        }
        /* I_cmd = PIDvel + ka * yaw_acc */
        double_yaw.output = PID_calc(
            &double_yaw.speed_pid, double_yaw.imu_yaw_rate, speed_target) +
            double_yaw.current_feedforward;
        double_yaw.output = Clamp(double_yaw.output,
            -DOUBLE_YAW_VOLTAGE_MAX, DOUBLE_YAW_VOLTAGE_MAX);
    } else {
        /* 未激活/回零未完成：输出清零并清除 PID 积分，避免重启时突跳。 */
        double_yaw.output = 0.0f;
        double_yaw.current_feedforward = 0.0f;
        PID_clear(&double_yaw.angle_pid);
        PID_clear(&double_yaw.speed_pid);
    }

    /* 不依赖融合角的最后一道机械限位，仍允许向中位退回。 */
    if ((double_yaw.encoder_angle >= DOUBLE_YAW_SMALL_LIMIT_RAD && double_yaw.output > 0.0f) ||
        (double_yaw.encoder_angle <= -DOUBLE_YAW_SMALL_LIMIT_RAD && double_yaw.output < 0.0f)) {
        double_yaw.output = 0.0f;                    // 到达软限位且输出方向朝越界侧，则切断输出
        double_yaw.current_feedforward = 0.0f;
        PID_clear(&double_yaw.speed_pid);
    }

    /* 上板本地大 Yaw（CAN2 DM-J4310）速度指令解算。 */
    big_yaw.debug.command_valid = double_yaw.command_valid;
    big_yaw.motor.set.vel = 0.0f;
    if (big_yaw.debug.home_state == BIG_YAW_HOME_CENTER) {
        big_yaw.debug.armed = false;
        /* 回零采用连续软死区 + 加速度斜坡，消除 3° 边界 0↔0.21 rad/s 硬台阶震荡。 */
        const float eff_err = BigYawApplySoftDeadband(
            -big_yaw.debug.relative_angle_rad, BIG_YAW_HOME_TOLERANCE_RAD);
        const float target_rate = Clamp(
            BIG_YAW_HOME_KP * eff_err,
            -BIG_YAW_HOME_MAX_RATE_RAD_S, BIG_YAW_HOME_MAX_RATE_RAD_S);
        const bool is_braking =
            (big_yaw.ctrl.last_rate_cmd_rad_s > 0.0f &&
             target_rate < big_yaw.ctrl.last_rate_cmd_rad_s) ||
            (big_yaw.ctrl.last_rate_cmd_rad_s < 0.0f &&
             target_rate > big_yaw.ctrl.last_rate_cmd_rad_s);
        const float slew = is_braking ? BIG_YAW_DECEL_MAX_RAD_S2 : BIG_YAW_ACCEL_MAX_RAD_S2;
        const float max_dv = slew * fmaxf(double_yaw.dt, 0.001f);
        const float home_rate = Clamp(
            big_yaw.ctrl.last_rate_cmd_rad_s +
                Clamp(target_rate - big_yaw.ctrl.last_rate_cmd_rad_s, -max_dv, max_dv),
            -BIG_YAW_HOME_MAX_RATE_RAD_S, BIG_YAW_HOME_MAX_RATE_RAD_S);
        big_yaw.ctrl.last_rate_cmd_rad_s = home_rate;
        big_yaw.ctrl.ff_lpf_rad_s = 0.0f;
        big_yaw.debug.joint_rate_target_rad_s = home_rate;
        big_yaw.motor.set.vel = BIG_YAW_MOTOR_SIGN * home_rate;
    } else if (double_yaw.active && double_yaw.command_valid && big_yaw.debug.ready) {
        big_yaw.debug.armed = true;
        const bool is_search = double_yaw.big_yaw_search_hold;
        const float angle_error = is_search
            ? WrapAngle(double_yaw.big_target - big_yaw.debug.relative_angle_rad)
            : double_yaw.encoder_angle;
        big_yaw.debug.target_rad = big_yaw.debug.accumulated_angle_rad + angle_error;
        big_yaw.debug.reference_rad = big_yaw.debug.target_rad;
        const float out_rate = BigYawStepControl(
            &big_yaw.ctrl,
            angle_error,
            is_search ? 0.0f : double_yaw.big_yaw_rate_ff,
            double_yaw.chassis_rate_ff,
            double_yaw.dt,
            !is_search,
            &big_yaw.debug);
        big_yaw.motor.set.vel = BIG_YAW_MOTOR_SIGN * out_rate;
    } else {
        big_yaw.debug.armed = false;
        BigYawControllerReset(&big_yaw.ctrl);
        big_yaw.debug.target_rad = big_yaw.debug.accumulated_angle_rad;
        big_yaw.debug.reference_rad = big_yaw.debug.accumulated_angle_rad;
        big_yaw.debug.angle_error_rad = 0.0f;
        big_yaw.debug.p_term_rad_s = 0.0f;
        big_yaw.debug.d_term_rad_s = 0.0f;
        big_yaw.debug.ff_term_rad_s = 0.0f;
        big_yaw.debug.pid_raw_rad_s = 0.0f;
        big_yaw.debug.joint_rate_target_rad_s = 0.0f;
        big_yaw.debug.follow_hold = false;
        big_yaw.debug.rate_limited = false;
    }
    big_yaw.debug.motor_rate_target_rad_s = big_yaw.motor.set.vel;
}

/**
 * @brief          下发云台控制量
 * @param[in]      none
 * @retval         none
 * @note           1. 小 Yaw：DJI 电调电流指令通过 CAN 直接发送；
 *                 2. Pitch uses the EL05 motion handshake and calibrated homing.
 *                 3. 下板：发布导航速度与大 Yaw 目标航向控制快照。
 */
#if PC_LINK_ENABLE
/* 视觉发弹门控帧龄放宽到 80ms，避免 30Hz 偶发抖动导致拨弹盘频繁启停与卡弹宽限期复位；
 * 切档/急停/mode!=2 仍在下一个 2ms 周期立即停火。 */
#ifndef DOUBLE_YAW_VISION_FIRE_MAX_AGE_MS
#define DOUBLE_YAW_VISION_FIRE_MAX_AGE_MS 80U
#endif
typedef struct {
    bool allowed;
    uint32_t gimbal_now_ms;
    uint32_t command_received_ms;
} GimbalVisionFireSnapshot_t;
static GimbalVisionFireSnapshot_t vision_fire_snapshot;

static bool ComputeGimbalVisionFireAllowed(void)
{
    /* 仅左上允许视觉开火；左中跟随不发弹，左下纯遥控时即使 mode=2 也返回 false。 */
    const bool stick_fire_ok = !VISION_REMOTE_INTERLOCK_ENABLE ||
        (RcInputEnabled() && switch_is_up(double_yaw.rc.rc.s[RC_SW_LEFT]));
    return stick_fire_ok && double_yaw.init_complete && double_yaw.active &&
        double_yaw.world_selected && double_yaw.world_output.fire_allowed &&
        double_yaw.pc.command_valid &&
        double_yaw.pc.command.mode == SP_VISION_AIM_FIRE &&
        (uint32_t)(double_yaw.now - double_yaw.pc.command_received_ms) <
            DOUBLE_YAW_VISION_FIRE_MAX_AGE_MS;
}
#endif

void GimbalSendCmd(void)
{
    /* 小 Yaw 使用 4 电机分组发送，先按 ID 定位到对应槽位写入电流指令。 */
    int16_t slots[4] = {0};
#if FF_ACC_SIGN_TEST_ENABLE || FF_VEL_SIGN_TEST_ENABLE
    int16_t ff_yaw_slot = 0;
    bool ff_test_own = false;
#if FF_ACC_SIGN_TEST_ENABLE
    if (!ff_test_own) ff_test_own = FfAccSignTestControlStep(&ff_yaw_slot);
#endif
#if FF_VEL_SIGN_TEST_ENABLE
    if (!ff_test_own) ff_test_own = FfVelSignTestControlStep(&ff_yaw_slot);
#endif
    if (ff_test_own)
        slots[(DOUBLE_YAW_SMALL_ID - 1U) % 4U] = ff_yaw_slot;
    else
#endif
    {
        slots[(DOUBLE_YAW_SMALL_ID - 1U) % 4U] =
            (int16_t)(DOUBLE_YAW_SMALL_DIRECTION * double_yaw.output);
    }
    /* ID<=4 用 0x1FF(电调组1)，ID>4 用 0x2FF(电调组2)，一次性下发 4 槽电流。 */
    const HAL_StatusTypeDef motor_tx = CanCmdDjiMotorChecked(
        DOUBLE_YAW_SMALL_CAN, DOUBLE_YAW_SMALL_ID <= 4U ? 0x1FFU : 0x2FFU,
        slots[0], slots[1], slots[2], slots[3]);
    if (motor_tx != HAL_OK) {
#if DOUBLE_YAW_DIAG_LOG
        {
            static uint32_t txfail_count;
            txfail_count++;
            LOGINFO("[navfault] t=%lu TXFAIL mask=0x%03lX ret=%d cnt_tx=%lu spin_mrad=%ld",
                    (unsigned long)double_yaw.now, (unsigned long)NAVF_TXFAIL,
                    (int)motor_tx, (unsigned long)txfail_count,
                    DIAG_MRAD(double_yaw.spin_wz_output_rad_s));
        }
#endif
        /* 单次 CAN 失败不永久 ERROR：回中退回 WAIT 重试，避免整机卡死。 */
        if (double_yaw.home_state == DOUBLE_YAW_HOME_CENTER ||
            double_yaw.home_state == DOUBLE_YAW_HOME_ERROR)
            double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
        ResetControl();
        double_yaw.command_valid = false;   // 撤销大 Yaw 目标指令
        double_yaw.navigation.valid = false; // 撤销导航速度发布
        PID_clear(&double_yaw.speed_pid);
    }

#if FF_ACC_SIGN_TEST_ENABLE || FF_VEL_SIGN_TEST_ENABLE
    if (ff_test_own) {
        /* pitch/yaw 已由 app_test/ff_*_sign_test.c 接管（须整块 else，避免只绑首句）。 */
    } else
#endif
    {
#if PITCH_LIMIT_TEST_ENABLE
        /* 机械限位标定：旁路正常 pitch 控制，被动读编码器极值。 */
        PitchLimitTestControlStep();
#else
        /* Pitch：IMU EKF 外环 + MPC/遥控参考；MIT 仅执行。无有效姿态时退回关节目标。 */
        LingzuPitchSetLinkOnline(true);
        /* 姿态无效时关节环保持上电位置，避免用编码器零点代替 IMU 水平。 */
        {
            static bool pitch_joint_synced;
            if (!LingzuPitchMitReady()) {
                pitch_joint_synced = false;
            } else if (!pitch_joint_synced) {
                double_yaw.pitch_target_joint = LingzuPitchJointPosition();
                pitch_joint_synced = true;
            }
        }
#if PC_LINK_ENABLE
        {
            static float sent_rate_cmd;
            static float sent_torque_ff;
            static bool pitch_cmd_slew_init;
            if (double_yaw.pitch_imu_cmd_active &&
                double_yaw.world_pitch_output.valid) {
                /* 掉回关节环时保持 IMU 已经到达的位置，而不是上电时的下垂角。 */
                double_yaw.pitch_target_joint = LingzuPitchJointPosition();
                /* rate/tff 再限一次斜率，避免进自瞄或目标跳变时 EL05 咔哒。 */
                float rate_cmd = double_yaw.world_pitch_output.rate_cmd;
                float torque_ff = double_yaw.world_pitch_output.torque_ff;
                const float dt = fmaxf(double_yaw.dt, 0.001f);
                const float max_dr = 35.0f * dt;
                const float max_dtq = 10.0f * dt;
                if (!pitch_cmd_slew_init) {
                    sent_rate_cmd = rate_cmd;
                    sent_torque_ff = torque_ff;
                    pitch_cmd_slew_init = true;
                } else {
                    const float dr = rate_cmd - sent_rate_cmd;
                    if (dr > max_dr) rate_cmd = sent_rate_cmd + max_dr;
                    else if (dr < -max_dr) rate_cmd = sent_rate_cmd - max_dr;
                    const float dq = torque_ff - sent_torque_ff;
                    if (dq > max_dtq) torque_ff = sent_torque_ff + max_dtq;
                    else if (dq < -max_dtq) torque_ff = sent_torque_ff - max_dtq;
                }
                sent_rate_cmd = rate_cmd;
                sent_torque_ff = torque_ff;
                LingzuPitchSetImuTrack(double_yaw.world_pitch_output.imu_error,
                                       rate_cmd, torque_ff);
            } else {
                pitch_cmd_slew_init = false;
                LingzuPitchClearImuTrack();
                LingzuPitchSetJointTarget(double_yaw.pitch_target_joint);
                LingzuPitchSetJointVelocity(double_yaw.pitch_velocity_joint);
            }
        }
#else
        LingzuPitchClearImuTrack();
        LingzuPitchSetJointTarget(double_yaw.pitch_target_joint);
        LingzuPitchSetJointVelocity(double_yaw.pitch_velocity_joint);
#endif
        LingzuPitchStep(true, true,
            double_yaw.rc_online ? double_yaw.rc.rc.ch[DOUBLE_YAW_PITCH_RC_CHANNEL] : 0);
#endif
    }

    /* 上板 CAN2 直控大 Yaw DM-J4310 速度/使能下发。 */
    BigYawLocalSendCmd(double_yaw.now);

    /* 只发布底盘导航快照；0x550 编码、序号和实际 CAN2 发送由通信任务负责。 */
    BoardLinkPublishNavigation(&double_yaw.navigation);   // 底盘系导航速度 → 下板
    BoardUpperState_t state = {
        .small_yaw_angle_rad = double_yaw.encoder_angle,
        .pitch_angle_rad = LingzuPitchJointPosition(),
        .valid = !double_yaw.motor.offline,
    };
    if (LingzuPitchOnline()) state.flags |= UPPER_PITCH_ONLINE;
#if PC_LINK_ENABLE
    const GimbalVisionFireSnapshot_t fire_snap = {
        .allowed = ComputeGimbalVisionFireAllowed(),
        .gimbal_now_ms = double_yaw.now,
        .command_received_ms = double_yaw.pc.command_received_ms,
    };
    if (fire_snap.allowed) state.flags |= UPPER_AUTO_AIM_ACTIVE;
#endif
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    upper_state_snapshot = state;
#if PC_LINK_ENABLE
    vision_fire_snapshot = fire_snap;
#endif
    __set_PRIMASK(mask);
#if PC_LINK_ENABLE
    PublishWorldTrace(motor_tx==HAL_OK);
#endif
}

bool GimbalVisionFireAllowed(void)
{
#if PC_LINK_ENABLE
    GimbalVisionFireSnapshot_t snap;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    snap = vision_fire_snapshot;
    __set_PRIMASK(mask);

    const uint32_t now = HAL_GetTick();
    return snap.allowed &&
        (uint32_t)(now - snap.command_received_ms) < DOUBLE_YAW_VISION_FIRE_MAX_AGE_MS &&
        (uint32_t)(now - snap.gimbal_now_ms) <= DOUBLE_YAW_CONTROL_MAX_GAP_MS;
#else
    return false;
#endif
}

float GetGimbalDeltaYawMid(void)
{
    return double_yaw.encoder_angle;
}

bool GetGimbalInitJudgeReturn(void)
{
    return double_yaw.home_state == DOUBLE_YAW_HOME_READY;
}

float CmdGimbalJointState(uint8_t axis)
{
    if (axis == AX_YAW) return double_yaw.encoder_angle;
    if (axis == AX_PITCH) return LingzuPitchJointPosition();
    return 0.0f;
}

float GetGimbalPitchMotorPosition(void)
{
    return LingzuPitchMotorPosition();
}

#elif (GIMBAL_TYPE == GIMBAL_DOUBLE_YAW) && (ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS)

/* ==================== 下板双 Yaw 桥接模块 ====================
 * 大 Yaw DM-J4310 已迁至上板 CAN2 直控；下板不再访问 DM4310，
 * 仅周期读取底盘 IMU 角速度并经 CAN2 上报给上板做小陀螺反向前馈。 */
#include "gimbal_yaw_double.h"

#include <string.h>

#include "chassis.h"
#include "dual_yaw_can.h"
#include "stm32f4xx_hal.h"

static GimbalYawDoubleDebug_t debug;

bool GimbalYawDoubleReadDebug(GimbalYawDoubleDebug_t *out)
{
    if (out == NULL) return false;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = debug;
    __set_PRIMASK(mask);
    return debug.initialized;
}

float GetGimbalDeltaYawMid(void)
{
    /* 平移坐标旋转已由上板用本地大 Yaw + 小 Yaw 角度完成，下板底盘直接使用底盘系速度。 */
    return 0.0f;
}

bool GetGimbalInitJudgeReturn(void)
{
    return BoardLinkPeerOnline();
}

float CmdGimbalJointState(uint8_t axis)
{
    (void)axis;
    return 0.0f;
}

void GimbalInit(void)
{
    memset(&debug, 0, sizeof(debug));
    debug.initialized = true;
    debug.configured = false;
    debug.tx_ok = true;
    debug.home_state = BIG_YAW_HOME_READY;
}

void GimbalObserver(void)
{
    const uint32_t now = HAL_GetTick();
    ChassisYawRateEstimate_t rate = {0};
    const bool rate_valid = ChassisReadYawRateEstimate(&rate);

    debug.last_update_ms = now;
    debug.peer_online = BoardLinkPeerOnline();
    if (debug.peer_online) debug.peer_seen = true;
    debug.imu_ready = rate_valid && !(rate.flags & CHASSIS_YAW_RATE_DEGRADED);
    debug.chassis_rate_rad_s = rate_valid ? rate.yaw_rate_rad_s : 0.0f;
    debug.platform_rate_rad_s = debug.chassis_rate_rad_s;
    debug.ready = debug.peer_online;

    BigYawFeedback_t feedback = {
        .chassis_rate_rad_s = debug.chassis_rate_rad_s,
        .relative_angle_rad = 0.0f,
        .platform_rate_rad_s = debug.platform_rate_rad_s,
        .sample_ms = now,
    };
    /* 大 Yaw 已迁上板：本帧只作底盘角速度遥测。VALID 表示帧有效；不再置 MOTOR_ONLINE。 */
    feedback.flags |= BIG_YAW_FEEDBACK_VALID;
    if (rate_valid) feedback.flags |= BIG_YAW_RATE_VALID;
    if (rate.flags & CHASSIS_YAW_RATE_DEGRADED)
        feedback.flags |= BIG_YAW_RATE_DEGRADED;
    if (rate.flags & CHASSIS_YAW_RATE_DISAGREE)
        feedback.flags |= BIG_YAW_RATE_DISAGREE;
    if (debug.ready) feedback.flags |= BIG_YAW_READY;
    BoardLinkPublishBigYawFeedback(&feedback);
}

void GimbalSetMode(void)
{
}

void GimbalReference(void)
{
}

void GimbalConsole(void)
{
}

void GimbalSendCmd(void)
{
}

#endif  // (GIMBAL_TYPE == GIMBAL_DOUBLE_YAW) && ROBOT_BOARD_ROLE
