/* 下板专用大 Yaw 控制器：当 GIMBAL_TYPE == GIMBAL_DOUBLE_YAW 时已由 double_yaw_control.c 条件编译接管。 */
#include "robot_param.h"

#if GIMBAL_YAW_DOUBLE_ENABLE && (GIMBAL_TYPE != GIMBAL_NONE) && (GIMBAL_TYPE != GIMBAL_DOUBLE_YAW)

#include "gimbal_yaw_double.h"

#include <math.h>
#include <string.h>

#include "CAN_cmd_damiao.h"
#include "CAN_receive.h"
#include "IMU.h"
#include "chassis.h"
#include "dual_yaw_can.h"
#include "macro_typedef.h"
#include "motor.h"
#include "bsp_log.h"

/* 下板大 Yaw 诊断日志：1 Hz。只读状态、不参与控制；稳定后置 0 即可消失。 */
#ifndef BIG_YAW_DIAG_LOG
#define BIG_YAW_DIAG_LOG 1
#endif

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

static Motor_s big_yaw_motor;
static GimbalYawDoubleDebug_t debug;
static bool encoder_seen;
static bool control_active;
static bool peer_was_online;
static float previous_motor_position;
static uint32_t last_control_ms;
static uint32_t last_state_command_ms;
static uint32_t home_started_ms;
static uint32_t home_settled_ms;

static float WrapAngle(float value)
{
    return remainderf(value, 2.0f * M_PI);
}

static float Limit(float value, float maximum)
{
    return fmaxf(-maximum, fminf(value, maximum));
}

bool GimbalYawDoubleReadDebug(GimbalYawDoubleDebug_t *out)
{
    if (out == NULL) return false;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = debug;
    __set_PRIMASK(mask);
    return debug.initialized;
}

/* chassis_omni 会在接口外乘 CHASSIS_GIMBAL_YAW_SIGN，兼容原接口。 */
float GetGimbalDeltaYawMid(void)
{
    return debug.relative_angle_rad / CHASSIS_GIMBAL_YAW_SIGN;
}

bool GetGimbalInitJudgeReturn(void)
{
    return debug.ready && debug.command_valid;
}

float CmdGimbalJointState(uint8_t axis)
{
    return axis == AX_YAW ? debug.relative_angle_rad : 0.0f;
}

void GimbalInit(void)
{
    memset(&big_yaw_motor, 0, sizeof(big_yaw_motor));
    memset(&debug, 0, sizeof(debug));

    MotorInit(&big_yaw_motor, BIG_YAW_ID, BIG_YAW_CAN, DM_4310,
              BIG_YAW_DIRECTION, BIG_YAW_REDUCTION_RATIO, DM_MODE_SPEED);

    debug.initialized = true;
    debug.configured = BIG_YAW_OUTPUT_ENABLE != 0;
    debug.tx_ok = true;
    encoder_seen = false;
    control_active = false;
    peer_was_online = false;
    previous_motor_position = 0.0f;
    last_control_ms = HAL_GetTick();
    last_state_command_ms = last_control_ms - BIG_YAW_STATE_COMMAND_PERIOD_MS;
    home_started_ms = last_control_ms;
    home_settled_ms = last_control_ms;
}

void GimbalObserver(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    GetMotorMeasure(&big_yaw_motor);
    __set_PRIMASK(mask);

    debug.motor_online = !big_yaw_motor.offline &&
        isfinite(big_yaw_motor.fdb.pos) && isfinite(big_yaw_motor.fdb.vel);
    debug.driver_state = big_yaw_motor.fdb.state;

    if (debug.motor_online) {
        if (!encoder_seen) {
            debug.accumulated_angle_rad = BIG_YAW_MOTOR_SIGN *
                (big_yaw_motor.fdb.pos - BIG_YAW_MECHANICAL_ZERO_XOUT_RAD);
            encoder_seen = true;
        } else {
            /* DM 位置反馈在协议量程端点回绕，使用最短增量累计多圈角。 */
            debug.accumulated_angle_rad += BIG_YAW_MOTOR_SIGN *
                remainderf(big_yaw_motor.fdb.pos - previous_motor_position,
                           DM_P_MAX - DM_P_MIN);
        }
        previous_motor_position = big_yaw_motor.fdb.pos;
    }

    debug.relative_angle_rad = WrapAngle(debug.accumulated_angle_rad);
    ChassisYawRateEstimate_t rate = {0};
    const bool rate_valid = ChassisReadYawRateEstimate(&rate);
    debug.imu_ready = rate_valid &&
        !(rate.flags & CHASSIS_YAW_RATE_DEGRADED);
    debug.peer_online = BoardLinkPeerOnline();
    if (debug.peer_online) debug.peer_seen = true;

    if (peer_was_online && !debug.peer_online &&
        debug.home_state != BIG_YAW_HOME_ERROR) {
        debug.home_state = BIG_YAW_HOME_WAIT;
        debug.command_valid = false;
        control_active = false;
    }
    peer_was_online = debug.peer_online;

    if (rate_valid) {
        debug.chassis_rate_rad_s = rate.yaw_rate_rad_s;
        debug.platform_rate_rad_s =
            debug.chassis_rate_rad_s +
            (debug.motor_online ? BIG_YAW_MOTOR_SIGN * big_yaw_motor.fdb.vel : 0.0f);
    } else {
        debug.chassis_rate_rad_s = 0.0f;
        debug.platform_rate_rad_s = 0.0f;
    }

    debug.ready = debug.configured && debug.motor_online &&
        debug.peer_online && big_yaw_motor.fdb.state == DM_STATE_ENABLE &&
        debug.home_state == BIG_YAW_HOME_READY;

    BigYawFeedback_t feedback = {
        .chassis_rate_rad_s = debug.chassis_rate_rad_s,
        .relative_angle_rad = debug.relative_angle_rad,
        .platform_rate_rad_s = debug.platform_rate_rad_s,
        .sample_ms = HAL_GetTick()
    };
    if (debug.motor_online) feedback.flags |= BIG_YAW_MOTOR_ONLINE;
    if (debug.motor_online) feedback.flags |= BIG_YAW_FEEDBACK_VALID;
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
    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed_ms = now - last_control_ms;
    last_control_ms = now;
    debug.last_update_ms = now;
    debug.timing_ok = elapsed_ms > 0U && elapsed_ms <= BIG_YAW_CONTROL_MAX_GAP_MS;

    BigYawCommand_t command = {0};
    debug.command_valid = BoardLinkGetBigYawCommand(&command);

#if BIG_YAW_DIAG_LOG
    /* 放在所有 return 之前，保证任何状态下都有输出。
     * peer=0 时回零根本不会开始（local_ready 含 peer_online），这是最常见的一种“大Yaw不动”。 */
    {
        static uint32_t last_log_ms;
        static uint8_t printed;
        if (!printed || (uint32_t)(now - last_log_ms) >= 1000U) {
            printed = 1;
            last_log_ms = now;
            LOGINFO(
                "[bigyaw] motor=%u imu=%u peer=%u cmd=%u st=%u home=%u fault=%u "
                "rel=%ld z=%ld target=%ld ready=%u arm=%u tx=%u",
                (unsigned)debug.motor_online, (unsigned)debug.imu_ready,
                (unsigned)debug.peer_online, (unsigned)debug.command_valid,
                (unsigned)debug.driver_state, (unsigned)debug.home_state,
                (unsigned)debug.home_fault,
                (long)(debug.relative_angle_rad * 1000.0f),
                (long)(debug.accumulated_angle_rad * 1000.0f),
                (long)(debug.target_rad * 1000.0f),
                (unsigned)debug.ready, (unsigned)debug.armed, (unsigned)debug.tx_ok);
        }
    }
#endif

    if (!debug.configured) {
        big_yaw_motor.set.vel = 0.0f;
        debug.armed = false;
        control_active = false;
        return;
    }

    if (debug.home_state != BIG_YAW_HOME_READY) {
        const bool local_ready = debug.motor_online &&
            debug.peer_online && big_yaw_motor.fdb.state == DM_STATE_ENABLE &&
            debug.timing_ok;

        debug.armed = false;
        control_active = false;
        big_yaw_motor.set.vel = 0.0f;

        if (debug.home_state != BIG_YAW_HOME_ERROR) {
            if (!local_ready) {
                debug.home_state = BIG_YAW_HOME_WAIT;
            } else {
                if (debug.home_state == BIG_YAW_HOME_WAIT) {
                    debug.home_state = BIG_YAW_HOME_CENTER;
                    home_started_ms = now;
                    home_settled_ms = now;
                }

                if (fabsf(debug.relative_angle_rad) > BIG_YAW_HOME_TOLERANCE_RAD ||
                    fabsf(big_yaw_motor.fdb.vel) > BIG_YAW_HOME_STOP_RATE_RAD_S) {
                    home_settled_ms = now;
                }

                if ((uint32_t)(now - home_started_ms) >= BIG_YAW_HOME_TIMEOUT_MS) {
                    debug.home_state = BIG_YAW_HOME_ERROR;
                    debug.home_fault = 1U;
                } else if ((uint32_t)(now - home_settled_ms) >= BIG_YAW_HOME_SETTLE_MS) {
                    debug.home_state = BIG_YAW_HOME_READY;
                } else if (fabsf(debug.relative_angle_rad) > BIG_YAW_HOME_TOLERANCE_RAD) {
                    big_yaw_motor.set.vel = BIG_YAW_MOTOR_SIGN *
                        Limit(-BIG_YAW_HOME_KP * debug.relative_angle_rad,
                              BIG_YAW_HOME_MAX_RATE_RAD_S);
                }
            }
        }

        debug.motor_rate_target_rad_s = big_yaw_motor.set.vel;
        return;
    }

    debug.armed = debug.ready && debug.command_valid && debug.timing_ok;
    big_yaw_motor.set.vel = 0.0f;

    if (debug.armed) {
        if (!control_active) debug.reference_rad = debug.accumulated_angle_rad;
        debug.target_rad = debug.accumulated_angle_rad +
            WrapAngle(command.relative_target_rad - debug.relative_angle_rad);
        debug.reference_rad += Limit(debug.target_rad - debug.reference_rad,
            BIG_YAW_REFERENCE_RATE_RAD_S * elapsed_ms * 0.001f);
        debug.joint_rate_target_rad_s = Limit(
            BIG_YAW_ANGLE_KP * (debug.reference_rad - debug.accumulated_angle_rad),
            BIG_YAW_SPEED_MAX_RAD_S);
        big_yaw_motor.set.vel = BIG_YAW_MOTOR_SIGN * debug.joint_rate_target_rad_s;
    } else {
        debug.target_rad = debug.accumulated_angle_rad;
        debug.reference_rad = debug.accumulated_angle_rad;
        debug.joint_rate_target_rad_s = 0.0f;
    }

    debug.motor_rate_target_rad_s = big_yaw_motor.set.vel;
    control_active = debug.armed;
}

void GimbalSendCmd(void)
{
    const uint32_t now = HAL_GetTick();
    const bool driver_fault = debug.motor_online &&
        big_yaw_motor.fdb.state != DM_STATE_ENABLE &&
        big_yaw_motor.fdb.state != DM_STATE_DISABLE;
    const bool allow_driver = debug.configured && debug.peer_online && !driver_fault;

    debug.tx_ok = true;

    if (!allow_driver) {
        big_yaw_motor.set.vel = 0.0f;
        if (debug.motor_online && big_yaw_motor.fdb.state == DM_STATE_ENABLE)
            debug.tx_ok = DmSpeedCtrlChecked(&big_yaw_motor) == HAL_OK;
        if ((uint32_t)(now - last_state_command_ms) >=
            BIG_YAW_STATE_COMMAND_PERIOD_MS) {
            debug.tx_ok = (DmDisableChecked(&big_yaw_motor) == HAL_OK) && debug.tx_ok;
            last_state_command_ms = now;
        }
    } else if (!debug.motor_online ||
               big_yaw_motor.fdb.state == DM_STATE_DISABLE) {
        /* 无反馈时仍发送零速和周期使能帧，打破首次启动闭锁。 */
        big_yaw_motor.set.vel = 0.0f;
        debug.tx_ok = DmSpeedCtrlChecked(&big_yaw_motor) == HAL_OK;
        if ((uint32_t)(now - last_state_command_ms) >=
            BIG_YAW_STATE_COMMAND_PERIOD_MS) {
            debug.tx_ok = (DmEnableChecked(&big_yaw_motor) == HAL_OK) && debug.tx_ok;
            last_state_command_ms = now;
        }
    } else {
        debug.tx_ok = DmSpeedCtrlChecked(&big_yaw_motor) == HAL_OK;
    }

    if (!debug.tx_ok) {
        debug.armed = false;
        control_active = false;
        if (debug.home_state == BIG_YAW_HOME_CENTER) {
            debug.home_state = BIG_YAW_HOME_ERROR;
            debug.home_fault = 3U;
        }
    }
}

#endif /* GIMBAL_YAW_DOUBLE_ENABLE && GIMBAL_TYPE != GIMBAL_NONE */
