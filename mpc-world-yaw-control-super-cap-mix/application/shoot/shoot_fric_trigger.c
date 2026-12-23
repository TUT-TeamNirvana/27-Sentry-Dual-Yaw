#include "shoot_fric_trigger.h"

#if (SHOOT_TYPE == SHOOT_FRIC_TRIGGER)

#include <math.h>

#include "CAN_cmd_damiao.h"
#include "CAN_cmd_dji.h"
#include "CAN_receive.h"
#include "detect_task.h"
#include "dual_yaw_can.h"
#include "shoot.h"
#include "shoot_test.h"
#include "supervisory_computer_cmd.h"
#if PC_LINK_ENABLE
#include "pc_usb_link.h"
#include "double_yaw_control.h"
#endif
#include "user_lib.h"
#ifndef SHOOT_DIAG_LOG
#define SHOOT_DIAG_LOG 1
#endif
#if SHOOT_DIAG_LOG
#include "bsp_log.h"
#endif

#define SHOOT_SINGLE_HOLD_TIME_MS 180U
#define SHOOT_WHEEL_FIRE_THRESHOLD 400 /* DT7 左上滚轮 ch[4] 手动连发阈值（满量程 ±660） */
/* 连发正常停火（如视觉短窗口或失联）收尾对齐参数：
 * 本次窗口不足 1 格保底送完 1 颗；已发 >=1 颗时过 5° 才补齐当前槽位，最长 250ms 兜底。 */
#define SHOOT_FINISH_SLOT_DEADBAND_RAD (5.0f * SHOOT_PI / 180.0f)
#define SHOOT_FINISH_SLOT_TIMEOUT_MS   250U

/* M2006 + C610 退弹保护：速度环限幅 10000，反馈转矩电流 |curr|>8000 且低速堵转持续确认后反转退 1 格。 */
#define SHOOT_JAM_MIN_TARGET_SPEED     (500.0f * 2.0f * SHOOT_PI / 60.0f)
#define SHOOT_JAM_LOW_SPEED            (120.0f * 2.0f * SHOOT_PI / 60.0f)
#define SHOOT_JAM_LOAD_RAW             8000.0f
#define SHOOT_JAM_START_GRACE_MS       120U
#define SHOOT_JAM_CONFIRM_MS           180U
#define SHOOT_JAM_MAX_MOTION_RAD       \
    (512.0f * 2.0f * SHOOT_PI / (8192.0f * TRIGGER_MOTOR_REDUCTION_RATIO))
#define SHOOT_JAM_BACKOFF_ANGLE_RAD    (2.0f * SHOOT_PI / (fp32)BULLET_NUM)
#define SHOOT_JAM_BACKOFF_TOLERANCE    (SHOOT_PI / 180.0f)
#define SHOOT_JAM_BACKOFF_MAX_SPEED    (1500.0f * 2.0f * SHOOT_PI / 60.0f)
#define SHOOT_JAM_BACKOFF_MIN_SPEED    (150.0f * 2.0f * SHOOT_PI / 60.0f)
#define SHOOT_JAM_BACKOFF_CURRENT_MAX  9000.0f
#define SHOOT_JAM_BACKOFF_TIMEOUT_MS   450U
#define SHOOT_JAM_SETTLE_MS            60U
#define SHOOT_JAM_MAX_RETRIES          5U
#define SHOOT_JAM_FAULT_COOLDOWN_MS    1500U
#define SHOOT_JAM_FAULT_STOP_RESET_MS  300U
#define SHOOT_JAM_HEALTHY_RESET_MS     1000U

/* 本机固定使用 CAN1 的 0x200 帧：ID1/2 摩擦轮，ID3 拨弹。 */
#if (FRIC_MOTOR_R_CAN != 1) || (FRIC_MOTOR_L_CAN != 1) || (TRIGGER_MOTOR_CAN != 1)
#error "Shooter motors must be connected to CAN1"
#endif
#if (FRIC_MOTOR_R_ID != 1) || (FRIC_MOTOR_L_ID != 2) || (TRIGGER_MOTOR_ID != 3)
#error "Shooter motor IDs must be friction-right=1, friction-left=2, trigger=3"
#endif
#if (STD_ID != 0x200)
#error "DJI motor IDs 1..4 must use command frame 0x200"
#endif

static Shoot_s SHOOT = {
    .config = {
        .bullet_num = BULLET_NUM,
        .trigger_external_ratio = TRIGGER_REDUCTION_RATIO,
        .trigger_motor_ratio = TRIGGER_MOTOR_REDUCTION_RATIO,
        .fric_ready_speed = FRIC_SPEED_LIMIT,
        .single_tolerance = 0.01f,
    },
    .runtime = {
        .enabled = false,
        .armed = false,
        .fric_at_speed = false,
        .heat_allowed = true,
        .request = SHOOT_REQUEST_STOP,
        .mode = LOAD_STOP,
        .fric_state = FRIC_NOT_READY,
    },
};

static int16_t ShootClampCurrent(fp32 current, fp32 limit)
{
    if (current > limit) current = limit;
    if (current < -limit) current = -limit;
    return (int16_t)current;
}

#if SHOOT_DIAG_LOG
/* RTT 的 SEGGER_RTT_vprintf 不依赖 %f，统一用 0.1 精度整型拆位格式化。 */
static int32_t ShootFloatToTenths(fp32 value)
{
    const fp32 scaled = value * 10.0f;
    return (int32_t)(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
}

static int32_t ShootRadToDeciDeg(fp32 rad)
{
    return ShootFloatToTenths(rad * (180.0f / SHOOT_PI));
}

static void ShootFormatTenths(int32_t tenths, const char **sign_out,
                              long *whole_out, long *frac_out)
{
    int64_t abs_val = tenths;
    *sign_out = "";
    if (abs_val < 0) {
        *sign_out = "-";
        abs_val = -abs_val;
    }
    *whole_out = (long)(abs_val / 10);
    *frac_out = (long)(abs_val % 10);
}
#endif

static fp32 ShootFrequencyToTriggerSpeed(fp32 bullet_frequency)
{
    if (bullet_frequency < 0.0f) bullet_frequency = 0.0f;
    return bullet_frequency * 2.0f * SHOOT_PI / (fp32)SHOOT.config.bullet_num
           * SHOOT.config.trigger_motor_ratio / SHOOT.config.trigger_external_ratio;
}

static void ShootResetJamRecovery(void)
{
    SHOOT.runtime.jam_state = SHOOT_JAM_NORMAL;
    SHOOT.runtime.fault = SHOOT_FAULT_NONE;
    SHOOT.runtime.recovery_attempts = 0U;
    SHOOT.runtime.block_tracking = false;
    SHOOT.runtime.healthy_tracking = false;
    SHOOT.runtime.block_started_ms = 0U;
    SHOOT.runtime.load_phase_started_ms = 0U;
    SHOOT.runtime.jam_phase_started_ms = 0U;
    SHOOT.runtime.healthy_started_ms = 0U;
    SHOOT.runtime.block_origin_angle = 0.0f;
    SHOOT.runtime.block_min_delta = 0.0f;
    SHOOT.runtime.block_max_delta = 0.0f;
    SHOOT.runtime.effective_trigger_speed = 0.0f;
    SHOOT.runtime.backoff_start_angle = 0.0f;
    SHOOT.runtime.backoff_target_angle = 0.0f;
    PID_clear(&SHOOT.trigger_angle_pid);
    PID_clear(&SHOOT.trigger_speed_pid);
}

static void ShootLatchFault(uint32_t now, ShootFault_e fault)
{
    if (SHOOT.runtime.jam_state == SHOOT_JAM_FAULT) return;

    SHOOT.runtime.fault = fault;
    SHOOT.runtime.jam_state = SHOOT_JAM_FAULT;
    SHOOT.runtime.jam_phase_started_ms = now;
    SHOOT.runtime.mode = LOAD_STOP;
    SHOOT.runtime.block_tracking = false;
    SHOOT.runtime.healthy_tracking = false;
    SHOOT.runtime.single_active = false;
    SHOOT.reference.trigger_speed = 0.0f;
    SHOOT.runtime.effective_trigger_speed = 0.0f;
    SHOOT.output.trigger_current = 0;
    PID_clear(&SHOOT.trigger_angle_pid);
    PID_clear(&SHOOT.trigger_speed_pid);
}

static void ShootStartBackoff(uint32_t now)
{
    const fp32 forward_direction = TRIGGER_MOTOR_TYPE == DM_4310 ? -1.0f : 1.0f;
    const fp32 reverse_direction = -forward_direction;

    SHOOT.runtime.jam_count++;
    if (SHOOT.runtime.recovery_attempts >= SHOOT_JAM_MAX_RETRIES) {
        ShootLatchFault(now, SHOOT_FAULT_RETRY_LIMIT);
        return;
    }

    SHOOT.runtime.recovery_attempts++;
    SHOOT.runtime.jam_state = SHOOT_JAM_BACKOFF;
    SHOOT.runtime.mode = LOAD_REVERSE;
    SHOOT.runtime.jam_phase_started_ms = now;
    SHOOT.runtime.backoff_start_angle = SHOOT.feedback.trigger_angle;
    SHOOT.runtime.backoff_target_angle = theta_format(
        SHOOT.feedback.trigger_angle
        + reverse_direction * SHOOT_JAM_BACKOFF_ANGLE_RAD);
    SHOOT.runtime.block_tracking = false;
    SHOOT.runtime.healthy_tracking = false;
    PID_clear(&SHOOT.trigger_angle_pid);
    PID_clear(&SHOOT.trigger_speed_pid);
}

static bool ShootRunJamRecovery(uint32_t now)
{
    const fp32 forward_direction = TRIGGER_MOTOR_TYPE == DM_4310 ? -1.0f : 1.0f;
    const fp32 reverse_direction = -forward_direction;

    if (SHOOT.runtime.jam_state == SHOOT_JAM_FAULT) {
        const uint32_t fault_age = (uint32_t)(now - SHOOT.runtime.jam_phase_started_ms);
        const uint32_t reset_delay = SHOOT.runtime.request == SHOOT_REQUEST_STOP
                                     ? SHOOT_JAM_FAULT_STOP_RESET_MS
                                     : SHOOT_JAM_FAULT_COOLDOWN_MS;
        if (fault_age >= reset_delay) {
            ShootResetJamRecovery();
            return false;
        }
        SHOOT.runtime.mode = LOAD_STOP;
        return true;
    }

    if (SHOOT.runtime.jam_state == SHOOT_JAM_BACKOFF) {
        const fp32 travelled = reverse_direction * theta_format(
            SHOOT.feedback.trigger_angle - SHOOT.runtime.backoff_start_angle);

        if (travelled >= SHOOT_JAM_BACKOFF_ANGLE_RAD
                         - SHOOT_JAM_BACKOFF_TOLERANCE) {
            SHOOT.runtime.jam_state = SHOOT_JAM_SETTLING;
            SHOOT.runtime.jam_phase_started_ms = now;
            SHOOT.runtime.mode = LOAD_STOP;
            PID_clear(&SHOOT.trigger_angle_pid);
            PID_clear(&SHOOT.trigger_speed_pid);
        } else if ((uint32_t)(now - SHOOT.runtime.jam_phase_started_ms)
                   >= SHOOT_JAM_BACKOFF_TIMEOUT_MS) {
            /* 反转受阻时不首次即锁死：先短停卸力，计入重试次数后再尝试正转。 */
            SHOOT.runtime.jam_state = SHOOT_JAM_SETTLING;
            SHOOT.runtime.jam_phase_started_ms = now;
            SHOOT.runtime.mode = LOAD_STOP;
            PID_clear(&SHOOT.trigger_angle_pid);
            PID_clear(&SHOOT.trigger_speed_pid);
        } else {
            SHOOT.runtime.mode = LOAD_REVERSE;
        }
        return true;
    }

    if (SHOOT.runtime.jam_state == SHOOT_JAM_SETTLING) {
        SHOOT.runtime.mode = LOAD_STOP;
        if ((uint32_t)(now - SHOOT.runtime.jam_phase_started_ms)
            >= SHOOT_JAM_SETTLE_MS) {
            SHOOT.runtime.jam_state = SHOOT_JAM_NORMAL;
            SHOOT.runtime.jam_phase_started_ms = now;
            PID_clear(&SHOOT.trigger_angle_pid);
            PID_clear(&SHOOT.trigger_speed_pid);
        }
        return true;
    }

    return false;
}

static fp32 ShootBackoffSpeedReference(void)
{
    const fp32 error = theta_format(
        SHOOT.runtime.backoff_target_angle - SHOOT.feedback.trigger_angle);
    fp32 speed = PID_calc(&SHOOT.trigger_angle_pid, 0.0f, error);

    if (speed > SHOOT_JAM_BACKOFF_MAX_SPEED)
        speed = SHOOT_JAM_BACKOFF_MAX_SPEED;
    else if (speed < -SHOOT_JAM_BACKOFF_MAX_SPEED)
        speed = -SHOOT_JAM_BACKOFF_MAX_SPEED;

    if (fabsf(error) > SHOOT_JAM_BACKOFF_TOLERANCE
        && fabsf(speed) < SHOOT_JAM_BACKOFF_MIN_SPEED) {
        speed = copysignf(SHOOT_JAM_BACKOFF_MIN_SPEED, error);
    }
    return speed;
}

void ShootEnable(bool enable)
{
    const bool was_enabled = SHOOT.runtime.enabled;
    SHOOT.runtime.enabled = enable;
    if (!enable) {
        ShootStop();
        ShootResetJamRecovery();
        SHOOT.runtime.armed = false;
        SHOOT.runtime.fric_state = FRIC_NOT_READY;
        if (was_enabled) {
            PID_clear(&SHOOT.fric_pid[0]);
            PID_clear(&SHOOT.fric_pid[1]);
            PID_clear(&SHOOT.trigger_angle_pid);
            PID_clear(&SHOOT.trigger_speed_pid);
        }
    }
}

void ShootArm(bool arm)
{
    SHOOT.runtime.armed = SHOOT.runtime.enabled && arm;
    SHOOT.runtime.fric_state = SHOOT.runtime.armed ? FRIC_READY : FRIC_NOT_READY;
    if (!SHOOT.runtime.armed) ShootStop();
}

void ShootSetFrequency(fp32 bullet_frequency)
{
    SHOOT.reference.bullet_frequency = bullet_frequency > 0.0f ? bullet_frequency : 0.0f;
}

void ShootRequestSingle(void)
{
    if (!SHOOT.runtime.enabled || !SHOOT.runtime.armed) return;
    SHOOT.runtime.request = SHOOT_REQUEST_SINGLE;
    SHOOT.runtime.single_active = false;
}

void ShootRequestContinuous(bool enable)
{
    if (enable && SHOOT.runtime.enabled && SHOOT.runtime.armed) {
        SHOOT.runtime.request = SHOOT_REQUEST_CONTINUOUS;
    } else if (!enable && SHOOT.runtime.request == SHOOT_REQUEST_CONTINUOUS) {
        SHOOT.runtime.request = SHOOT_REQUEST_STOP;
    }
}

void ShootStop(void)
{
    SHOOT.runtime.request = SHOOT_REQUEST_STOP;
    SHOOT.runtime.single_active = false;
    SHOOT.runtime.finish_slot_active = false;
}

fp32 ShootComputeFinishSlotDelta(fp32 signed_total_angle_rad,
                                 fp32 signed_advanced_rad,
                                 uint8_t bullet_num,
                                 fp32 external_ratio,
                                 fp32 deadband_rad,
                                 fp32 tolerance_rad)
{
    if (!isfinite(signed_total_angle_rad) || !isfinite(signed_advanced_rad) ||
        bullet_num == 0U ||
        !isfinite(external_ratio) || external_ratio <= 0.0f ||
        !isfinite(deadband_rad) || deadband_rad < 0.0f ||
        !isfinite(tolerance_rad) || tolerance_rad < 0.0f) {
        return 0.0f;
    }
    const fp32 step = 2.0f * SHOOT_PI / ((fp32)bullet_num * external_ratio);
    if (!isfinite(step) || step <= tolerance_rad) return 0.0f;

    /* 短窗口保底：本次开火窗口尚未完整推出 1 颗弹时，补齐剩余角度确保至少发出一枚。 */
    const fp32 advanced = signed_advanced_rad > 0.0f ? signed_advanced_rad : 0.0f;
    if (advanced < step - tolerance_rad) {
        return step - advanced;
    }

    fp32 rem = fmodf(signed_total_angle_rad, step);
    if (rem < 0.0f) rem += step;
    if (rem <= deadband_rad) return 0.0f;

    const fp32 delta = step - rem;
    if (delta <= tolerance_rad) return 0.0f;
    return delta;
}

const Shoot_s *ShootGetState(void)
{
    return &SHOOT;
}

void ShootInit(void)
{
    SHOOT.rc = get_remote_control_point();

    MotorInit(&SHOOT.fric_motor[0], FRIC_MOTOR_R_ID, FRIC_MOTOR_R_CAN,
              FRIC_MOTOR_TYPE, 1, 1.0f, DJI_CURRENT_MODE);
    MotorInit(&SHOOT.fric_motor[1], FRIC_MOTOR_L_ID, FRIC_MOTOR_L_CAN,
              FRIC_MOTOR_TYPE, 1, 1.0f, DJI_CURRENT_MODE);
    MotorInit(&SHOOT.trigger_motor, TRIGGER_MOTOR_ID, TRIGGER_MOTOR_CAN,
              TRIGGER_MOTOR_TYPE, 1, TRIGGER_MOTOR_REDUCTION_RATIO, DJI_CURRENT_MODE);

    const fp32 fric_pid[3] = {
        FRIC_SPEED_PID_KP, FIRC_SPEED_PID_KI, FRIC_SPEED_PID_KD};
    PID_init(&SHOOT.fric_pid[0], PID_POSITION, fric_pid,
             FRIC_PID_MAX_OUT, FRIC_PID_MAX_IOUT);
    PID_init(&SHOOT.fric_pid[1], PID_POSITION, fric_pid,
             FRIC_PID_MAX_OUT, FRIC_PID_MAX_IOUT);

    const fp32 trigger_angle_pid[3] = {
        TRIGGER_ANGEL_PID_KP, TRIGGER_ANGEL_PID_KI, TRIGGER_ANGEL_PID_KD};
    PID_init(&SHOOT.trigger_angle_pid, PID_POSITION, trigger_angle_pid,
             TRIGGER_ANGEL_PID_MAX_OUT, TRIGGER_ANGEL_PID_MAX_IOUT);

    if (TRIGGER_MOTOR_TYPE == DJI_M2006) {
        const fp32 trigger_speed_pid[3] = {
            TRIGGER_SPEED_PID_KP, TRIGGER_SPEED_PID_KI, TRIGGER_SPEED_PID_KD};
        PID_init(&SHOOT.trigger_speed_pid, PID_POSITION, trigger_speed_pid,
                 TRIGGER_SPEED_PID_MAX_OUT, TRIGGER_SPEED_PID_MAX_IOUT);
    }

    ShootSetFrequency(SHOOT_DEFAULT_FREQUENCY);
    ShootEnable(false);
}

/* 输入层：只把遥控器和上位机信号转换为统一请求，不在此处做安全裁决。 */
void ShootSetMode(void)
{
#if SHOOT_FORCE_FRIC_TEST
    ShootTestApplyFrictionMode();
    return;
#else
#if PC_LINK_ENABLE
    PcUsbSnapshot vision = {0};
    PcUsbRead(&vision);
#endif
    bool visual_track = false;
    bool visual_fire = false;
#if PC_LINK_ENABLE
    visual_track = vision.command_valid &&
        (vision.command.mode == SP_VISION_AIM ||
         vision.command.mode == SP_VISION_AIM_FIRE);
    visual_fire = visual_track;
#if GIMBAL_TYPE == GIMBAL_DOUBLE_YAW
    visual_fire = visual_fire && GimbalVisionFireAllowed();
#endif
#else
    visual_fire = GetScCmdFire();
#endif

    if (VISION_REMOTE_INTERLOCK_ENABLE && SHOOT.rc == NULL) {
        ShootEnable(false);
        return;
    }

    const uint8_t shoot_switch = SHOOT.rc != NULL ?
        SHOOT.rc->rc.s[SHOOT_MODE_CHANNEL] : RC_SW_DOWN;
    const bool mouse_left = VISION_REMOTE_INTERLOCK_ENABLE && SHOOT.rc != NULL &&
        SHOOT.rc->mouse.press_l != 0;
    /* 左上才武装发射（视觉跟随发弹）；左中跟随不发弹，左下纯遥控，禁止 visual_track 旁路使能。 */
    const bool shoot_armed = !VISION_REMOTE_INTERLOCK_ENABLE ||
        switch_is_up(shoot_switch);

    if (shoot_armed) {
        ShootEnable(true);
        ShootArm(true);

        if (mouse_left && !SHOOT.runtime.mouse_left_last) ShootRequestSingle();

        if (mouse_left) {
            if (SHOOT.runtime.mouse_hold_time < SHOOT_SINGLE_HOLD_TIME_MS)
                SHOOT.runtime.mouse_hold_time++;
        } else {
            SHOOT.runtime.mouse_hold_time = 0U;
        }

        /* 左上武装后支持：鼠标左键长按连发 或 DT7 左上滚轮 |ch[4]|>400 手动连发测试。 */
        const bool rc_wheel_fire = SHOOT.rc != NULL &&
            (SHOOT.rc->rc.ch[4] > SHOOT_WHEEL_FIRE_THRESHOLD ||
             SHOOT.rc->rc.ch[4] < -SHOOT_WHEEL_FIRE_THRESHOLD);
        const bool manual_continuous =
            (mouse_left && SHOOT.runtime.mouse_hold_time >= SHOOT_SINGLE_HOLD_TIME_MS) ||
            rc_wheel_fire;
        /* Armor detected by vision protocol -> directly run continuous shoot. */
        const bool auto_continuous = visual_fire;
        ShootRequestContinuous(manual_continuous || auto_continuous);
    } else {
        /* 左中=视觉跟随不发弹；左下=纯遥控，发射失能。 */
        (void)visual_track;
        ShootEnable(false);
    }

    SHOOT.runtime.mouse_left_last = mouse_left;
#endif
}

void ShootObserver(void)
{
    GetMotorMeasure(&SHOOT.trigger_motor);
    GetMotorMeasure(&SHOOT.fric_motor[0]);
    GetMotorMeasure(&SHOOT.fric_motor[1]);

    SHOOT.feedback.fric_speed_right = SHOOT.fric_motor[0].fdb.vel;
    SHOOT.feedback.fric_speed_left = SHOOT.fric_motor[1].fdb.vel;
    SHOOT.feedback.trigger_speed = SHOOT.trigger_motor.fdb.vel;

    if (TRIGGER_MOTOR_TYPE == DJI_M2006) {
        if (SHOOT.trigger_motor.offline) {
            SHOOT.runtime.trigger_was_offline = true;
        } else if (!SHOOT.runtime.trigger_ecd_initialized) {
            SHOOT.runtime.last_ecd = SHOOT.trigger_motor.fdb.ecd;
            SHOOT.runtime.trigger_ecd_initialized = true;
            SHOOT.runtime.trigger_was_offline = false;
            SHOOT.runtime.trigger_total_ecd = 0;
            SHOOT.feedback.trigger_total_angle = 0.0f;
            SHOOT.feedback.trigger_bullets = 0.0f;
            SHOOT.feedback.trigger_angle =
                (SHOOT.runtime.ecd_count * ECD_RANGE + SHOOT.trigger_motor.fdb.ecd)
                * MOTOR_ECD_TO_ANGLE;
        } else if (SHOOT.runtime.trigger_was_offline) {
            /* 电机掉线重连首帧重新对齐编码器基准，保持累计角度连续不跳变。 */
            SHOOT.runtime.last_ecd = SHOOT.trigger_motor.fdb.ecd;
            SHOOT.runtime.trigger_was_offline = false;
            SHOOT.feedback.trigger_angle =
                (SHOOT.runtime.ecd_count * ECD_RANGE + SHOOT.trigger_motor.fdb.ecd)
                * MOTOR_ECD_TO_ANGLE;
        } else {
            const int32_t ecd_delta =
                (int32_t)SHOOT.trigger_motor.fdb.ecd - SHOOT.runtime.last_ecd;
            int32_t step_ecd = ecd_delta;
            if (ecd_delta > HALF_ECD_RANGE) {
                SHOOT.runtime.ecd_count--;
                step_ecd -= (ECD_RANGE + 1);
            } else if (ecd_delta < -HALF_ECD_RANGE) {
                SHOOT.runtime.ecd_count++;
                step_ecd += (ECD_RANGE + 1);
            }

            if (SHOOT.runtime.ecd_count >= FULL_COUNT)
                SHOOT.runtime.ecd_count = -(FULL_COUNT - 1);
            else if (SHOOT.runtime.ecd_count <= -FULL_COUNT)
                SHOOT.runtime.ecd_count = FULL_COUNT - 1;

            SHOOT.runtime.trigger_total_ecd += (int64_t)step_ecd;
            SHOOT.feedback.trigger_total_angle =
                (fp32)SHOOT.runtime.trigger_total_ecd * MOTOR_ECD_TO_ANGLE;
            SHOOT.feedback.trigger_bullets =
                SHOOT.feedback.trigger_total_angle
                * (fp32)SHOOT.config.bullet_num
                * SHOOT.config.trigger_external_ratio
                / (2.0f * SHOOT_PI);
            SHOOT.feedback.trigger_angle =
                (SHOOT.runtime.ecd_count * ECD_RANGE + SHOOT.trigger_motor.fdb.ecd)
                * MOTOR_ECD_TO_ANGLE;
            SHOOT.runtime.last_ecd = SHOOT.trigger_motor.fdb.ecd;
        }
    } else if (TRIGGER_MOTOR_TYPE == DM_4310) {
        SHOOT.feedback.trigger_angle = theta_format(SHOOT.trigger_motor.fdb.pos);
    }
}

/* 安全层：离线、热量、摩擦轮就绪和堵转裁决拥有最高优先级。 */
void ShootHandleException(void)
{
    const uint32_t now = HAL_GetTick();
    bool visual_track = false;

    SHOOT.runtime.fric_at_speed =
        fabsf(SHOOT.feedback.fric_speed_right) >= SHOOT.config.fric_ready_speed
        && fabsf(SHOOT.feedback.fric_speed_left) >= SHOOT.config.fric_ready_speed;

#if SHOOT_FORCE_FRIC_TEST && SHOOT_TEST_BYPASS_SAFETY
    SHOOT.runtime.heat_allowed = true;
#else
    const bool motors_online = !SHOOT.fric_motor[0].offline
                               && !SHOOT.fric_motor[1].offline
                               && !SHOOT.trigger_motor.offline;
 #if PC_LINK_ENABLE
    {
        PcUsbSnapshot vision = {0};
        PcUsbRead(&vision);
        visual_track = vision.command_valid &&
            (vision.command.mode == SP_VISION_AIM ||
             vision.command.mode == SP_VISION_AIM_FIRE);
    }
#endif
    /* 不用 visual_track 旁路：左下跟瞄时发射必须保持失能。 */
    (void)visual_track;
    const bool remote_interlock_ok = !VISION_REMOTE_INTERLOCK_ENABLE ||
        (!toe_is_error(DBUS_TOE) && SHOOT.rc != NULL &&
         switch_is_up(SHOOT.rc->rc.s[SHOOT_MODE_CHANNEL]));

    BoardRefereeState_t referee = {0};
    SHOOT.runtime.referee_online = BoardLinkGetRefereeState(&referee);
    if (SHOOT.runtime.referee_online) {
        SHOOT.runtime.referee_seen = true;
        SHOOT.runtime.heat_limit = (uint16_t)referee.shooter_heat_limit;
        SHOOT.runtime.heat = (uint16_t)referee.shooter_heat;
    }
    /* 未接裁判时保留遥控发射；上线后使用新鲜热量，掉线不沿用旧许可。 */
    SHOOT.runtime.heat_allowed =
        !SHOOT.runtime.referee_seen ||
        (SHOOT.runtime.referee_online && SHOOT.runtime.heat_limit > 0U &&
         (uint32_t)SHOOT.runtime.heat + SHOOT_HEAT_REMAIN_VALUE <= SHOOT.runtime.heat_limit);

    if (!remote_interlock_ok || !motors_online || !BoardLinkPeerOnline()) {
        ShootEnable(false);
    } else if (!SHOOT.runtime.heat_allowed) {
        ShootStop();
    }
#endif

    if (!SHOOT.runtime.enabled) {
        SHOOT.runtime.mode = LOAD_STOP;
        return;
    }

    if (ShootRunJamRecovery(now)) return;

    const bool forward_loading =
        SHOOT.runtime.mode == LOAD_SINGLE || SHOOT.runtime.mode == LOAD_CONTINUOUS;
    const fp32 target_speed = SHOOT.runtime.effective_trigger_speed;
    const fp32 target_magnitude = fabsf(target_speed);
    const fp32 target_direction = target_speed >= 0.0f ? 1.0f : -1.0f;
    const bool feedback_fresh = !SHOOT.trigger_motor.offline;
    const bool m2006_stalled = TRIGGER_MOTOR_TYPE == DJI_M2006
                               && fabsf(SHOOT.trigger_motor.fdb.curr)
                                      > SHOOT_JAM_LOAD_RAW
                               && fabsf(SHOOT.feedback.trigger_speed)
                                      <= SHOOT_JAM_LOW_SPEED;
    const bool jam_candidate = forward_loading && feedback_fresh
                               && target_magnitude >= SHOOT_JAM_MIN_TARGET_SPEED
                               && (uint32_t)(now - SHOOT.runtime.load_phase_started_ms)
                                      >= SHOOT_JAM_START_GRACE_MS
                               && (m2006_stalled
                                   || (TRIGGER_MOTOR_TYPE != DJI_M2006
                                       && fabsf(SHOOT.feedback.trigger_speed)
                                              <= SHOOT_JAM_LOW_SPEED));

    if (jam_candidate) {
        if (!SHOOT.runtime.block_tracking) {
            SHOOT.runtime.block_tracking = true;
            SHOOT.runtime.block_started_ms = now;
            SHOOT.runtime.block_origin_angle = SHOOT.feedback.trigger_angle;
            SHOOT.runtime.block_min_delta = 0.0f;
            SHOOT.runtime.block_max_delta = 0.0f;
        } else {
            const fp32 delta = theta_format(
                SHOOT.feedback.trigger_angle - SHOOT.runtime.block_origin_angle);
            if (delta < SHOOT.runtime.block_min_delta)
                SHOOT.runtime.block_min_delta = delta;
            if (delta > SHOOT.runtime.block_max_delta)
                SHOOT.runtime.block_max_delta = delta;

            if (SHOOT.runtime.block_max_delta - SHOOT.runtime.block_min_delta
                    > SHOOT_JAM_MAX_MOTION_RAD) {
                /* 编码器仍在正常移动推进，则重置连续堵转确认计时，避免高负载正常推弹误判。 */
                SHOOT.runtime.block_started_ms = now;
                SHOOT.runtime.block_origin_angle = SHOOT.feedback.trigger_angle;
                SHOOT.runtime.block_min_delta = 0.0f;
                SHOOT.runtime.block_max_delta = 0.0f;
            } else if ((uint32_t)(now - SHOOT.runtime.block_started_ms)
                       >= SHOOT_JAM_CONFIRM_MS) {
                ShootStartBackoff(now);
                return;
            }
        }
    } else {
        SHOOT.runtime.block_tracking = false;
        SHOOT.runtime.block_min_delta = 0.0f;
        SHOOT.runtime.block_max_delta = 0.0f;
    }

    /* 持续同向运动且转速误差不超过 50% 达 1 秒后，才清零恢复次数。 */
    const bool healthy = SHOOT.runtime.jam_state == SHOOT_JAM_NORMAL
                         && forward_loading && feedback_fresh
                         && target_magnitude >= SHOOT_JAM_MIN_TARGET_SPEED
                         && target_direction * SHOOT.feedback.trigger_speed
                                > SHOOT_JAM_LOW_SPEED
                         && fabsf(target_speed - SHOOT.feedback.trigger_speed)
                                <= target_magnitude * 0.5f;
    if (healthy) {
        if (!SHOOT.runtime.healthy_tracking) {
            SHOOT.runtime.healthy_tracking = true;
            SHOOT.runtime.healthy_started_ms = now;
        } else if ((uint32_t)(now - SHOOT.runtime.healthy_started_ms)
                   >= SHOOT_JAM_HEALTHY_RESET_MS) {
            SHOOT.runtime.recovery_attempts = 0U;
        }
    } else {
        SHOOT.runtime.healthy_tracking = false;
    }

    const bool can_load = SHOOT.runtime.enabled && SHOOT.runtime.armed
                          && SHOOT.runtime.fric_at_speed
                          && SHOOT.runtime.heat_allowed;
    const LoadMode_e prev_mode = SHOOT.runtime.mode;
    const bool was_finish_slot = SHOOT.runtime.finish_slot_active;
    const bool was_forward_loading = forward_loading;

    if (SHOOT.runtime.finish_slot_active) {
        if (!can_load || SHOOT.runtime.request != SHOOT_REQUEST_SINGLE) {
            SHOOT.runtime.finish_slot_active = false;
        } else if ((uint32_t)(now - SHOOT.runtime.finish_slot_started_ms)
                   >= SHOOT_FINISH_SLOT_TIMEOUT_MS) {
            ShootStop();
        }
    }

    if (!can_load) {
        SHOOT.runtime.finish_slot_active = false;
        SHOOT.runtime.single_active = false;
        SHOOT.runtime.mode = LOAD_STOP;
    } else if (SHOOT.runtime.request == SHOOT_REQUEST_SINGLE) {
        SHOOT.runtime.mode = LOAD_SINGLE;
    } else if (SHOOT.runtime.request == SHOOT_REQUEST_CONTINUOUS) {
        if (prev_mode != LOAD_CONTINUOUS && !was_finish_slot) {
            SHOOT.runtime.continuous_start_total_angle = SHOOT.feedback.trigger_total_angle;
        }
        SHOOT.runtime.finish_slot_active = false;
        SHOOT.runtime.mode = LOAD_CONTINUOUS;
    } else if (prev_mode == LOAD_CONTINUOUS &&
               SHOOT.runtime.jam_state == SHOOT_JAM_NORMAL) {
        /* 视觉短窗口切回 AIM 或失联时：不足 1 格保底送完 1 颗，已发 >=1 颗按死区对齐槽位。 */
        const fp32 direction = TRIGGER_MOTOR_TYPE == DM_4310 ? -1.0f : 1.0f;
        const fp32 signed_advanced = direction *
            (SHOOT.feedback.trigger_total_angle - SHOOT.runtime.continuous_start_total_angle);
        const fp32 finish_delta = ShootComputeFinishSlotDelta(
            direction * SHOOT.feedback.trigger_total_angle,
            signed_advanced,
            SHOOT.config.bullet_num,
            SHOOT.config.trigger_external_ratio,
            SHOOT_FINISH_SLOT_DEADBAND_RAD,
            SHOOT.config.single_tolerance);
        if (finish_delta > 0.0f) {
            SHOOT.reference.trigger_angle =
                theta_format(SHOOT.feedback.trigger_angle + direction * finish_delta);
            SHOOT.runtime.single_start_total_angle = SHOOT.feedback.trigger_total_angle;
            SHOOT.runtime.single_active = true;
            SHOOT.runtime.finish_slot_active = true;
            SHOOT.runtime.finish_slot_started_ms = now;
            SHOOT.runtime.request = SHOOT_REQUEST_SINGLE;
            SHOOT.runtime.mode = LOAD_SINGLE;
        } else {
            SHOOT.runtime.mode = LOAD_STOP;
        }
    } else {
        SHOOT.runtime.mode = LOAD_STOP;
    }

    const bool is_forward_loading =
        SHOOT.runtime.mode == LOAD_SINGLE || SHOOT.runtime.mode == LOAD_CONTINUOUS;
    if (is_forward_loading && !was_forward_loading) {
        SHOOT.runtime.load_phase_started_ms = now;
        SHOOT.runtime.block_tracking = false;
    } else if (!is_forward_loading) {
        SHOOT.runtime.block_tracking = false;
    }
}

void ShootReference(void)
{
    if (SHOOT.runtime.enabled && SHOOT.runtime.armed) {
        SHOOT.reference.fric_speed_right = FRIC_R_SPEED;
        SHOOT.reference.fric_speed_left = FRIC_L_SPEED;
    } else {
        SHOOT.reference.fric_speed_right = 0.0f;
        SHOOT.reference.fric_speed_left = 0.0f;
    }

    switch (SHOOT.runtime.mode) {
        case LOAD_SINGLE: {
            if (!SHOOT.runtime.single_active) {
                const fp32 step = 2.0f * SHOOT_PI / (fp32)SHOOT.config.bullet_num
                                  / SHOOT.config.trigger_external_ratio;
                const fp32 direction = TRIGGER_MOTOR_TYPE == DM_4310 ? -1.0f : 1.0f;
                SHOOT.reference.trigger_angle =
                    theta_format(SHOOT.feedback.trigger_angle + direction * step);
                SHOOT.runtime.single_start_total_angle = SHOOT.feedback.trigger_total_angle;
                SHOOT.runtime.single_active = true;
            }

            const fp32 error = theta_format(
                SHOOT.reference.trigger_angle - SHOOT.feedback.trigger_angle);
            if (fabsf(error) <= SHOOT.config.single_tolerance) {
                SHOOT.feedback.last_single_angle =
                    SHOOT.feedback.trigger_total_angle - SHOOT.runtime.single_start_total_angle;
                SHOOT.runtime.single_active = false;
                SHOOT.runtime.finish_slot_active = false;
                SHOOT.runtime.request = SHOOT_REQUEST_STOP;
                SHOOT.reference.trigger_speed = 0.0f;
#if SHOOT_DIAG_LOG
                {
                    const char *total_sign = "";
                    const char *single_sign = "";
                    const char *bul_sign = "";
                    long total_whole = 0;
                    long total_frac = 0;
                    long single_whole = 0;
                    long single_frac = 0;
                    long bul_whole = 0;
                    long bul_frac = 0;
                    ShootFormatTenths(
                        ShootRadToDeciDeg(SHOOT.feedback.trigger_total_angle),
                        &total_sign, &total_whole, &total_frac);
                    ShootFormatTenths(
                        ShootRadToDeciDeg(SHOOT.feedback.last_single_angle),
                        &single_sign, &single_whole, &single_frac);
                    ShootFormatTenths(
                        ShootFloatToTenths(SHOOT.feedback.trigger_bullets),
                        &bul_sign, &bul_whole, &bul_frac);
                    LOGINFO("[shoot] single ang=%s%ld.%01ld/%s%ld.%01lddeg bul=%s%ld.%01ld",
                            total_sign, total_whole, total_frac,
                            single_sign, single_whole, single_frac,
                            bul_sign, bul_whole, bul_frac);
                }
#endif
            }
            break;
        }
        case LOAD_CONTINUOUS:
            SHOOT.reference.trigger_speed =
                ShootFrequencyToTriggerSpeed(SHOOT.reference.bullet_frequency);
            break;
        case LOAD_REVERSE:
            SHOOT.reference.trigger_speed = ShootBackoffSpeedReference();
            break;
        case LOAD_STOP:
        default:
            SHOOT.reference.trigger_speed = 0.0f;
            break;
    }
}

void ShootConsole(void)
{
    if (!SHOOT.runtime.enabled) {
        SHOOT.output = (ShootOutput_t){0};
        SHOOT.runtime.effective_trigger_speed = 0.0f;
        return;
    }

    const fp32 right_current = PID_calc(
        &SHOOT.fric_pid[0], SHOOT.feedback.fric_speed_right,
        SHOOT.reference.fric_speed_right);
    const fp32 left_current = PID_calc(
        &SHOOT.fric_pid[1], SHOOT.feedback.fric_speed_left,
        SHOOT.reference.fric_speed_left);
    SHOOT.output.fric_current_right = ShootClampCurrent(right_current, FRIC_PID_MAX_OUT);
    SHOOT.output.fric_current_left = ShootClampCurrent(left_current, FRIC_PID_MAX_OUT);

    if (TRIGGER_MOTOR_TYPE == DJI_M2006) {
        fp32 trigger_speed_ref = SHOOT.reference.trigger_speed;
        if (SHOOT.runtime.jam_state == SHOOT_JAM_SETTLING
            || SHOOT.runtime.jam_state == SHOOT_JAM_FAULT) {
            SHOOT.output.trigger_current = 0;
            SHOOT.runtime.effective_trigger_speed = 0.0f;
            PID_clear(&SHOOT.trigger_angle_pid);
            PID_clear(&SHOOT.trigger_speed_pid);
            return;
        } else if (SHOOT.runtime.mode == LOAD_REVERSE) {
            trigger_speed_ref = SHOOT.reference.trigger_speed;
        } else if (SHOOT.runtime.mode == LOAD_SINGLE && SHOOT.runtime.single_active) {
            const fp32 angle_error = theta_format(
                SHOOT.reference.trigger_angle - SHOOT.feedback.trigger_angle);
            trigger_speed_ref = PID_calc(
                &SHOOT.trigger_angle_pid, 0.0f, angle_error);
        }
        const fp32 current_limit = SHOOT.runtime.mode == LOAD_REVERSE
                                   ? SHOOT_JAM_BACKOFF_CURRENT_MAX
                                   : TRIGGER_SPEED_PID_MAX_OUT;
        const fp32 configured_max_out = SHOOT.trigger_speed_pid.max_out;
        SHOOT.trigger_speed_pid.max_out = current_limit;
        const fp32 trigger_current = PID_calc(
            &SHOOT.trigger_speed_pid, SHOOT.feedback.trigger_speed, trigger_speed_ref);
        SHOOT.trigger_speed_pid.max_out = configured_max_out;
        SHOOT.runtime.effective_trigger_speed = trigger_speed_ref;
        SHOOT.output.trigger_current = ShootClampCurrent(trigger_current, current_limit);
    } else if (TRIGGER_MOTOR_TYPE == DM_4310) {
        if (SHOOT.runtime.mode == LOAD_REVERSE) {
            SHOOT.trigger_motor.set.vel = SHOOT.reference.trigger_speed;
        } else if (SHOOT.runtime.mode == LOAD_SINGLE && SHOOT.runtime.single_active) {
            const fp32 angle_error = theta_format(
                SHOOT.reference.trigger_angle - SHOOT.feedback.trigger_angle);
            SHOOT.trigger_motor.set.vel = PID_calc(
                &SHOOT.trigger_angle_pid, 0.0f, angle_error);
        } else {
            SHOOT.trigger_motor.set.vel = SHOOT.reference.trigger_speed;
        }
        SHOOT.output.trigger_current = 0;
    }
}

void ShootSendCmd(void)
{
#if SHOOT_DIAG_LOG
    {
        static uint32_t last_log_ms;
        const uint32_t now = HAL_GetTick();
        if ((uint32_t)(now - last_log_ms) >= 1000U) {
            const char *total_sign = "";
            const char *single_sign = "";
            const char *bul_sign = "";
            long total_whole = 0;
            long total_frac = 0;
            long single_whole = 0;
            long single_frac = 0;
            long bul_whole = 0;
            long bul_frac = 0;
            last_log_ms = now;
            ShootFormatTenths(
                ShootRadToDeciDeg(SHOOT.feedback.trigger_total_angle),
                &total_sign, &total_whole, &total_frac);
            ShootFormatTenths(
                ShootRadToDeciDeg(SHOOT.feedback.last_single_angle),
                &single_sign, &single_whole, &single_frac);
            ShootFormatTenths(
                ShootFloatToTenths(SHOOT.feedback.trigger_bullets),
                &bul_sign, &bul_whole, &bul_frac);
            LOGINFO("[shoot] en=%u arm=%u spd=%u ref=%ld/%ld fdb=%ld/%ld cur=%d/%d trig=%ld/%d jam=%u ang=%s%ld.%01ld/%s%ld.%01lddeg bul=%s%ld.%01ld",
                    (unsigned)SHOOT.runtime.enabled,
                    (unsigned)SHOOT.runtime.armed,
                    (unsigned)SHOOT.runtime.fric_at_speed,
                    (long)SHOOT.reference.fric_speed_right,
                    (long)SHOOT.reference.fric_speed_left,
                    (long)SHOOT.feedback.fric_speed_right,
                    (long)SHOOT.feedback.fric_speed_left,
                    (int)SHOOT.output.fric_current_right,
                    (int)SHOOT.output.fric_current_left,
                    (long)SHOOT.feedback.trigger_speed,
                    (int)SHOOT.output.trigger_current,
                    (unsigned)SHOOT.runtime.jam_state,
                    total_sign, total_whole, total_frac,
                    single_sign, single_whole, single_frac,
                    bul_sign, bul_whole, bul_frac);
        }
    }
#endif
    if (TRIGGER_MOTOR_TYPE == DJI_M2006) {
        /* 0x200 的四个槽位依次对应 ID1、ID2、ID3、ID4。 */
        CanCmdDjiMotor(1, 0x200,
                       SHOOT.output.fric_current_right,
                       SHOOT.output.fric_current_left,
                       SHOOT.output.trigger_current,
                       0);
    } else if (TRIGGER_MOTOR_TYPE == DM_4310) {
        if (SHOOT.trigger_motor.fdb.state == DM_STATE_DISABLE)
            DmEnable(&SHOOT.trigger_motor);
        DmMitCtrlVelocity(&SHOOT.trigger_motor, TRIGGER_SPEED_MIT_KD);
        CanCmdDjiMotor(1, 0x200,
                       SHOOT.output.fric_current_right,
                       SHOOT.output.fric_current_left,
                       0,
                       0);
    }
}

#endif
