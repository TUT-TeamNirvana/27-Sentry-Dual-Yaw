#include "CAN_cmd_lingzu.h"

#include "bsp_can.h"
#include "string.h"
#include <math.h>

#include "robot_param.h"

#if (GIMBAL_TYPE == GIMBAL_DOUBLE_YAW) && (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL)
#include "bsp_log.h"
#endif

#define LINGZU_POSITION_MIN   (-LINGZU_POSITION_LIMIT)
#define LINGZU_POSITION_MAX   (LINGZU_POSITION_LIMIT)
#define LINGZU_VELOCITY_MIN   (-50.0f)
#define LINGZU_VELOCITY_MAX   (50.0f)
#define LINGZU_KP_MIN         (0.0f)
#define LINGZU_KP_MAX         (500.0f)
#define LINGZU_KD_MIN         (0.0f)
#define LINGZU_KD_MAX         (5.0f)
#define LINGZU_TORQUE_MIN     (-LINGZU_TORQUE_LIMIT)
#define LINGZU_TORQUE_MAX     (LINGZU_TORQUE_LIMIT)

/* 发送诊断（2026-11-26）：区分"根本没发出"和"发了但电机不回"。
 * LingzuTxOk      CAN_SendTxMessage 返回 HAL_OK 的次数
 * LingzuTxBusy    返回 HAL_BUSY（邮箱满）的次数
 * LingzuTxErr     其余错误的次数
 * 判读：TxOk 不涨 → 帧没进邮箱，是软件/邮箱问题；
 *       TxOk 猛涨但接收计数为 0 → 仅能确认入队，仍需排查仲裁、应答和电机状态。 */
volatile uint32_t LingzuTxOk;
volatile uint32_t LingzuTxBusy;
volatile uint32_t LingzuTxErr;

static hcan_t *get_hcan(const Motor_s *p_motor)
{
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return NULL;
    if (p_motor->can == 1U) return &hcan1;
    if (p_motor->can == 2U) return &hcan2;
    return NULL;
}

static uint16_t pack_u16(float value, float low, float high)
{
    if (value <= low) return 0U;
    if (value >= high) return 65535U;
    return (uint16_t)(((value - low) * 65535.0f / (high - low)) + 0.5f);
}

static HAL_StatusTypeDef send_data(hcan_t *hcan, uint8_t motor_id, uint8_t type,
                                   uint16_t id_data, const uint8_t bytes[8])
{
    if (hcan == NULL || bytes == NULL || motor_id == 0U ||
        motor_id > LINGZU_NUM || type > 0x1FU)
        return HAL_ERROR;
    CanCtrlData_s packet = {0};
    packet.hcan = hcan;
    packet.tx_header.IDE = CAN_ID_EXT;
    packet.tx_header.RTR = CAN_RTR_DATA;
    packet.tx_header.DLC = 8U;
    packet.tx_header.ExtId =
        ((uint32_t)type << 24) | ((uint32_t)id_data << 8) | motor_id;
    memcpy(packet.tx_data, bytes, sizeof(packet.tx_data));
    const HAL_StatusTypeDef status = CAN_SendTxMessage(&packet);
    if (status == HAL_OK) LingzuTxOk++;
    else if (status == HAL_BUSY) LingzuTxBusy++;
    else LingzuTxErr++;
    return status;
}

static HAL_StatusTypeDef send_frame(const Motor_s *p_motor, uint8_t type,
                                    uint16_t id_data, const uint8_t bytes[8])
{
    return send_data(get_hcan(p_motor), p_motor == NULL ? 0U : p_motor->id,
                     type, id_data, bytes);
}

HAL_StatusTypeDef LingzuControl(Motor_s *p_motor, float torque, float position,
                                float velocity, float kp, float kd)
{
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR ||
        !isfinite(torque) || !isfinite(position) || !isfinite(velocity) ||
        !isfinite(kp) || !isfinite(kd)) return HAL_ERROR;

    uint16_t values[4] = {
        pack_u16(position, LINGZU_POSITION_MIN, LINGZU_POSITION_MAX),
        pack_u16(velocity, LINGZU_VELOCITY_MIN, LINGZU_VELOCITY_MAX),
        pack_u16(kp, LINGZU_KP_MIN, LINGZU_KP_MAX),
        pack_u16(kd, LINGZU_KD_MIN, LINGZU_KD_MAX),
    };
    uint8_t bytes[8];
    for (unsigned i = 0; i < 4U; ++i) {
        bytes[2U * i] = (uint8_t)(values[i] >> 8);
        bytes[2U * i + 1U] = (uint8_t)values[i];
    }
    return send_frame(p_motor, 1U, pack_u16(torque, LINGZU_TORQUE_MIN, LINGZU_TORQUE_MAX), bytes);
}

HAL_StatusTypeDef LingzuMotionControl(Motor_s *p_motor, float kp, float kd)
{
    if (p_motor == NULL) return HAL_ERROR;
    return LingzuControl(p_motor, p_motor->set.tor, p_motor->set.pos,
                         p_motor->set.vel, kp, kd);
}

HAL_StatusTypeDef LingzuWriteParam(Motor_s *p_motor, uint16_t index, float value)
{
    uint32_t raw_value;
    if (!isfinite(value)) return HAL_ERROR;
    memcpy(&raw_value, &value, sizeof(raw_value));
    return LingzuWriteParamU32(p_motor, index, raw_value);
}

HAL_StatusTypeDef LingzuWriteParamU32(Motor_s *p_motor, uint16_t index, uint32_t value)
{
    const uint8_t bytes[8] = {(uint8_t)index, (uint8_t)(index >> 8), 0U, 0U,
        (uint8_t)value, (uint8_t)(value >> 8), (uint8_t)(value >> 16), (uint8_t)(value >> 24)};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 18U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuWriteParamU8(Motor_s *p_motor, uint16_t index, uint8_t value)
{
    uint8_t bytes[8] = {(uint8_t)index, (uint8_t)(index >> 8), 0U, 0U,
                        value, 0U, 0U, 0U};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 18U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuSetMode(Motor_s *p_motor, uint8_t mode)
{
    HAL_StatusTypeDef status;
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    switch (mode) {
        case LINGZU_MODE_MOTION:
        case LINGZU_MODE_PP:
        case LINGZU_MODE_SPEED:
        case LINGZU_MODE_CURRENT:
        case LINGZU_MODE_CSP:
            status = LingzuWriteParamU8(p_motor, 0x7005U, mode);
            if (status == HAL_OK) p_motor->mode = mode;
            return status;
        default:
            return HAL_ERROR;
    }
}

HAL_StatusTypeDef LingzuEnable(Motor_s *p_motor)
{
    static const uint8_t bytes[8] = {0U};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 3U, LINGZU_MASTER_ID, bytes);
}

/**
 * @brief  灵足电机停止运行（通信类型4）
 * @note   官方 SDK 每次使能前都会先发这一帧并置 clear_fault=1，
 *         用来清掉上电时残留的故障锁。若不清，带故障的电机对使能命令
 *         不予应答，也就不会回 Type 2 反馈帧，表现为"永远离线"。
 * @param  p_motor     电机结构体指针
 * @param  clear_fault true 时 Byte0=1，清除故障
 */
HAL_StatusTypeDef LingzuStop(Motor_s *p_motor, bool clear_fault)
{
    uint8_t bytes[8] = {clear_fault ? 1U : 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 4U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuSetActiveReport(Motor_s *p_motor, bool enable)
{
    const uint8_t bytes[8] = {1U, 2U, 3U, 4U, 5U, 6U, enable ? 1U : 0U, 0U};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 24U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuEnableEl05Report(Motor_s *p_motor)
{
    const uint8_t bytes[8] = {1U, 2U, 3U, 4U, 5U, 6U, 1U, 8U};
    return send_frame(p_motor, 24U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuSpeedControl(Motor_s *p_motor)
{
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR || !isfinite(p_motor->set.vel))
        return HAL_ERROR;
    float speed = p_motor->set.vel;
    if (speed > LINGZU_SPEED_LIMIT) speed = LINGZU_SPEED_LIMIT;
    if (speed < -LINGZU_SPEED_LIMIT) speed = -LINGZU_SPEED_LIMIT;
    return LingzuWriteParam(p_motor, 0x700AU, speed);
}

/**
 * @brief  凌足电机电流(力矩)控制
 * @note   将 Motor_s::set.curr 写入凌足电机的电流寄存器(0x7006)，
 *         写入前会做合法性校验并限幅到 ±LINGZU_CURRENT_LIMIT
 * @param  p_motor 电机结构体指针
 * @return HAL_OK 成功；HAL_ERROR 参数非法或非凌足电机
 */
HAL_StatusTypeDef LingzuCurrentControl(Motor_s *p_motor)
{
    // 参数校验：空指针、非凌足电机、电流值非法(NaN/Inf)时直接返回错误
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR || !isfinite(p_motor->set.curr))
        return HAL_ERROR;

    // 取出设定电流并做限幅保护，防止超过电机允许电流
    float current = p_motor->set.curr;
    if (current > LINGZU_CURRENT_LIMIT) current = LINGZU_CURRENT_LIMIT;
    if (current < -LINGZU_CURRENT_LIMIT) current = -LINGZU_CURRENT_LIMIT;

    // 通过参数写入接口(0x7006)下发电流指令
    return LingzuWriteParam(p_motor, 0x7006U, current);
}

HAL_StatusTypeDef LingzuRequestFeedback(Motor_s *p_motor)
{
    const uint8_t bytes[8] = {0x19U, 0x70U, 0U, 0U, 0U, 0U, 0U, 0U};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 17U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuReadParam(Motor_s *p_motor, uint16_t index)
{
    uint8_t bytes[8] = {(uint8_t)index, (uint8_t)(index >> 8), 0U, 0U, 0U, 0U, 0U, 0U};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 17U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuSendTarget(Motor_s *p_motor, float kp, float kd)
{
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    switch (p_motor->mode) {
        case LINGZU_MODE_MOTION: return LingzuMotionControl(p_motor, kp, kd);
        case LINGZU_MODE_PP:
        case LINGZU_MODE_CSP: return LingzuRequestFeedback(p_motor);
        case LINGZU_MODE_SPEED: return LingzuSpeedControl(p_motor);
        case LINGZU_MODE_CURRENT: return LingzuCurrentControl(p_motor);
        default: return HAL_ERROR;
    }
}

#if (GIMBAL_TYPE == GIMBAL_DOUBLE_YAW) && (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL)
/* Pitch uses the working gimbal motion handshake (Type 4/18/3/24), then Type 1.
 * Parameter readback is not part of this path. No gains until fresh RUN feedback. */
#define STOP_PERIOD_MS 40U
#define FEEDBACK_TIMEOUT_MS 100U
#define HANDSHAKE_PERIOD_MS 30U
#define STARTUP_RETRY_MS 1000U
#define NEUTRAL_HOLD_MS 300U
#define STICK_DEADBAND 30
#define HOME_MAX_SPEED_RAD_S DOUBLE_YAW_PITCH_RC_MAX_RATE
/* 实车 MIT+重力/力矩前馈常残留 ~50–60 mrad；过严会导致永远 !home_reached，摇杆被屏蔽。 */
#define HOME_POSITION_TOLERANCE_RAD 0.080f
#define HOME_STOPPED_SPEED_RAD_S 0.08f
#define HOME_SETTLE_MS 150U
#define HOME_TIMEOUT_MS 60000U
/* 接近零位但未进 settle 时，超时后仍放行手动，避免“在线却不受控”。 */
#define HOME_SOFT_ACCEPT_RAD 0.120f
#define HOME_SOFT_ACCEPT_MS 5000U
#define HOME_TURN_RAD 6.283185307f
#define CONFIGURATION_MAX_SEND_ATTEMPTS 3U

typedef enum {
    WAIT_NEUTRAL, WAIT_ARM, SEND_STOP, WRITE_MODE, ENABLE_MOTOR,
    ENABLE_REPORT, WAIT_RUNNING, RUNNING, LOCKED
} PitchState;
typedef struct {
    uint32_t feedback_count, last_feedback;
    uint16_t angle_raw, velocity_raw;
    uint8_t motor_state, faults;
} PitchReply;
static volatile PitchReply replies;
static Motor_s motor;
static PitchState state, failed_phase;
static HAL_StatusTypeDef failed_status;
static float pitch_position;
static float pitch_joint_target;
static float pitch_joint_velocity;
static float pitch_imu_err;
static float pitch_rate_cmd;
static float pitch_torque_ff;
static bool pitch_imu_track;
static bool pitch_position_seen, board_link_online;
static bool pitch_observe_only;
static bool startup_retry_pending, neutral_timing, home_settling, home_reached;
static uint32_t startup_retry_since, neutral_since, last_stop, last_status;
static uint32_t last_handshake, enable_sent_at, previous_feedback, last_control;
static uint32_t last_motion_queued;
static uint32_t home_started_at, home_settled_at;
static uint8_t configuration_attempts;

void LingzuPitchSetLinkOnline(bool online) { board_link_online = online; }
bool LingzuPitchOnline(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const bool online = replies.feedback_count && replies.faults == 0U &&
        (!PITCH_OFFLINE_PROTECTION_ENABLE ||
         (uint32_t)(HAL_GetTick() - replies.last_feedback) < FEEDBACK_TIMEOUT_MS);
    __set_PRIMASK(mask);
    return online;
}
bool LingzuPitchMitReady(void)
{
    return state == RUNNING && home_reached;
}
void LingzuPitchReceive(const CAN_HandleTypeDef *bus, uint32_t id, const uint8_t data[8])
{
    if (bus != (GIMBAL_DIRECT_PITCH_CAN == 1U ? &hcan1 : &hcan2) ||
        (uint8_t)id != LINGZU_MASTER_ID ||
        (uint8_t)(id >> 8) != GIMBAL_DIRECT_PITCH_ID ||
        ((id >> 24) & 0x1FU) != 2U) return;
    replies.angle_raw = ((uint16_t)data[0] << 8) | data[1];
    replies.velocity_raw = ((uint16_t)data[2] << 8) | data[3];
    replies.faults = (id >> 16) & 0x3FU;
    replies.motor_state = (id >> 22) & 3U;
    replies.last_feedback = HAL_GetTick();
    replies.feedback_count++;
}
static float DecodeCenteredFeedback(uint16_t raw, float limit)
{
    return ((float)raw * (2.0f / 65535.0f) - 1.0f) * limit;
}
static float RelativeToZero(float angle)
{
    return remainderf(angle - GIMBAL_EL05_PITCH_ZERO_RAD, HOME_TURN_RAD);
}
/* Joint-space gravity: CAD model about pitch X, g = -Z. */
static float PitchGravityTorqueNm(float joint_rad)
{
    if (!isfinite(joint_rad)) return 0.0f;
    return GIMBAL_PITCH_GRAVITY_SCALE *
           (GIMBAL_PITCH_GRAVITY_COS_NM * cosf(joint_rad) +
            GIMBAL_PITCH_GRAVITY_SIN_NM * sinf(joint_rad));
}
/* Scale outbound joint rate in the soft-limit margin; 0 at/over the stop. */
static float PitchLimitOutboundScale(float joint_rad, float joint_rate)
{
    if (!isfinite(joint_rad) || !isfinite(joint_rate) || joint_rate == 0.0f)
        return 1.0f;
    const float margin = GIMBAL_PITCH_LIMIT_MARGIN;
    if (!(margin > 0.0f)) return 1.0f;
    if (joint_rate > 0.0f) {
        const float room = GIMBAL_UPPER_LIMIT_PITCH - joint_rad;
        if (room <= 0.0f) return 0.0f;
        if (room < margin) return room / margin;
    } else {
        const float room = joint_rad - GIMBAL_LOWER_LIMIT_PITCH;
        if (room <= 0.0f) return 0.0f;
        if (room < margin) return room / margin;
    }
    return 1.0f;
}
float LingzuPitchMotorPosition(void) { return pitch_position; }
float LingzuPitchJointPosition(void)
{
    return pitch_position_seen ? motor.direction * RelativeToZero(pitch_position) : 0.0f;
}
void LingzuPitchSetJointTarget(float target_rad)
{
    if (!isfinite(target_rad)) return;
    if (target_rad > GIMBAL_UPPER_LIMIT_PITCH) target_rad = GIMBAL_UPPER_LIMIT_PITCH;
    if (target_rad < GIMBAL_LOWER_LIMIT_PITCH) target_rad = GIMBAL_LOWER_LIMIT_PITCH;
    pitch_joint_target = target_rad;
}
void LingzuPitchSetJointVelocity(float velocity_rad_s)
{
    pitch_joint_velocity = isfinite(velocity_rad_s) ?
        fmaxf(-DOUBLE_YAW_PITCH_JOINT_VEL_MAX,
              fminf(DOUBLE_YAW_PITCH_JOINT_VEL_MAX, velocity_rad_s)) : 0.0f;
}
void LingzuPitchSetTorqueFeedforward(float torque_nm)
{
    if (!isfinite(torque_nm)) return;
    pitch_torque_ff = fmaxf(LINGZU_TORQUE_MIN, fminf(LINGZU_TORQUE_MAX, torque_nm));
}
void LingzuPitchSetImuTrack(float imu_pitch_err_rad, float rate_cmd_rad_s,
                            float torque_ff_nm)
{
    pitch_imu_track = true;
    pitch_imu_err = isfinite(imu_pitch_err_rad) ? imu_pitch_err_rad : 0.0f;
    pitch_rate_cmd = isfinite(rate_cmd_rad_s) ?
        fmaxf(-DOUBLE_YAW_PITCH_JOINT_VEL_MAX,
              fminf(DOUBLE_YAW_PITCH_JOINT_VEL_MAX, rate_cmd_rad_s)) : 0.0f;
    pitch_torque_ff = isfinite(torque_ff_nm) ? torque_ff_nm : 0.0f;
}
void LingzuPitchClearImuTrack(void)
{
    pitch_imu_track = false;
    pitch_imu_err = 0.0f;
    pitch_rate_cmd = 0.0f;
    pitch_torque_ff = 0.0f;
}
void LingzuPitchSetObserveOnly(bool enable) { pitch_observe_only = enable; }
static HAL_StatusTypeDef ZeroOutput(void)
{
    return LingzuControl(&motor, 0.0f, pitch_position_seen ? pitch_position : 0.0f,
                        0.0f, 0.0f, 0.0f);
}
static void Stop(uint32_t now, const char *fault)
{
    (void)ZeroOutput();
    (void)LingzuStop(&motor, false);
    state = fault == NULL ? WAIT_NEUTRAL : LOCKED;
    neutral_timing = home_settling = home_reached = false;
    pitch_imu_track = false;
    pitch_imu_err = pitch_rate_cmd = pitch_torque_ff = 0.0f;
    pitch_joint_velocity = 0.0f;
    last_stop = now;
    if (fault != NULL) LOGERROR("EL05 locked: %s", fault);
    else LOGINFO("EL05 disarmed");
}
static void StopUntilRearmed(uint32_t now, const char *reason)
{
    Stop(now, NULL);
    startup_retry_pending = true;
    startup_retry_since = now;
    LOGWARNING("EL05 %s; motion rearm retry in %u ms", reason, (unsigned)STARTUP_RETRY_MS);
}
static void BeginArming(uint32_t now)
{
    startup_retry_pending = false;
    configuration_attempts = 0U;
    failed_phase = WAIT_NEUTRAL;
    failed_status = HAL_OK;
    state = SEND_STOP;
    last_handshake = now - HANDSHAKE_PERIOD_MS;
    LOGINFO("EL05 motion startup CAN%u id=%u: clear fault -> mode 0 -> enable -> report",
            (unsigned)motor.can, (unsigned)motor.id);
}
static void ConfigureMotor(const PitchReply *reply, uint32_t now)
{
    if ((uint32_t)(now - last_handshake) < HANDSHAKE_PERIOD_MS) return;
    last_handshake = now;
    HAL_StatusTypeDef status;
    switch (state) {
        case SEND_STOP: status = LingzuStop(&motor, true); break;
        case WRITE_MODE: status = LingzuSetMode(&motor, LINGZU_MODE_MOTION); break;
        case ENABLE_MOTOR:
            previous_feedback = reply->feedback_count;
            enable_sent_at = now;
            status = LingzuEnable(&motor);
            break;
        case ENABLE_REPORT: status = LingzuSetActiveReport(&motor, true); break;
        default: return;
    }
    if (status == HAL_OK) {
        configuration_attempts = 0U;
        state++;
    } else if (status != HAL_BUSY || ++configuration_attempts >= CONFIGURATION_MAX_SEND_ATTEMPTS) {
        failed_phase = state;
        failed_status = status;
        LOGWARNING("EL05 motion phase=%u result=%u CAN%u id=%u ESR=0x%lx",
            (unsigned)state, (unsigned)status, (unsigned)motor.can,
            (unsigned)motor.id, (unsigned long)get_hcan(&motor)->Instance->ESR);
        if (status == HAL_BUSY || status == HAL_TIMEOUT)
            StopUntilRearmed(now, "handshake send failed");
        else
            Stop(now, "handshake send failed");
    }
}
static void RunMotor(const PitchReply *reply, uint32_t now)
{
    const uint32_t elapsed = now - last_control;
    last_control = now;
    if (elapsed > DOUBLE_YAW_CONTROL_MAX_GAP_MS) {
        StopUntilRearmed(now, "control cycle timed out");
        return;
    }
    const float joint_position = motor.direction * RelativeToZero(pitch_position);
    const float velocity = DecodeCenteredFeedback(reply->velocity_raw, LINGZU_FEEDBACK_SPEED_LIMIT);
    if (!home_reached) {
        /* 关节环只在 IMU 姿态尚未参与时保住当前位置。回水平由 WorldPitch 闭环完成。 */
        home_reached = true;
        home_settling = false;
        pitch_joint_target = joint_position;
        pitch_joint_velocity = 0.0f;
        motor.set.pos = pitch_position;
        motor.set.vel = 0.0f;
        LOGINFO("EL05 MIT ready: joint=%d mrad (hold until IMU pitch loop)",
            (int)(joint_position * 1000.0f));
    }
    (void)velocity;
    (void)HOME_POSITION_TOLERANCE_RAD;
    (void)HOME_STOPPED_SPEED_RAD_S;
    (void)HOME_SETTLE_MS;
    (void)HOME_SOFT_ACCEPT_RAD;
    (void)HOME_SOFT_ACCEPT_MS;
    (void)HOME_TIMEOUT_MS;
    (void)home_started_at;
    (void)home_settled_at;

    if (pitch_observe_only) {
        /* Limit-cal: freewheel MIT (kp=kd=τ=0) so the axis can be hand-swept. */
        (void)ZeroOutput();
        motor.set.pos = pitch_position;
        motor.set.vel = 0.0f;
        last_motion_queued = now;
        return;
    }

    float next;
    float target_velocity;
    float torque;
    const bool at_upper = joint_position >= GIMBAL_UPPER_LIMIT_PITCH;
    const bool at_lower = joint_position <= GIMBAL_LOWER_LIMIT_PITCH;
    /* Motor-frame gravity FF: joint model mapped by drive direction. */
    const float gravity_tor =
        (float)motor.direction * PitchGravityTorqueNm(joint_position) +
        GIMBAL_PITCH_MOTION_TORQUE_FF;
    if (pitch_imu_track) {
        /* IMU → joint：角速度与惯性力矩前馈共用 IMU_TO_JOINT（抬头=+joint，低头=+IMU）。
         * 实车 ff-acc/ff-vel：vel 符号正确；acc 未乘此符号时 +tff 变成抬头，已修正。 */
        (void)pitch_imu_err;
        const float joint_rate_cmd =
            DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN * pitch_rate_cmd;
        const float joint_torque_ff =
            DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN * pitch_torque_ff;
        const float scale = PitchLimitOutboundScale(joint_position, joint_rate_cmd);
        next = pitch_position;
        target_velocity = motor.direction * joint_rate_cmd * scale;
        torque = (float)motor.direction * joint_torque_ff + gravity_tor;
        if ((at_upper && joint_rate_cmd > 0.0f) ||
            (at_lower && joint_rate_cmd < 0.0f) || scale <= 0.0f) {
            target_velocity = 0.0f;
            next = pitch_position;
            torque = 0.0f;
        }
    } else {
        const float desired_joint = pitch_joint_target;
        const float target = pitch_position + motor.direction *
            (desired_joint - joint_position);
        /* 允许相对实测位置保留 ±0.15 rad 最大超前量，避免 2ms 单步截断导致 MIT 位置环无法克服重力余差/静摩擦。 */
        const float max_lead = 0.15f;
        motor.set.pos = pitch_position;
        const float delta = target - motor.set.pos;
        next = motor.set.pos + fmaxf(-max_lead, fminf(max_lead, delta));
        float joint_velocity = pitch_joint_velocity;
        const float scale = PitchLimitOutboundScale(joint_position, joint_velocity);
        joint_velocity *= scale;
        target_velocity = motor.direction * joint_velocity;
        torque = gravity_tor;
        const bool outbound_pos =
            (at_upper && delta > 0.0f) || (at_lower && delta < 0.0f);
        if ((at_upper && joint_velocity > 0.0f) ||
            (at_lower && joint_velocity < 0.0f) ||
            scale <= 0.0f || outbound_pos) {
            target_velocity = 0.0f;
            next = pitch_position;
            torque = 0.0f;
        }
    }
    const HAL_StatusTypeDef status = LingzuControl(&motor, torque,
        next, target_velocity, GIMBAL_PITCH_MOTION_KP, GIMBAL_PITCH_MOTION_KD);
    if (status == HAL_OK) {
        motor.set.pos = next;
        motor.set.vel = target_velocity;
        last_motion_queued = now;
    } else if (status != HAL_BUSY) Stop(now, "motion command failed");
    else if ((uint32_t)(now - last_motion_queued) >= DOUBLE_YAW_CONTROL_MAX_GAP_MS)
        StopUntilRearmed(now, "motion command interrupted");
}
void LingzuPitchStep(bool online, bool control_allowed, int16_t stick)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const PitchReply reply = replies;
    __set_PRIMASK(mask);
    const uint32_t now = HAL_GetTick();
    const bool fresh = reply.feedback_count && (uint32_t)(now - reply.last_feedback) < FEEDBACK_TIMEOUT_MS;
    const bool neutral = stick >= -STICK_DEADBAND && stick <= STICK_DEADBAND;
    const bool enabled = online && control_allowed;
    const bool bus_off = (get_hcan(&motor)->Instance->ESR & CAN_ESR_BOFF) != 0U;
    /* 关闭掉线保护时，至少成功接收过一帧后保持在线状态；fresh仍用于诊断。 */
    motor.offline = !reply.feedback_count ||
        (PITCH_OFFLINE_PROTECTION_ENABLE && !fresh);
    if (fresh) {
        pitch_position = DecodeCenteredFeedback(reply.angle_raw, LINGZU_POSITION_LIMIT);
        pitch_position_seen = true;
    }
    if ((uint32_t)(now - last_status) >= 500U) {
        last_status = now;
        LOGINFO("[pitch] motion=1 peer=%u rc=%u control=%u online=%u rx=%lu state=%u fault=0x%x phase=%u failed=%u/%u zero_rel=%d pos=%d mrad",
            (unsigned)board_link_online, (unsigned)online, (unsigned)control_allowed,
            (unsigned)fresh, (unsigned long)reply.feedback_count, (unsigned)reply.motor_state,
            (unsigned)reply.faults, (unsigned)state, (unsigned)failed_phase, (unsigned)failed_status,
            fresh ? (int)(LingzuPitchJointPosition() * 1000.0f) : 0,
            fresh ? (int)(pitch_position * 1000.0f) : 0);
    }
    if (state <= WAIT_ARM || state == LOCKED) {
        if ((uint32_t)(now - last_stop) >= STOP_PERIOD_MS) {
            last_stop = now;
            (void)LingzuStop(&motor, false);
        }
        if (state == LOCKED) {
            /* 故障位/总线关断仍保持硬锁；其余 LOCKED（如历史回零超时）允许中位解锁重试。 */
            if (enabled && board_link_online && neutral && !bus_off &&
                !(fresh && reply.faults) &&
                (uint32_t)(now - last_stop) >= STARTUP_RETRY_MS) {
                if (!neutral_timing) {
                    neutral_timing = true;
                    neutral_since = now;
                } else if ((uint32_t)(now - neutral_since) >= NEUTRAL_HOLD_MS) {
                    LOGWARNING("EL05 unlock after neutral hold; retry arming");
                    state = WAIT_NEUTRAL;
                    neutral_timing = false;
                    startup_retry_pending = false;
                }
            } else {
                neutral_timing = false;
            }
            return;
        }
        if (!online) { state = WAIT_NEUTRAL; neutral_timing = false; }
        else if (!enabled) { state = WAIT_ARM; neutral_timing = false; }
        else if (!board_link_online || !neutral || bus_off ||
                 (fresh && reply.faults) ||
                 (startup_retry_pending && (uint32_t)(now - startup_retry_since) < STARTUP_RETRY_MS)) {
            neutral_timing = false;
        } else {
            if (!neutral_timing) { neutral_timing = true; neutral_since = now; }
            if ((uint32_t)(now - neutral_since) >= NEUTRAL_HOLD_MS) BeginArming(now);
        }
        return;
    }
    if (bus_off || (fresh && reply.faults)) {
        Stop(now, bus_off ? "CAN bus off" : "motor fault");
        return;
    }
    if (!enabled) { Stop(now, NULL); return; }
    if (!board_link_online) {
        (void)ZeroOutput();
        if (state == RUNNING) {
            motor.set.pos = pitch_position;
            last_control = now;
            if (!home_reached) home_started_at = now;
        }
        return;
    }
    if (state < WAIT_RUNNING) {
        ConfigureMotor(&reply, now);
        /* Type 1 itself elicits Type 2 feedback, even with active reporting off. */
        if (state > WAIT_ARM && state < RUNNING) (void)ZeroOutput();
    } else if (state == WAIT_RUNNING) {
        (void)ZeroOutput();
        if (fresh && reply.feedback_count != previous_feedback && reply.motor_state == RUN_MODE) {
            state = RUNNING;
            motor.set.pos = pitch_position;
            last_control = last_motion_queued = home_started_at = now;
            home_settling = home_reached = false;
            LOGINFO("EL05 armed in motion mode; hold joint until IMU pitch loop");
        } else if ((uint32_t)(now - enable_sent_at) >= FEEDBACK_TIMEOUT_MS + HANDSHAKE_PERIOD_MS) {
            failed_phase = WAIT_RUNNING;
            failed_status = HAL_TIMEOUT;
            StopUntilRearmed(now, "enable feedback not confirmed");
        }
    } else if ((PITCH_OFFLINE_PROTECTION_ENABLE && !fresh) ||
               reply.motor_state != RUN_MODE) {
        StopUntilRearmed(now, "running feedback lost or drive stopped");
    } else {
        RunMotor(&reply, now);
    }
}
void LingzuPitchInit(void)
{
    MotorInit(&motor, GIMBAL_DIRECT_PITCH_ID, GIMBAL_DIRECT_PITCH_CAN,
        GIMBAL_DIRECT_PITCH_MOTOR_TYPE, GIMBAL_DIRECT_PITCH_DIRECTION,
        GIMBAL_DIRECT_PITCH_REDUCTION_RATIO, LINGZU_MODE_MOTION);
    replies = (PitchReply){0};
    pitch_joint_target = 0.0f;
    pitch_joint_velocity = 0.0f;
    pitch_imu_track = false;
    pitch_observe_only = false;
    pitch_imu_err = pitch_rate_cmd = 0.0f;
    pitch_torque_ff = GIMBAL_PITCH_MOTION_TORQUE_FF;
    state = failed_phase = WAIT_NEUTRAL;
    failed_status = HAL_OK;
    startup_retry_pending = neutral_timing = false;
    pitch_position_seen = home_settling = home_reached = board_link_online = false;
    pitch_position = 0.0f;
    configuration_attempts = 0U;
    last_stop = HAL_GetTick() - STOP_PERIOD_MS;
    last_status = HAL_GetTick();
}
#endif /* GIMBAL_TYPE == GIMBAL_DOUBLE_YAW */
