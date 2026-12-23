#include "pitch_test.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "CAN_cmd_lingzu.h"
#include "bsp_log.h"
#include "pid.h"
#include "user_lib.h"
#include "usbd_cdc_if.h"

#define PITCH_TEST_TX_BUFFER_SIZE 192U

/* CDC 发送是异步的，双缓冲避免下一帧覆盖尚未发送完成的数据。 */
static char pitch_test_tx_buffer[2][PITCH_TEST_TX_BUFFER_SIZE];
static uint8_t pitch_test_tx_buffer_index;

#if GIMBAL_POSITION_HOLD_TEST_ENABLE
typedef struct {
    float yaw_target;
    float yaw_feedback;
    float yaw_output;
    float pitch_target;
    float pitch_feedback;
    float pitch_output;
    uint8_t enabled;
    uint8_t yaw_target_captured;
    uint8_t yaw_offline;
    uint8_t pitch_offline;
} GimbalPositionHoldTelemetry_s;

static pid_type_def yaw_angle_pid;
static pid_type_def yaw_speed_pid;
static pid_type_def pitch_angle_pid;
static pid_type_def pitch_speed_pid;
static bool position_hold_pid_initialized;
static bool yaw_target_captured;
static float yaw_hold_target;
static volatile uint32_t telemetry_sequence;
static volatile GimbalPositionHoldTelemetry_s position_hold_telemetry;

static int32_t FloatToMilli(float value)
{
    if (!(value >= -100000.0f && value <= 100000.0f)) return 0;
    const float scaled = value * 1000.0f;
    return (int32_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

static void FormatMilli(char *buffer, size_t size, int32_t milli)
{
    const uint32_t magnitude =
        milli < 0 ? (uint32_t)(-(int64_t)milli) : (uint32_t)milli;
    (void)snprintf(
        buffer, size, "%s%lu.%03lu", milli < 0 ? "-" : "",
        (unsigned long)(magnitude / 1000U),
        (unsigned long)(magnitude % 1000U));
}

static void InitPositionHoldPid(void)
{
    const fp32 yaw_angle_parameters[3] = {
        YAW_HOLD_ANGLE_KP, YAW_HOLD_ANGLE_KI, YAW_HOLD_ANGLE_KD};
    const fp32 yaw_speed_parameters[3] = {
        YAW_HOLD_SPEED_KP, YAW_HOLD_SPEED_KI, YAW_HOLD_SPEED_KD};
    const fp32 pitch_angle_parameters[3] = {
        PITCH_HOLD_ANGLE_KP, PITCH_HOLD_ANGLE_KI, PITCH_HOLD_ANGLE_KD};
    const fp32 pitch_speed_parameters[3] = {
        PITCH_HOLD_SPEED_KP, PITCH_HOLD_SPEED_KI, PITCH_HOLD_SPEED_KD};

    PID_init(
        &yaw_angle_pid, PID_POSITION, yaw_angle_parameters,
        YAW_HOLD_ANGLE_MAX_OUTPUT, YAW_HOLD_ANGLE_MAX_IOUT);
    PID_init(
        &yaw_speed_pid, PID_POSITION, yaw_speed_parameters,
        YAW_HOLD_SPEED_MAX_OUTPUT, YAW_HOLD_SPEED_MAX_IOUT);
    PID_init(
        &pitch_angle_pid, PID_POSITION, pitch_angle_parameters,
        PITCH_HOLD_ANGLE_MAX_OUTPUT, PITCH_HOLD_ANGLE_MAX_IOUT);
    PID_init(
        &pitch_speed_pid, PID_POSITION, pitch_speed_parameters,
        PITCH_HOLD_SPEED_MAX_OUTPUT, PITCH_HOLD_SPEED_MAX_IOUT);
    position_hold_pid_initialized = true;
}

static void ClearPositionHoldPid(void)
{
    PID_clear(&yaw_angle_pid);
    PID_clear(&yaw_speed_pid);
    PID_clear(&pitch_angle_pid);
    PID_clear(&pitch_speed_pid);
}

static void PublishTelemetry(const GimbalPositionHoldTelemetry_s *telemetry)
{
    telemetry_sequence++;
    position_hold_telemetry = *telemetry;
    telemetry_sequence++;
}

static GimbalPositionHoldTelemetry_s ReadTelemetry(void)
{
    GimbalPositionHoldTelemetry_s snapshot;
    uint32_t before;
    uint32_t after;
    do {
        before = telemetry_sequence;
        snapshot = position_hold_telemetry;
        after = telemetry_sequence;
    } while ((before != after) || ((before & 1U) != 0U));
    return snapshot;
}

void GimbalPositionHoldTestControlStep(Motor_s *yaw_6020, Motor_s *pitch_lingzu)
{
    if (yaw_6020 == NULL || pitch_lingzu == NULL) return;

    if (!position_hold_pid_initialized) InitPositionHoldPid();

    /* MotorInit 默认置 offline=true，因此这里只会锁存第一帧真实的 6020 反馈。 */
    if (!yaw_target_captured && !yaw_6020->offline) {
        yaw_hold_target = yaw_6020->fdb.pos;
        yaw_target_captured = true;
        PID_clear(&yaw_angle_pid);
        PID_clear(&yaw_speed_pid);
    }

    /* 测试模式按要求旁路双轴掉线联锁；掉线标志只用于遥测。 */
    const bool enabled = yaw_target_captured;

    yaw_6020->set.pos = yaw_target_captured ? yaw_hold_target : yaw_6020->fdb.pos;
    pitch_lingzu->set.pos = PITCH_TEST_TARGET_RAD;

    if (enabled) {
        const fp32 yaw_error = theta_format(yaw_hold_target - yaw_6020->fdb.pos);
        yaw_6020->set.vel = PID_calc(&yaw_angle_pid, 0.0f, yaw_error);
        yaw_6020->set.curr =
            PID_calc(&yaw_speed_pid, yaw_6020->fdb.vel, yaw_6020->set.vel);

        pitch_lingzu->set.vel = PID_calc(
            &pitch_angle_pid, pitch_lingzu->fdb.pos, PITCH_TEST_TARGET_RAD);
        pitch_lingzu->set.curr = PID_calc(
            &pitch_speed_pid, pitch_lingzu->fdb.vel, pitch_lingzu->set.vel);
    } else {
        yaw_6020->set.vel = 0.0f;
        yaw_6020->set.curr = 0.0f;
        pitch_lingzu->set.vel = 0.0f;
        pitch_lingzu->set.curr = 0.0f;
        ClearPositionHoldPid();
    }

    const GimbalPositionHoldTelemetry_s telemetry = {
        .yaw_target = yaw_6020->set.pos,
        .yaw_feedback = yaw_6020->fdb.pos,
        .yaw_output = yaw_6020->set.curr,
        .pitch_target = pitch_lingzu->set.pos,
        .pitch_feedback = pitch_lingzu->fdb.pos,
        .pitch_output = pitch_lingzu->set.curr,
        .enabled = enabled ? 1U : 0U,
        .yaw_target_captured = yaw_target_captured ? 1U : 0U,
        .yaw_offline = yaw_6020->offline ? 1U : 0U,
        .pitch_offline = pitch_lingzu->offline ? 1U : 0U,
    };
    PublishTelemetry(&telemetry);
}

void GimbalPositionHoldTestUsbTaskStep(void)
{
    const GimbalPositionHoldTelemetry_s telemetry = ReadTelemetry();
    char value_text[6][20];
    FormatMilli(value_text[0], sizeof(value_text[0]), FloatToMilli(telemetry.yaw_target));
    FormatMilli(value_text[1], sizeof(value_text[1]), FloatToMilli(telemetry.yaw_feedback));
    FormatMilli(value_text[2], sizeof(value_text[2]), FloatToMilli(telemetry.yaw_output));
    FormatMilli(value_text[3], sizeof(value_text[3]), FloatToMilli(telemetry.pitch_target));
    FormatMilli(value_text[4], sizeof(value_text[4]), FloatToMilli(telemetry.pitch_feedback));
    FormatMilli(value_text[5], sizeof(value_text[5]), FloatToMilli(telemetry.pitch_output));

    /* VOFA+：双轴目标/反馈/输出，使能、Yaw 锁存状态、双轴离线。 */
    char *buffer = pitch_test_tx_buffer[pitch_test_tx_buffer_index];
    const int length = snprintf(
        buffer, PITCH_TEST_TX_BUFFER_SIZE,
        "%s,%s,%s,%s,%s,%s,%u,%u,%u,%u\n",
        value_text[0], value_text[1], value_text[2], value_text[3],
        value_text[4], value_text[5], (unsigned)telemetry.enabled,
        (unsigned)telemetry.yaw_target_captured,
        (unsigned)telemetry.yaw_offline, (unsigned)telemetry.pitch_offline);
    if (length <= 0 || length >= (int)PITCH_TEST_TX_BUFFER_SIZE) return;
    if (CDC_Transmit_FS((uint8_t *)buffer, (uint16_t)length) == USBD_OK)
        pitch_test_tx_buffer_index ^= 1U;
}
#else
void GimbalPositionHoldTestControlStep(Motor_s *yaw_6020, Motor_s *pitch_lingzu)
{
    (void)yaw_6020;
    (void)pitch_lingzu;
}
void GimbalPositionHoldTestUsbTaskStep(void) { }
#endif

#if PITCH_LIMIT_TEST_ENABLE
typedef struct {
    float joint_now, joint_min, joint_max;
    float raw_now, raw_min, raw_max;
    uint32_t samples;
    uint32_t last_log_ms;
    bool have_sample;
} PitchLimitStats_s;

static PitchLimitStats_s pitch_limit_stats;

static int32_t LimitMilli(float value)
{
    if (!isfinite(value)) return 0;
    if (value > 100000.0f) value = 100000.0f;
    if (value < -100000.0f) value = -100000.0f;
    const float scaled = value * 1000.0f;
    return (int32_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

void PitchLimitTestControlStep(void)
{
    /* 被动观测：握手进运控后只发零增益 MIT，手拨不顶力矩。 */
    LingzuPitchSetObserveOnly(true);
    LingzuPitchSetLinkOnline(true);
    LingzuPitchClearImuTrack();
    LingzuPitchStep(true, true, 0);

    if (!LingzuPitchOnline()) return;

    const float joint = LingzuPitchJointPosition();
    const float raw = LingzuPitchMotorPosition();
    if (!isfinite(joint) || !isfinite(raw)) return;

    PitchLimitStats_s *s = &pitch_limit_stats;
    s->joint_now = joint;
    s->raw_now = raw;
    if (!s->have_sample) {
        s->joint_min = s->joint_max = joint;
        s->raw_min = s->raw_max = raw;
        s->have_sample = true;
    } else {
        if (joint < s->joint_min) s->joint_min = joint;
        if (joint > s->joint_max) s->joint_max = joint;
        if (raw < s->raw_min) s->raw_min = raw;
        if (raw > s->raw_max) s->raw_max = raw;
    }
    s->samples++;

    const uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - s->last_log_ms) < PITCH_LIMIT_LOG_PERIOD_MS) return;
    s->last_log_ms = now;

    const float soft_lo = s->joint_min + PITCH_LIMIT_SOFT_MARGIN_RAD;
    const float soft_hi = s->joint_max - PITCH_LIMIT_SOFT_MARGIN_RAD;
    LOGINFO(
        "[pitch_lim] j=%d min=%d max=%d soft_lo=%d soft_hi=%d raw=%d rmin=%d rmax=%d n=%lu ready=%u",
        (int)LimitMilli(s->joint_now), (int)LimitMilli(s->joint_min),
        (int)LimitMilli(s->joint_max), (int)LimitMilli(soft_lo),
        (int)LimitMilli(soft_hi), (int)LimitMilli(s->raw_now),
        (int)LimitMilli(s->raw_min), (int)LimitMilli(s->raw_max),
        (unsigned long)s->samples, (unsigned)LingzuPitchMitReady());
}

bool PitchLimitTestGetStats(float *joint_now, float *joint_min, float *joint_max,
                            float *raw_now, float *raw_min, float *raw_max,
                            uint32_t *samples)
{
    const PitchLimitStats_s *s = &pitch_limit_stats;
    if (joint_now) *joint_now = s->joint_now;
    if (joint_min) *joint_min = s->joint_min;
    if (joint_max) *joint_max = s->joint_max;
    if (raw_now) *raw_now = s->raw_now;
    if (raw_min) *raw_min = s->raw_min;
    if (raw_max) *raw_max = s->raw_max;
    if (samples) *samples = s->samples;
    return s->have_sample;
}

void PitchTestUsbTaskStep(void)
{
    float joint_now = 0.0f, joint_min = 0.0f, joint_max = 0.0f;
    float raw_now = 0.0f, raw_min = 0.0f, raw_max = 0.0f;
    uint32_t samples = 0U;
    if (!PitchLimitTestGetStats(&joint_now, &joint_min, &joint_max,
                                &raw_now, &raw_min, &raw_max, &samples)) {
        return;
    }
    /* VOFA FireWater：joint,min,max,soft_lo,soft_hi,raw,rmin,rmax,samples */
    char *buffer = pitch_test_tx_buffer[pitch_test_tx_buffer_index];
    const int length = snprintf(
        buffer, PITCH_TEST_TX_BUFFER_SIZE,
        "%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu\n",
        (long)LimitMilli(joint_now), (long)LimitMilli(joint_min),
        (long)LimitMilli(joint_max),
        (long)LimitMilli(joint_min + PITCH_LIMIT_SOFT_MARGIN_RAD),
        (long)LimitMilli(joint_max - PITCH_LIMIT_SOFT_MARGIN_RAD),
        (long)LimitMilli(raw_now), (long)LimitMilli(raw_min),
        (long)LimitMilli(raw_max), (unsigned long)samples);
    if (length <= 0 || length >= (int)PITCH_TEST_TX_BUFFER_SIZE) return;
    if (CDC_Transmit_FS((uint8_t *)buffer, (uint16_t)length) == USBD_OK)
        pitch_test_tx_buffer_index ^= 1U;
}
#else
void PitchLimitTestControlStep(void) { }
bool PitchLimitTestGetStats(float *joint_now, float *joint_min, float *joint_max,
                            float *raw_now, float *raw_min, float *raw_max,
                            uint32_t *samples)
{
    (void)joint_now;
    (void)joint_min;
    (void)joint_max;
    (void)raw_now;
    (void)raw_min;
    (void)raw_max;
    (void)samples;
    return false;
}
void PitchTestUsbTaskStep(void) { }
#endif
