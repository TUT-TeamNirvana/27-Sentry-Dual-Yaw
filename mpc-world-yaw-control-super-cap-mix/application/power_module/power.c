#include "power.h"
#ifndef POWER_MODULE_STANDALONE
#include "robot_param.h"
#endif

#include <math.h>
#include <string.h>

#define POWER_PI 3.14159265358979323846f
#define POWER_EPSILON 1.0e-7f

static float ClampFloat(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static int16_t FloatToCurrentCommand(float value, int16_t limit)
{
    float bounded;
    if (!isfinite(value) || limit <= 0) return 0;
    bounded = ClampFloat(value, -(float)limit, (float)limit);
    return (int16_t)(bounded >= 0.0f ? bounded + 0.5f : bounded - 0.5f);
}

static float CurrentCommandToTorqueScale(const PowerControllerConfig *config)
{
    if (config == NULL || config->current_command_max <= 0) return 0.0f;
    /* torque_constant_nm_per_a 已是含减速箱的输出轴转矩常数（M3508 约 0.30 N·m/A），不再重复乘减速比。 */
    return config->torque_constant_nm_per_a * config->motor_current_max_a /
           (float)config->current_command_max;
}

void PowerControllerConfigDefault(PowerControllerConfig *config)
{
    size_t i;
    if (config == NULL) return;
    memset(config, 0, sizeof(*config));
    config->k1 = 0.22f;
    config->k2 = 1.20f;
    config->p0 = 2.78f;
    config->power_limit_w = 45.0f;
    config->reduction_ratio = POWER_M3508_REDUCTION_RATIO_DEFAULT;
    config->torque_constant_nm_per_a = POWER_M3508_TORQUE_CONSTANT_DEFAULT;
    config->motor_current_max_a = POWER_M3508_CURRENT_AMP_MAX_DEFAULT;
    config->current_command_max = POWER_M3508_CURRENT_COMMAND_MAX_DEFAULT;
    config->error_proportional_threshold_rad_s = 15.0f;
    config->error_full_threshold_rad_s = 20.0f;
    for (i = 0; i < POWER_MOTOR_COUNT; ++i) config->speed_kp[i] = 1.0f;
}

float PowerRpmToOutputRadPerSec(const PowerControllerConfig *config, float motor_rpm)
{
    if (config == NULL || config->reduction_ratio <= 0.0f) return 0.0f;
    return motor_rpm * POWER_PI / (30.0f * config->reduction_ratio);
}

float PowerCurrentCommandToTorque(const PowerControllerConfig *config, int16_t current_command)
{
    return (float)current_command * CurrentCommandToTorqueScale(config);
}

float PowerComputeSingleMotor(
    const PowerControllerConfig *config, int16_t current_command, float motor_rpm)
{
    float torque;
    float omega;
    if (config == NULL) return 0.0f;
    torque = PowerCurrentCommandToTorque(config, current_command);
    omega = PowerRpmToOutputRadPerSec(config, motor_rpm);
    return torque * omega + config->k1 * fabsf(omega) +
           config->k2 * torque * torque + config->p0 / (float)POWER_MOTOR_COUNT;
}

float PowerComputeTotal(
    const PowerControllerConfig *config,
    const int16_t current_command[POWER_MOTOR_COUNT],
    const float motor_rpm[POWER_MOTOR_COUNT])
{
    size_t i;
    float total = 0.0f;
    if (config == NULL || current_command == NULL || motor_rpm == NULL) return 0.0f;
    for (i = 0; i < POWER_MOTOR_COUNT; ++i)
        total += PowerComputeSingleMotor(config, current_command[i], motor_rpm[i]);
    return total;
}

/* Directly solve the allowed current command, rather than solving torque. */
static int16_t SolveAllocatedCurrent(
    const PowerControllerConfig *config,
    float torque_per_command,
    float feedback_omega,
    float allocated_power,
    int16_t original_current,
    float *quadratic_a,
    float *quadratic_b,
    float *quadratic_c,
    float *discriminant,
    uint8_t *feasible)
{
    float current;
    const float a = config->k2 * torque_per_command * torque_per_command;
    const float b = feedback_omega * torque_per_command;
    const float c = config->k1 * fabsf(feedback_omega) +
                    config->p0 / (float)POWER_MOTOR_COUNT - allocated_power;

    *quadratic_a = a;
    *quadratic_b = b;
    *quadratic_c = c;
    *discriminant = b * b - 4.0f * a * c;
    *feasible = 1U;

    if (fabsf(a) <= POWER_EPSILON)
    {
        if (fabsf(b) <= POWER_EPSILON)
        {
            *feasible = c <= 0.0f;
            return c <= 0.0f ? original_current : 0;
        }
        current = -c / b;
    }
    else if (*discriminant >= 0.0f)
    {
        const float root = sqrtf(*discriminant);
        current = original_current >= 0 ? (-b + root) / (2.0f * a) :
                                          (-b - root) / (2.0f * a);
    }
    else
    {
        /* No real root: use the minimum-power point of the parabola. */
        current = -b / (2.0f * a);
        *feasible = 0U;
    }
    return FloatToCurrentCommand(current, config->current_command_max);
}

/**
 * @brief  底盘功率分配核心：混合转速误差权重与原功率占比，把功率池分给四轮，
 *         再直接反解每轮允许的电流指令，把预测功率压回限制值以内。
 *
 * 功率模型：P = Σ[ τ_i·ω_i + k1·|ω_i| + k2·τ_i² + p0/4 ]
 * 其中 τ_i 为第 i 个电机的输出扭矩，ω_i 为输出轴角速度。
 *
 * @param config        功率控制器配置（电机参数、功率上限、速度环Kp等）
 * @param input         输入：四轮目标转速、实测转速、当前电流指令
 * @param pid_calculate 保留的兼容参数；直接反解电流时不调用
 * @param pid_context   保留的兼容参数
 * @param output        输出：限幅电流、轮功率分配权重及限幅前后预测功率
 */
void PowerControllerApply(
    const PowerControllerConfig *config,
    const PowerControllerInput *input,
    PowerPidCalculateFn pid_calculate,
    void *pid_context,
    PowerControllerOutput *output)
{
    size_t i;
    float torque_per_command;
    float sum_positive_power = 0.0f;
    float sum_error = 0.0f;
    float speed_error[POWER_MOTOR_COUNT] = {0.0f};
    uint8_t have_quadratic = 0U;

    (void)pid_calculate;
    (void)pid_context;
    if (config == NULL || input == NULL || output == NULL) return;
    memset(output, 0, sizeof(*output));
    output->target_scale = 1.0f;
    output->feasible = 1U;
    output->power_before_w = PowerComputeTotal(config, input->current_command, input->speed_rpm);
    for (i = 0; i < POWER_MOTOR_COUNT; ++i)
    {
        output->current_command[i] = input->current_command[i];
        output->scaled_target_rpm[i] = input->target_rpm[i];
    }
    if (config->reduction_ratio <= 0.0f || config->current_command_max <= 0 ||
        config->k2 < 0.0f || !isfinite(config->power_limit_w))
    {
        output->feasible = 0U;
        output->power_after_w = output->power_before_w;
    }
    else if (!(output->power_before_w > config->power_limit_w))
    {
        output->power_after_w = output->power_before_w;
    }
    else
    {
        torque_per_command = CurrentCommandToTorqueScale(config);
        output->allocatable_power_w = config->power_limit_w;

        /* First pass: reproduce the source module's complete power pool. */
        for (i = 0; i < POWER_MOTOR_COUNT; ++i)
        {
            output->command_power_w[i] = PowerComputeSingleMotor(
                config, input->current_command[i], input->speed_rpm[i]);
            /* Source thresholds are based on rotor angular-velocity error. */
            speed_error[i] = fabsf(input->target_rpm[i] - input->speed_rpm[i]) *
                             POWER_PI / 30.0f;
            if (output->command_power_w[i] <= POWER_EPSILON)
                output->allocatable_power_w -= output->command_power_w[i];
            else
            {
                sum_positive_power += output->command_power_w[i];
                sum_error += speed_error[i];
            }
        }

        if (sum_error > config->error_full_threshold_rad_s)
            output->error_confidence = 1.0f;
        else if (sum_error > config->error_proportional_threshold_rad_s &&
                 config->error_full_threshold_rad_s >
                     config->error_proportional_threshold_rad_s)
            output->error_confidence = ClampFloat(
                (sum_error - config->error_proportional_threshold_rad_s) /
                (config->error_full_threshold_rad_s -
                 config->error_proportional_threshold_rad_s), 0.0f, 1.0f);

        output->limited = 1U;

        /*
         * Blend large-error allocation with proportional allocation, then
         * solve each wheel's allowed current command directly.
         */
        for (i = 0; i < POWER_MOTOR_COUNT; ++i)
        {
            float error_weight = 0.0f;
            float proportional_weight = 0.0f;
            uint8_t motor_feasible;

            if (output->command_power_w[i] <= POWER_EPSILON)
                continue;
            if (sum_error > POWER_EPSILON)
                error_weight = speed_error[i] / sum_error;
            if (sum_positive_power > POWER_EPSILON)
                proportional_weight = output->command_power_w[i] / sum_positive_power;
            output->power_weight[i] = output->error_confidence * error_weight +
                (1.0f - output->error_confidence) * proportional_weight;
            output->allocated_power_w[i] =
                output->power_weight[i] * output->allocatable_power_w;
            output->current_command[i] = SolveAllocatedCurrent(
                config, torque_per_command,
                PowerRpmToOutputRadPerSec(config, input->speed_rpm[i]),
                output->allocated_power_w[i], input->current_command[i],
                &output->motor_quadratic_a[i], &output->motor_quadratic_b[i],
                &output->motor_quadratic_c[i], &output->motor_discriminant[i],
                &motor_feasible);
            output->quadratic_a += output->motor_quadratic_a[i];
            output->quadratic_b += output->motor_quadratic_b[i];
            output->quadratic_c += output->motor_quadratic_c[i];
            if (!have_quadratic || output->motor_discriminant[i] < output->discriminant)
            {
                output->discriminant = output->motor_discriminant[i];
                have_quadratic = 1U;
            }
            if (!motor_feasible) output->feasible = 0U;
        }
        output->power_after_w = PowerComputeTotal(
            config, output->current_command, input->speed_rpm);
    }
    for (i = 0; i < POWER_MOTOR_COUNT; ++i)
        output->motor_power_w[i] = PowerComputeSingleMotor(
            config, output->current_command[i], input->speed_rpm[i]);
}

void PowerRlsReset(PowerRls *rls, float delta, float k1, float k2)
{
    if (rls == NULL) return;
    rls->covariance[0][0] = delta;
    rls->covariance[0][1] = 0.0f;
    rls->covariance[1][0] = 0.0f;
    rls->covariance[1][1] = delta;
    rls->parameter[0] = k1;
    rls->parameter[1] = k2;
}

void PowerRlsInit(PowerRls *rls, float delta, float lambda, float k1, float k2)
{
    if (rls == NULL) return;
    rls->lambda = lambda > 0.0f && lambda <= 1.0f ? lambda : 1.0f;
    PowerRlsReset(rls, delta > 0.0f ? delta : 1.0f, k1, k2);
}

void PowerRlsUpdate(PowerRls *rls, const float sample[2], float measured_loss_w)
{
    float px[2], gain[2], denominator, error, updated[2][2];
    size_t row, column;
    if (rls == NULL || sample == NULL) return;
    px[0] = rls->covariance[0][0] * sample[0] + rls->covariance[0][1] * sample[1];
    px[1] = rls->covariance[1][0] * sample[0] + rls->covariance[1][1] * sample[1];
    denominator = rls->lambda + sample[0] * px[0] + sample[1] * px[1];
    if (denominator <= 1.0e-12f) return;
    gain[0] = px[0] / denominator;
    gain[1] = px[1] / denominator;
    error = measured_loss_w - sample[0] * rls->parameter[0] - sample[1] * rls->parameter[1];
    rls->parameter[0] += gain[0] * error;
    rls->parameter[1] += gain[1] * error;
    for (row = 0; row < 2U; ++row)
        for (column = 0; column < 2U; ++column)
            updated[row][column] =
                (rls->covariance[row][column] - gain[row] *
                 (sample[0] * rls->covariance[0][column] +
                  sample[1] * rls->covariance[1][column])) / rls->lambda;
    memcpy(rls->covariance, updated, sizeof(updated));
}

uint8_t PowerRlsTryUpdate(
    PowerRls *rls,
    PowerControllerConfig *config,
    const int16_t feedback_current[POWER_MOTOR_COUNT],
    const float feedback_rpm[POWER_MOTOR_COUNT],
    float measured_power_w,
    uint8_t has_previous_power,
    float previous_measured_power_w,
    uint8_t feedback_valid)
{
    size_t i;
    float mech_power_w = 0.0f;
    float sample[2] = {0.0f, 0.0f};
    float measured_loss_w;

    if (rls == NULL || config == NULL || feedback_current == NULL || feedback_rpm == NULL)
        return 0U;
    if (!feedback_valid || !isfinite(measured_power_w))
        return 0U;
    if (config->reduction_ratio <= 0.0f || config->current_command_max <= 0)
        return 0U;
    if (measured_power_w < POWER_RLS_MIN_MEASURED_POWER_W)
        return 0U;
    if (has_previous_power &&
        (!isfinite(previous_measured_power_w) ||
         fabsf(measured_power_w - previous_measured_power_w) > POWER_RLS_MAX_POWER_STEP_W))
        return 0U;

    for (i = 0; i < POWER_MOTOR_COUNT; ++i)
    {
        float torque;
        float omega;
        if (!isfinite(feedback_rpm[i])) return 0U;
        torque = PowerCurrentCommandToTorque(config, feedback_current[i]);
        omega = PowerRpmToOutputRadPerSec(config, feedback_rpm[i]);
        mech_power_w += torque * omega;
        sample[0] += fabsf(omega);
        sample[1] += torque * torque;
    }

    /* 过滤再生制动净负功与静止无激励状态，避免瞬态相位差带偏参数。 */
    if (mech_power_w < 0.0f) return 0U;
    if (sample[0] <= POWER_EPSILON && sample[1] <= POWER_EPSILON) return 0U;

    measured_loss_w = measured_power_w - mech_power_w - config->p0;
    if (!isfinite(measured_loss_w) ||
        measured_loss_w < POWER_RLS_MIN_LOSS_W ||
        measured_loss_w > POWER_RLS_MAX_LOSS_W)
        return 0U;

    PowerRlsUpdate(rls, sample, measured_loss_w);
    if (!isfinite(rls->parameter[0]) || !isfinite(rls->parameter[1]))
    {
        PowerRlsReset(rls, POWER_RLS_INIT_DELTA, config->k1, config->k2);
        return 0U;
    }

    rls->parameter[0] = ClampFloat(rls->parameter[0], POWER_RLS_K1_MIN, POWER_RLS_K1_MAX);
    rls->parameter[1] = ClampFloat(rls->parameter[1], POWER_RLS_K2_MIN, POWER_RLS_K2_MAX);
    config->k1 = rls->parameter[0];
    config->k2 = rls->parameter[1];
    return 1U;
}

/* ---------------- shaobing_base omni-chassis adapter ---------------- */
#ifndef POWER_MODULE_STANDALONE
#if CHASSIS_TYPE == CHASSIS_OMNI_WHEEL
#include "CAN_receive.h"
#include "SupCap.h"
#include "chassis_omni.h"
#include "main.h"
#include "referee.h"

extern Chassis_s chassis;
extern PID_t chassis_pid;

static PowerControllerConfig chassis_power_config;
static PowerControllerOutput chassis_power_debug;
static PowerEnergyStatus chassis_energy_debug;
static PowerRls chassis_power_rls;
static uint8_t chassis_power_initialized;
static uint8_t chassis_energy_boost_enabled = 1U;
static uint32_t chassis_cap_feedback_count;
static uint32_t chassis_rls_last_cap_fdb_count;
static uint32_t chassis_rls_update_count;
static float chassis_rls_prev_power_w;
static uint8_t chassis_rls_has_prev_power;

#define POWER_ENERGY_REFEREE_SURVIVAL_J     50.0f
#define POWER_ENERGY_REFEREE_FULL_J         60.0f
#define POWER_ENERGY_PD_KP                  50.0f
#define POWER_ENERGY_PD_KD                  0.2f
#define POWER_ENERGY_D_FILTER               0.2f
#define POWER_ENERGY_MIN_POWER_COEFFICIENT  0.8f
#define POWER_ENERGY_NO_FEEDBACK_COEFFICIENT 0.85f

typedef struct
{
    float previous_error;
    float filtered_derivative;
    uint8_t initialized;
} PowerEnergyPd;

static PowerEnergyPd energy_pd_base;
static PowerEnergyPd energy_pd_full;
static uint8_t energy_feedback_source;
static float chassis_energy_last_base_power = (float)SUP_CAP_DEFAULT_POWER_LIMIT;

static void PowerEnergyPdReset(PowerEnergyPd *pd)
{
    memset(pd, 0, sizeof(*pd));
}

static float PowerEnergyPdUpdate(PowerEnergyPd *pd, float target, float feedback)
{
    const float error = sqrtf(fmaxf(target, 0.0f)) - sqrtf(fmaxf(feedback, 0.0f));
    float difference = 0.0f;
    if (pd->initialized)
        difference = error - pd->previous_error;
    else
        pd->initialized = 1U;
    pd->filtered_derivative = POWER_ENERGY_D_FILTER * pd->filtered_derivative +
        (1.0f - POWER_ENERGY_D_FILTER) * difference;
    pd->previous_error = error;
    return ClampFloat(
        POWER_ENERGY_PD_KP * error + POWER_ENERGY_PD_KD * pd->filtered_derivative,
        -POWER_ENERGY_MAX_CAP_DISCHARGE_W, POWER_ENERGY_MAX_CAP_DISCHARGE_W);
}

static void PowerEnergySelectSource(uint8_t source)
{
    if (source == energy_feedback_source) return;
    energy_feedback_source = source;
    PowerEnergyPdReset(&energy_pd_base);
    PowerEnergyPdReset(&energy_pd_full);
}

static float PowerEnergyUpdate(void)
{
    SupCapMeasure_s cap;
    uint16_t referee_limit = SUP_CAP_DEFAULT_POWER_LIMIT;
    uint16_t energy_buffer = SUP_CAP_DEFAULT_ENERGY_BUFFER;
    const uint32_t now = HAL_GetTick();
#if REFEREE_POWER_LIMIT_ENABLE
    const uint8_t referee_valid =
        GetRefereePowerData(&referee_limit, &energy_buffer) ? 1U : 0U;
#else
    /* 脱离裁判系统测试时，默认功率和缓冲值作为可信基准。 */
    const uint8_t referee_valid = 1U;
#endif
    float base_power;
    float minimum_power;
    float base_target;
    float full_target;

    memset(&cap, 0, sizeof(cap));
    GetSupCapMeasure(&cap);
    chassis_cap_feedback_count = cap.feedback_count;
    const uint8_t cap_valid =
        cap.feedback_count > 0U &&
        (uint32_t)(now - cap.last_fdb_time) < SUP_CAP_FEEDBACK_TIMEOUT_MS &&
        (cap.status_flags & SUP_CAP_FAULT_MASK) == 0U &&
        !cap.output_disabled && isfinite(cap.chassis_power);

    if (referee_valid)
    {
        base_power = (float)referee_limit;
        chassis_energy_last_base_power = base_power;
    }
    else if (cap_valid && cap.chassis_power_limit >= SUP_CAP_REFEREE_POWER_MIN &&
             cap.chassis_power_limit <= SUP_CAP_REFEREE_POWER_MAX)
    {
        base_power = (float)cap.chassis_power_limit;
        chassis_energy_last_base_power = base_power;
    }
    else
        base_power = chassis_energy_last_base_power;

    memset(&chassis_energy_debug, 0, sizeof(chassis_energy_debug));
    chassis_energy_debug.referee_power_limit_w = base_power;
    chassis_energy_debug.referee_energy_buffer = energy_buffer;
    chassis_energy_debug.cap_reported_power_limit_w = cap.chassis_power_limit;
    chassis_energy_debug.cap_energy = cap.cap_energy;
    chassis_energy_debug.cap_status_flags = cap.status_flags;
    chassis_energy_debug.cap_feedback_valid = cap_valid;
    chassis_energy_debug.referee_feedback_valid = referee_valid;
    chassis_energy_debug.measured_chassis_power_w =
        isfinite(cap.chassis_power) ? cap.chassis_power : 0.0f;
    chassis_energy_debug.boost_enabled = chassis_energy_boost_enabled;
    minimum_power = base_power * POWER_ENERGY_MIN_POWER_COEFFICIENT;

    if (cap_valid)
    {
        PowerEnergySelectSource(1U);
        chassis_energy_debug.using_cap_energy = 1U;
        chassis_energy_debug.energy_feedback = (float)cap.cap_energy;
        base_target = POWER_ENERGY_CAP_SURVIVAL_RAW;
        full_target = POWER_ENERGY_CAP_FULL_RAW;
        chassis_energy_debug.power_upper_limit_w =
            base_power + POWER_ENERGY_MAX_CAP_DISCHARGE_W;
        chassis_energy_debug.requested_power_w = chassis_energy_boost_enabled ?
            chassis_energy_debug.power_upper_limit_w : base_power;
    }
    else if (referee_valid)
    {
        /* No trusted capacitor output: referee buffer may reduce, never boost, power. */
        PowerEnergySelectSource(2U);
        chassis_energy_debug.energy_feedback = ClampFloat(
            (float)energy_buffer, 0.0f, POWER_ENERGY_REFEREE_FULL_J);
        base_target = POWER_ENERGY_REFEREE_SURVIVAL_J;
        full_target = POWER_ENERGY_REFEREE_FULL_J;
        chassis_energy_debug.power_upper_limit_w = base_power;
        chassis_energy_debug.requested_power_w = base_power;
    }
    else
    {
        PowerEnergySelectSource(0U);
        chassis_energy_debug.power_upper_limit_w =
            base_power * POWER_ENERGY_NO_FEEDBACK_COEFFICIENT;
        chassis_energy_debug.requested_power_w = chassis_energy_debug.power_upper_limit_w;
        chassis_energy_debug.base_max_power_w = chassis_energy_debug.power_upper_limit_w;
        chassis_energy_debug.full_max_power_w = chassis_energy_debug.power_upper_limit_w;
        chassis_energy_debug.final_power_limit_w = chassis_energy_debug.power_upper_limit_w;
        return chassis_energy_debug.final_power_limit_w;
    }

    chassis_energy_debug.base_pd_output_w = PowerEnergyPdUpdate(
        &energy_pd_base, base_target, chassis_energy_debug.energy_feedback);
    chassis_energy_debug.full_pd_output_w = PowerEnergyPdUpdate(
        &energy_pd_full, full_target, chassis_energy_debug.energy_feedback);
    chassis_energy_debug.base_max_power_w = ClampFloat(
        fmaxf(base_power - chassis_energy_debug.base_pd_output_w, minimum_power),
        minimum_power, chassis_energy_debug.power_upper_limit_w);
    chassis_energy_debug.full_max_power_w = ClampFloat(
        fmaxf(base_power - chassis_energy_debug.full_pd_output_w, minimum_power),
        minimum_power, chassis_energy_debug.base_max_power_w);
    chassis_energy_debug.final_power_limit_w = ClampFloat(
        chassis_energy_debug.requested_power_w,
        chassis_energy_debug.full_max_power_w,
        chassis_energy_debug.base_max_power_w);
    return chassis_energy_debug.final_power_limit_w;
}

const PowerControllerOutput *PowerLimitGetDebug(void)
{
    return &chassis_power_debug;
}

const PowerEnergyStatus *PowerEnergyGetDebug(void)
{
    return &chassis_energy_debug;
}

void PowerEnergySetBoostEnabled(uint8_t enabled)
{
    chassis_energy_boost_enabled = enabled ? 1U : 0U;
}

/**
 * @brief  底盘功率限幅入口：把底盘当前的控制量打包成通用功率控制器的输入，
 *         调用 PowerControllerApply 进行超功率约束，再把限幅后的电流写回底盘。
 *         由 chassis_task 在 ChassisConsole 之后、ChassisSendCmd 之前调用。
 */
void ChassisPowerLimit(void)
{
    PowerControllerInput input;
    int16_t feedback_current[POWER_MOTOR_COUNT];
    size_t i;

    // 首次调用时用默认参数初始化配置（k1/k2/p0、M3508 电机参数等）
    if (!chassis_power_initialized)
    {
        PowerControllerConfigDefault(&chassis_power_config);
        chassis_power_config.current_command_max = (int16_t)MAX_OUT_OMNI_VEL;
        PowerRlsInit(
            &chassis_power_rls, POWER_RLS_INIT_DELTA, POWER_RLS_LAMBDA,
            chassis_power_config.k1, chassis_power_config.k2);
        chassis_rls_last_cap_fdb_count = 0U;
        chassis_rls_update_count = 0U;
        chassis_rls_prev_power_w = 0.0f;
        chassis_rls_has_prev_power = 0U;
        chassis_power_initialized = 1U;
    }

    /* 四个全向轮都是 M3508，减速比一致，取 wheel[0] 即可。 */
    chassis_power_config.reduction_ratio = chassis.wheel[0].reduction_ratio;
    /* 能量环先根据超电/裁判反馈生成实时Pmax，再交给功率分配环。 */
    chassis_power_config.power_limit_w = PowerEnergyUpdate();

    for (i = 0; i < POWER_MOTOR_COUNT; ++i)
    {
        /* 底盘 PID 使用转子角速度(rad/s)，通用控制器使用转子转速(rpm)，需统一单位。 */
        input.target_rpm[i] = chassis.set[i] / RPM_TO_OMEGA;         // 目标转速：rad/s → rpm
        input.speed_rpm[i] = chassis.feedback[i] / RPM_TO_OMEGA;     // 实测转速：rad/s → rpm
        input.current_command[i] = FloatToCurrentCommand(
            chassis.wheel[i].set.curr, chassis_power_config.current_command_max);  // 量化电流指令
        feedback_current[i] = FloatToCurrentCommand(
            chassis.wheel[i].fdb.curr, chassis_power_config.current_command_max);  // 实测反馈电流
        /* 速度环 Kp 同步换算成 rpm 单位，保证限幅时“速度误差→电流修正”比例一致。 */
        chassis_power_config.speed_kp[i] = chassis_pid.wheel_velocity[i].Kp * RPM_TO_OMEGA;
    }

    /* 仅在收到新的有效超电 0x051 帧时运行门控 RLS，避免 500Hz 重复喂入同一帧。 */
    if (!chassis_energy_debug.cap_feedback_valid)
    {
        chassis_rls_has_prev_power = 0U;
    }
    else if (chassis_cap_feedback_count != chassis_rls_last_cap_fdb_count)
    {
        if (PowerRlsTryUpdate(
                &chassis_power_rls, &chassis_power_config,
                feedback_current, input.speed_rpm,
                chassis_energy_debug.measured_chassis_power_w,
                chassis_rls_has_prev_power, chassis_rls_prev_power_w,
                chassis_energy_debug.cap_feedback_valid))
        {
            chassis_rls_update_count++;
        }
        chassis_rls_last_cap_fdb_count = chassis_cap_feedback_count;
        chassis_rls_prev_power_w = chassis_energy_debug.measured_chassis_power_w;
        chassis_rls_has_prev_power = 1U;
    }
    chassis_energy_debug.rls_k1 = chassis_power_config.k1;
    chassis_energy_debug.rls_k2 = chassis_power_config.k2;
    chassis_energy_debug.rls_update_count = chassis_rls_update_count;

    /* 调用完整功率分配算法，超功率时直接反解各轮允许的电流指令。 */
    PowerControllerApply(
        &chassis_power_config, &input, NULL, NULL, &chassis_power_debug);
    /* 把限幅后的电流写回底盘，随后由 ChassisSendCmd 通过 CAN 发送给电机。 */
    for (i = 0; i < POWER_MOTOR_COUNT; ++i)
        chassis.wheel[i].set.curr = (float)chassis_power_debug.current_command[i];
}

#else
static PowerControllerOutput chassis_power_debug;
static PowerEnergyStatus chassis_energy_debug;
const PowerControllerOutput *PowerLimitGetDebug(void) { return &chassis_power_debug; }
const PowerEnergyStatus *PowerEnergyGetDebug(void) { return &chassis_energy_debug; }
void PowerEnergySetBoostEnabled(uint8_t enabled) { (void)enabled; }
void ChassisPowerLimit(void) { }
#endif
#endif
