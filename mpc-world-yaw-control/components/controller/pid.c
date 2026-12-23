/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       pid.c/h
  * @brief      pid实现函数，包括初始化，PID计算函数，
  * @note       2026-11-25 增加 PID_calc_dt / PID_config：从 LIF basic_framework
  *             移植 Improve 标志集（积分限幅、条件抗积分饱和、梯形积分、变速积分、
  *             微分先行、微分滤波、积分滤波、输出滤波、比例先行、软死区），
  *             并按 DWT 测得的真实 dt 做积分/微分。
  *             PID_calc 保持原样，未启用 Improve 的模块行为不变。
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. 完成
  *  V1.1.0     Nov-25-2026     LIF port        1. 加入 Improve 改进环节与 dt 计算
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "pid.h"

#include "bsp_dwt.h"
#include "main.h"
#include <math.h>

#define LimitMax(input, max)       \
    {                              \
        if (input > max) {         \
            input = max;           \
        } else if (input < -max) { \
            input = -max;          \
        }                          \
    }

/* 一阶低通：y = last + dt/(rc+dt) * (now-last)。rc<=0 视为不滤波。 */
static fp32 PidLowPass(fp32 now, fp32 last, fp32 rc, fp32 dt)
{
    if (rc <= 0.0f || dt <= 0.0f)
        return now;
    const fp32 alpha = dt / (rc + dt);
    return last + alpha * (now - last);
}

/**
  * @brief          pid struct data init
  * @param[out]     pid: PID结构数据指针
  * @param[in]      mode: PID_POSITION:普通PID
  *                 PID_DELTA: 差分PID
  * @param[in]      PID: 0: kp, 1: ki, 2:kd
  * @param[in]      max_out: pid最大输出
  * @param[in]      max_iout: pid最大积分输出
  * @retval         none
  */
void PID_init(pid_type_def * pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout)
{
    if (pid == NULL || PID == NULL) {
        return;
    }
    pid->mode = mode;
    pid->Kp = PID[0];
    pid->Ki = PID[1];
    pid->Kd = PID[2];
    pid->N = 0.0f;
    pid->max_out = max_out;
    pid->max_iout = max_iout;
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->error[0] = pid->error[1] = pid->error[2] = pid->Pout = pid->Iout = pid->Dout = pid->out =
        0.0f;

    /* Improve 改进环节默认全关，旧行为不变。 */
    pid->improve = PID_IMPROVE_NONE;
    pid->Kff = 0.0f;
    pid->integral_limit = 0.0f;
    pid->coef_a = 0.0f;
    pid->coef_b = 0.0f;
    pid->deadband = 0.0f;
    pid->out_lpf_rc = 0.0f;
    pid->d_lpf_rc = 0.0f;
    pid->i_lpf_rc = 0.0f;
    pid->meas_last = 0.0f;
    pid->dout_last = 0.0f;
    pid->out_last = 0.0f;
    pid->i_term_last = 0.0f;
    pid->dt = 0.0f;
    pid->saturated = 0;
    pid->in_deadband = 0;

    /* 记下当前周期数，避免第一次 PID_calc_dt 得到上电以来的总时长。 */
    pid->dwt_cnt = DWT_GetCycleCount();
}

/**
  * @brief          用完整配置初始化，启用 Improve 改进环节
  * @param[out]     pid: PID结构数据指针
  * @param[in]      cfg: 配置结构，未填的项按 0 处理
  * @retval         none
  */
void PID_config(pid_type_def * pid, const PID_Config_t * cfg)
{
    if (pid == NULL || cfg == NULL) {
        return;
    }
    const fp32 gains[3] = {cfg->Kp, cfg->Ki, cfg->Kd};
    PID_init(pid, cfg->mode, gains, cfg->max_out, cfg->max_iout);

    pid->Kff = cfg->Kff;
    pid->improve = cfg->improve;
    pid->integral_limit = cfg->integral_limit;
    pid->coef_a = cfg->coef_a;
    pid->coef_b = cfg->coef_b;
    pid->deadband = cfg->deadband;
    pid->out_lpf_rc = cfg->out_lpf_rc;
    pid->d_lpf_rc = cfg->d_lpf_rc;
    pid->i_lpf_rc = cfg->i_lpf_rc;
}

/**
  * @brief          pid计算
  * @param[out]     pid: PID结构数据指针
  * @param[in]      ref: 反馈数据
  * @param[in]      set: 设定值
  * @retval         pid输出
  * @note           旧算法，保持原样：积分按"每次调用"累加，不依赖 dt。
  */
fp32 PID_calc(pid_type_def * pid, fp32 ref, fp32 set)
{
    if (pid == NULL) {
        return 0.0f;
    }

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;
    if (pid->mode == PID_POSITION) {
        pid->Pout = pid->Kp * pid->error[0];
        pid->Iout += pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        // 对 Dbuf[0] 进行低通滤波
        pid->Dbuf[0] = pid->N * pid->Dbuf[1] + (1.0f - pid->N) * (pid->error[0] - pid->error[1]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        LimitMax(pid->Iout, pid->max_iout);
        pid->out = pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    } else if (pid->mode == PID_DELTA) {
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);
        pid->Iout = pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - 2.0f * pid->error[1] + pid->error[2]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        pid->out += pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    return pid->out;
}

/**
  * @brief          pid计算（LIF 移植版：Improve 改进环节 + 真实 dt）
  * @param[out]     pid: PID结构数据指针
  * @param[in]      ref: 反馈数据
  * @param[in]      set: 设定值
  * @param[in]      dt: 距上次调用该实例的时间，单位 s；<=0 由 DWT 自动测量
  * @retval         pid输出
  */
fp32 PID_calc_dt(pid_type_def * pid, fp32 ref, fp32 set, fp32 dt)
{
    if (pid == NULL) {
        return 0.0f;
    }

    /* dt：调用者没给就自己测，测不到退化到上次的值或 1ms，绝不出现除以 0。 */
    if (!(dt > 0.0f) || !isfinite(dt))
        dt = DWT_GetDeltaT(&pid->dwt_cnt);
    if (!(dt > 0.0f) || !isfinite(dt) || dt > 1.0f)
        dt = (pid->dt > 0.0f && pid->dt <= 1.0f) ? pid->dt : 0.001f;
    pid->dt = dt;

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;

    const fp32 raw_error = set - ref;
    /* 软死区：误差小到噪声量级时按 0 处理，避免输出在零点附近抖动。 */
    pid->in_deadband = (pid->deadband > 0.0f) && (fabsf(raw_error) < pid->deadband);
    pid->error[0] = pid->in_deadband ? 0.0f : raw_error;
    const fp32 error = pid->error[0];

    /* ------------------------- 比例项 ------------------------- */
    pid->Pout = (pid->improve & PID_PROPORTIONAL_ON_MEASUREMENT) ? (-pid->Kp * ref)
                                                                : (pid->Kp * error);

    /* ------------------------- 微分项 ------------------------- */
    if (pid->in_deadband) {
        pid->Dout = 0.0f;
    } else if (pid->improve & PID_DERIVATIVE_ON_MEASUREMENT) {
        /* 微分先行：只对反馈微分，给定阶跃不会产生 D 冲击。 */
        pid->Dout = -pid->Kd * (ref - pid->meas_last) / dt;
    } else {
        pid->Dout = pid->Kd * (error - pid->error[1]) / dt;
    }
    if (pid->improve & PID_DERIVATIVE_FILTER)
        pid->Dout = PidLowPass(pid->Dout, pid->dout_last, pid->d_lpf_rc, dt);

    /* ------------------------- 积分增量 ------------------------- */
    fp32 i_term = pid->Ki * error * dt;

    if (pid->improve & PID_TRAPEZOID_INTEGRAL)
        i_term = pid->Ki * 0.5f * (error + pid->error[1]) * dt;

    if ((pid->improve & PID_CHANGING_INTEGRATION_RATE) && (error * pid->Iout > 0.0f)) {
        /* 变速积分：误差小时全速积分，误差大时减弱直至停止积分。 */
        const fp32 err_abs = fabsf(error);
        const fp32 a = pid->coef_a;
        const fp32 b = pid->coef_b;
        if (err_abs <= b)
            i_term = pid->Ki * error * dt;
        else if ((a > 0.0f) && (err_abs <= a + b))
            i_term *= (a - err_abs + b) / a;
        else
            i_term = 0.0f;
    }

    if (pid->improve & PID_INTEGRAL_FILTER)
        i_term = PidLowPass(i_term, pid->i_term_last, pid->i_lpf_rc, dt);

    /* ------------------ 条件抗积分饱和（Clamp） ------------------ */
    if (pid->improve & PID_CLAMP_ANTI_WINDUP) {
        const fp32 feedforward = pid->Kff * set;
        const fp32 without_i = pid->Pout + pid->Iout + pid->Dout + feedforward;
        if (fabsf(without_i) <= pid->max_out) {
            /* 还没饱和：看加上本周期积分后会不会顶到限幅，会顶到就不加。 */
            const fp32 potential = without_i + i_term;
            if ((fabsf(potential) > pid->max_out) && (potential * error > 0.0f))
                i_term = 0.0f;
        } else if (without_i * error > 0.0f) {
            /* 已经饱和，且积分还想往同方向推：不累加，只允许往回退。 */
            i_term = 0.0f;
        }
    }

    pid->Iout += i_term;
    /* 积分限幅：integral_limit 为 0 表示"未配置"，默认取 max_out 的一半，
     * 这样多数实例不需要单独设值；要不同上限的实例显式给 integral_limit。 */
    {
        const fp32 integral_max =
            (pid->integral_limit > 0.0f) ? pid->integral_limit : (pid->max_out * 0.5f);
        LimitMax(pid->Iout, integral_max);
    }

    /* ------------------------- 输出合成 ------------------------- */
    pid->out = pid->Pout + pid->Iout + pid->Dout + pid->Kff * set;

    if (pid->improve & PID_OUTPUT_FILTER)
        pid->out = PidLowPass(pid->out, pid->out_last, pid->out_lpf_rc, dt);

    pid->saturated = (fabsf(pid->out) > pid->max_out) ? 1u : 0u;
    LimitMax(pid->out, pid->max_out);

    /* 保存历史量供下次计算 */
    pid->meas_last = ref;
    pid->dout_last = pid->Dout;
    pid->out_last = pid->out;
    pid->i_term_last = i_term;

    return pid->out;
}

/**
  * @brief          pid out clear
  * @param[out]     pid: PID struct data point
  * @retval         none
  */
/**
  * @brief          pid 输出清除
  * @param[out]     pid: PID结构数据指针
  * @retval         none
  */
void PID_clear(pid_type_def * pid)
{
    if (pid == NULL) {
        return;
    }

    pid->error[0] = pid->error[1] = pid->error[2] = 0.0f;
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->out = pid->Pout = pid->Iout = pid->Dout = 0.0f;
    pid->fdb = pid->set = 0.0f;

    /* LIF 移植新增的状态一并清零，否则清积分后残余的微分/滤波会突变。 */
    pid->meas_last = 0.0f;
    pid->dout_last = 0.0f;
    pid->out_last = 0.0f;
    pid->i_term_last = 0.0f;
    pid->saturated = 0;
    pid->in_deadband = 0;
    pid->dwt_cnt = DWT_GetCycleCount();
}

/* ============== 以下为测试中的全新PID算法（未接入底盘，保留原样） ============== */

/**
  * @brief          测试内容
  */
void SinglePidParamUpdate(Pid_t * pid, fp32 param[4])
{
    pid->Kp = param[0];
    pid->Ki = param[1];
    pid->Kd = param[2];
    pid->N = param[3];
}

/**
  * @brief          测试内容
  */
void SinglePidInit(Pid_t * pid, fp32 param[4], fp32 max[2])
{
    SinglePidParamUpdate(pid, param);
    pid->max_out = max[0];
    pid->max_iout = max[1];

    pid->ref = 0;
    pid->fdb = 0;

    pid->out = 0;
    pid->Pout = 0;
    pid->Iout = 0;
    pid->Dout = 0;
}

/**
  * @brief          测试内容
  */
void SinglePidCalc(Pid_t * pid, fp32 error, fp32 dt)
{
    pid->Pout = pid->Kp * error;
    pid->Iout += pid->Ki * error * dt;
    pid->Dout = pid->Kd * (pid->N * pid->Pout - pid->Dout);
    pid->out = pid->Pout + pid->Iout + pid->Dout;

    if (pid->out > pid->max_out) {
        pid->out = pid->max_out;
    } else if (pid->out < -pid->max_out) {
        pid->out = -pid->max_out;
    }
    if (pid->Iout > pid->max_iout) {
        pid->Iout = pid->max_iout;
    } else if (pid->Iout < -pid->max_iout) {
        pid->Iout = -pid->max_iout;
    }
}
/*------------------------------ End of File ------------------------------*/
