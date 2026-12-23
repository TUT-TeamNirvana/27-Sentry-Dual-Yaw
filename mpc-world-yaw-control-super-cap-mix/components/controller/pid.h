/**
  ****************************(C) COPYRIGHT 2016 DJI****************************
  * @file       pid.c/h
  * @brief      pid实现函数，包括初始化，PID计算函数，
  * @note       2026-11-25 移植 LIF basic_framework 的 Improve 标志集：
  *             积分限幅 / 条件抗积分饱和 / 梯形积分 / 变速积分 / 微分先行 /
  *             微分滤波 / 积分滤波 / 输出滤波 / 比例先行。
  *             旧的 PID_calc 与 PID_init 语义完全保留（improve == 0 时逐位一致），
  *             新算法走 PID_calc_dt，按真实 dt 积分，不影响云台/发射/温控。
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. 完成
  *  V1.1.0     Nov-25-2026     LIF port        1. 加入 Improve 改进环节与 dt 计算
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2016 DJI****************************
  */
#ifndef PID_H
#define PID_H
#include "struct_typedef.h"
enum PID_MODE { PID_POSITION = 0, PID_DELTA };

/**
 * @brief PID 改进环节位标志，可用按位或组合
 * @note  未置位的项一律不参与计算，所以 improve = PID_IMPROVE_NONE 时
 *        行为与移植前完全相同。
 */
typedef enum
{
    PID_IMPROVE_NONE = 0u,
    PID_INTEGRAL_LIMIT = 1u << 0,              // 积分限幅（用 integral_limit，0 则默认 max_out*0.5）
    PID_DERIVATIVE_ON_MEASUREMENT = 1u << 1,   // 微分先行：只对反馈微分，给定突变不产生 D 冲击
    PID_TRAPEZOID_INTEGRAL = 1u << 2,          // 梯形积分：(err+last_err)/2*dt
    PID_PROPORTIONAL_ON_MEASUREMENT = 1u << 3, // 比例先行：P 只跟反馈，不跟给定
    PID_OUTPUT_FILTER = 1u << 4,               // 输出一阶低通
    PID_CHANGING_INTEGRATION_RATE = 1u << 5,   // 变速积分：误差大时减弱/停止积分
    PID_DERIVATIVE_FILTER = 1u << 6,           // 微分项一阶低通
    PID_INTEGRAL_FILTER = 1u << 7,             // 积分增量一阶低通（本框架新增，LIF 没有）
    PID_CLAMP_ANTI_WINDUP = 1u << 8,           // 条件抗积分饱和：饱和且同向时不再累加
} PID_Improvement_e;

typedef struct
{
    uint8_t mode;
    //PID 三参数
    fp32 Kp;
    fp32 Ki;   // PID_calc_dt 中单位是"每秒"；PID_calc 中仍是"每次调用"
    fp32 Kd;   // 同上

    fp32 N; // [0,1]滤波器系数, 0为不对输入数据滤波（仅旧 PID_calc 使用）

    fp32 max_out;   //最大输出
    fp32 max_iout;  //最大积分输出

    fp32 set;
    fp32 fdb;

    fp32 out;
    fp32 Pout;
    fp32 Iout;
    fp32 Dout;
    fp32 Dbuf[3];   //微分项 0最新 1上一次 2上上次
    fp32 error[3];  //误差项 0最新 1上一次 2上上次

    /* ================= 以下为 LIF 移植新增 ================= */
    uint32_t improve;    // PID_Improvement_e 位掩码
    fp32 Kff;            // 给定前馈系数：out 里加 Kff*set
    fp32 integral_limit; // 积分项上限，0 表示不配，默认取 max_out*0.5
    fp32 coef_a;         // 变速积分边界 A
    fp32 coef_b;         // 变速积分边界 B（|err|<=B 全速积分）
    fp32 deadband;       // 软死区，误差绝对值小于它时按 0 处理
    fp32 out_lpf_rc;     // 输出滤波 RC，单位 s，0 表示关闭
    fp32 d_lpf_rc;       // 微分滤波 RC，单位 s，0 表示关闭
    fp32 i_lpf_rc;       // 积分滤波 RC，单位 s，0 表示关闭

    fp32 meas_last;   // 上次反馈值（微分先行用）
    fp32 dout_last;   // 上次微分项
    fp32 out_last;    // 上次输出
    fp32 i_term_last; // 上次积分增量
    fp32 dt;          // 上次计算用的时间间隔，s
    uint32_t dwt_cnt; // DWT 计时器
    uint8_t saturated;   // 上周期输出是否被 max_out 限住
    uint8_t in_deadband; // 上周期是否处于软死区
} pid_type_def;

/**
 * @brief 新算法的初始化配置，只给 PID_config 用
 */
typedef struct
{
    uint8_t mode;
    fp32 Kp;
    fp32 Ki;
    fp32 Kd;
    fp32 Kff;

    fp32 max_out;
    fp32 max_iout;
    fp32 integral_limit;

    uint32_t improve;
    fp32 coef_a;
    fp32 coef_b;
    fp32 deadband;
    fp32 out_lpf_rc;
    fp32 d_lpf_rc;
    fp32 i_lpf_rc;
} PID_Config_t;

typedef struct Pid_t
{
    // PID 参数
    fp32 Kp;
    fp32 Ki;
    fp32 Kd;
    fp32 N;  // 滤波器系数

    // 饱和限制
    fp32 max_out;   //最大输出
    fp32 max_iout;  //最大积分输出

    fp32 ref;  // 设定值
    fp32 fdb;  // 反馈值

    // PID 输出
    fp32 out;
    fp32 Pout;
    fp32 Iout;
    fp32 Dout;
} Pid_t;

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
extern void PID_init(
    pid_type_def * pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout);

/**
  * @brief          用完整配置初始化，启用 Improve 改进环节
  * @param[out]     pid: PID结构数据指针
  * @param[in]      cfg: 配置，可先 memset 再填需要的项
  * @retval         none
  */
extern void PID_config(pid_type_def * pid, const PID_Config_t * cfg);

/**
  * @brief          pid计算（旧算法：按"每次调用"积分，不依赖 dt）
  * @param[out]     pid: PID结构数据指针
  * @param[in]      ref: 反馈数据
  * @param[in]      set: 设定值
  * @retval         pid输出
  */
extern fp32 PID_calc(pid_type_def * pid, fp32 ref, fp32 set);

/**
  * @brief          pid计算（LIF 移植版：带 Improve 改进环节，按真实 dt 积分）
  * @param[out]     pid: PID结构数据指针
  * @param[in]      ref: 反馈数据
  * @param[in]      set: 设定值
  * @param[in]      dt: 距上次调用该实例的时间，单位 s；<=0 表示由 DWT 自动测量
  * @retval         pid输出
  * @note           Ki/Kd 单位是"每秒"，与 PID_calc 的"每次调用"不同，换算见
  *                 robot_param_omni_infantry.h 里的 CHASSIS_PID_KI / CHASSIS_PID_KD。
  */
extern fp32 PID_calc_dt(pid_type_def * pid, fp32 ref, fp32 set, fp32 dt);

/**
  * @brief          pid 输出清除
  * @param[out]     pid: PID结构数据指针
  * @retval         none
  */
extern void PID_clear(pid_type_def * pid);

#endif
/*------------------------------ End of File ------------------------------*/
