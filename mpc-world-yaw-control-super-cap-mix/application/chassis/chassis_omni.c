/** Four-corner 45-degree omni chassis. Wheel slots: FL=1 FR=2 RR=3 RL=4.
 * Body frame X forward, Y left, Z up; positive wheel tangent is CCW.
 * Original Polarbear task lifecycle and motor/PID drivers are retained.
 */
#include "robot_param.h"
#if CHASSIS_TYPE == CHASSIS_OMNI_WHEEL
#include "chassis_omni.h"
#include "CAN_receive.h"
#include "CAN_cmd_dji.h"
#include "main.h"
#include "IMU.h"
#include "gimbal.h"
#include "dual_yaw_can.h"
#include "chassis_telemetry.h"
#include "kalman_filter.h"
#include "bsp_log.h"
#include <math.h>
#include <string.h>

/* 下板诊断日志：1 Hz 打印底盘锁定原因。上车前/上车后定位“为什么不动”用。
 * 只读状态、不参与控制；稳定后把 CHASSIS_DIAG_LOG 置 0 即可全部消失。 */
#ifndef CHASSIS_DIAG_LOG
#define CHASSIS_DIAG_LOG 1
#endif

#if CHASSIS_DIAG_LOG
#if CHASSIS_POWER_LIMIT_ENABLE || SUP_CAP_ENABLE
#include "power.h"
#include "SupCap.h"
#endif
static const char *StopReasonName(ChassisStopReason_e r)
{
    switch (r) {
    case CHASSIS_STOP_INITIALIZING:   return "INITIALIZING";
    case CHASSIS_STOP_WAIT_DISABLE:   return "WAIT_DISABLE";
    case CHASSIS_STOP_WAIT_NEUTRAL:   return "WAIT_NEUTRAL";
    case CHASSIS_STOP_SWITCH:         return "SWITCH";
    case CHASSIS_STOP_REMOTE:         return "NO_NAV_FROM_UPBOARD";
    case CHASSIS_STOP_MOTOR:          return "MOTOR_OFFLINE";
    case CHASSIS_STOP_CAN_TX:         return "CAN_TX_FAIL";
    case CHASSIS_STOP_TIMING:         return "TIMING";
    case CHASSIS_STOP_CONFIG:         return "CONFIG";
    case CHASSIS_STOP_IMU:            return "IMU";
    case CHASSIS_STOP_NONE:           return "OK";
    default:                          return "?";
    }
}
static const char *ModeName(ChassisMode_e m)
{
    switch (m) {
    case CHASSIS_LOCK:      return "LOCK";
    case CHASSIS_NO_FOLLOW: return "NO_FOLLOW";
    case CHASSIS_SPIN:      return "SPIN";
    default:                return "?";
    }
}
#endif

_Static_assert(WHEEL_1_ID == 1 && WHEEL_2_ID == 2 && WHEEL_3_ID == 3 && WHEEL_4_ID == 4,
               "CAN 0x200 slots must be FL1 FR2 RR3 RL4");
_Static_assert(WHEEL_1_CAN == 1 && WHEEL_2_CAN == 1 && WHEEL_3_CAN == 1 && WHEEL_4_CAN == 1,
               "Wheel motors belong to CAN1; CAN2 belongs to board communication");
_Static_assert(CHASSIS_DEBUG_FORCE_MODE == 0 && CHASSIS_LOCK_ON_WHEEL_OFFLINE == 1,
               "Do not bypass switches or four-wheel feedback checks");

Chassis_s chassis;
PID_t chassis_pid;
float chassis_feedforward[4]; /* 仅保留RTT字段兼容；纯速度环始终为0。 */
ChassisControlDebug_t chassis_control_debug;
float chassis_body_kalman_debug[2][2]; // Vx/Vy各自K、P，P单位(m/s)^2
static KalmanFilter_t body_kf[2];
static BoardNavigation_t navigation_snapshot;
static ChassisStatus_t status;
static volatile ChassisStatus_t published;
static uint8_t config_ok, stop_seen, have_tick, timing_fault;
static uint32_t previous_tick;
static bool resume_after_link;
static uint8_t body_velocity_filter_ready, body_outer_ready, body_reference_last_valid;
static uint32_t body_outer_last_ms;
static Reference_t body_reference_last;
static float body_vx_correction, body_vy_correction;
static IMUHeading_t imu_snapshot;
static uint8_t yaw_outer_ready;
static uint32_t yaw_outer_last_ms, armed_imu_epoch;
static float yaw_last_target;
static uint8_t heading_ready, heading_outer_ready;
static uint32_t heading_last_ms;
static uint8_t spin_exit_pending;
static float published_wheel_yaw_rate;

/* LIF Improve 集合。这几项都不改线性区响应，只在饱和与噪声边界起作用，
 * 所以开着它们不需要重新整定 Kp/Ki：
 *   PID_INTEGRAL_LIMIT          —— 积分项独立限幅，不再单靠总输出限幅
 *   PID_CLAMP_ANTI_WINDUP       —— 输出饱和且误差同向时停止累加积分（条件抗饱和）
 *   PID_DERIVATIVE_ON_MEASUREMENT —— 微分先行：D 只对反馈微分，
 *                                   推杆目标阶跃时不产生 D 冲击（对齐 LIF 底盘配置） */
#define CHASSIS_PID_IMPROVE_BASE  (PID_INTEGRAL_LIMIT | PID_CLAMP_ANTI_WINDUP)
#define CHASSIS_WHEEL_PID_IMPROVE (CHASSIS_PID_IMPROVE_BASE | PID_DERIVATIVE_ON_MEASUREMENT)

static void ChassisPidInit(pid_type_def *pid, const float gains[3], float max_out, float max_iout,
                           uint32_t improve, float d_lpf_rc)
{
    PID_Config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.mode = PID_POSITION;
    cfg.Kp = gains[0];
    cfg.Ki = gains[1];
    cfg.Kd = gains[2];
    cfg.max_out = max_out;
    cfg.max_iout = max_iout;
    /* 显式传本环的积分上限（四轮即 MAX_IOUT_OMNI_VEL）；传 0 则库内默认 max_out*0.5。
     * 这里坚持显式传值，避免"库默认值一改，底盘参数跟着漂"。 */
    cfg.integral_limit = max_iout;
    cfg.improve = improve;
    cfg.d_lpf_rc = d_lpf_rc;
    PID_config(pid, &cfg);
}

static void ResetYaw(void)
{
    PID_clear(&chassis_pid.yaw_rate);
    yaw_outer_ready=0;
    yaw_outer_last_ms=0;
    yaw_last_target=0;
    chassis_control_debug.yaw_correction=chassis_control_debug.yaw_integral=0;
    chassis_control_debug.yaw_limited=0;
}

static void ResetHeading(void)
{
    PID_clear(&chassis_pid.heading);
    heading_ready=heading_outer_ready=0;
    heading_last_ms=0;
    chassis_control_debug.heading_hold=0;
    chassis_control_debug.heading_target=chassis_control_debug.heading_error=0;
    chassis_control_debug.heading_rate=0;
}

static void ResetMotion(void)
{
    spin_exit_pending=0;
    memset(&chassis_control_debug, 0, sizeof(chassis_control_debug));
    chassis.yaw_delta=0;
    ResetYaw();
    ResetHeading();
    body_velocity_filter_ready = 0;
    memset(chassis_body_kalman_debug, 0, sizeof(chassis_body_kalman_debug));
}

static void PublishStatus(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    published = status;
    published_wheel_yaw_rate = chassis.feedback_body.wz;
    __set_PRIMASK(mask);
}

bool ChassisReadStatus(ChassisStatus_t *result)
{
    if (result == NULL)
        return false;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *result = published;
    __set_PRIMASK(mask);
    /* A stalled control task must not leave the status LED green. */
    if (result->initialized &&
        (uint32_t)(HAL_GetTick() - result->last_update_ms) > CHASSIS_CONTROL_MAX_GAP_MS)
    {
        result->armed = 0;
        result->mode = CHASSIS_LOCK;
        result->reason = CHASSIS_STOP_TIMING;
    }
    return true;
}

bool ChassisReadYawRateEstimate(ChassisYawRateEstimate_t *out)
{
    if (out == NULL) return false;
    ChassisStatus_t snapshot;
    IMUHeading_t imu;
    float wheel_yaw_rate;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    snapshot = published;
    imu = imu_snapshot;
    wheel_yaw_rate = published_wheel_yaw_rate;
    __set_PRIMASK(mask);
    const uint32_t now = HAL_GetTick();
    const bool control_fresh = snapshot.initialized &&
        (uint32_t)(now - snapshot.last_update_ms) <= CHASSIS_CONTROL_MAX_GAP_MS;
    const bool wheel_valid = control_fresh && snapshot.motors_online &&
        isfinite(wheel_yaw_rate);
    const bool imu_valid = imu.ready && isfinite(imu.yaw_rate_rad_s) &&
        (uint32_t)(now - imu.sample_ms) <= IMU_HEADING_MAX_AGE_MS;

    *out = (ChassisYawRateEstimate_t){
        .wheel_yaw_rate_rad_s = wheel_valid ? wheel_yaw_rate : 0.0f,
        .sample_ms = imu_valid ? imu.sample_ms : snapshot.last_update_ms,
    };
    if (imu_valid) {
        out->yaw_rate_rad_s = CHASSIS_IMU_YAW_SIGN * imu.yaw_rate_rad_s;
        out->flags = CHASSIS_YAW_RATE_VALID;
        if (!wheel_valid) out->flags |= CHASSIS_YAW_RATE_DEGRADED;
        else if (fabsf(out->yaw_rate_rad_s - wheel_yaw_rate) >
                 CHASSIS_YAW_RATE_DISAGREE_RAD_S)
            out->flags |= CHASSIS_YAW_RATE_DISAGREE;
        return true;
    }
    if (wheel_valid) {
        out->yaw_rate_rad_s = wheel_yaw_rate;
        out->flags = CHASSIS_YAW_RATE_VALID | CHASSIS_YAW_RATE_DEGRADED;
        return true;
    }
    return false;
}

static void Lock(ChassisStopReason_e reason, uint8_t require_stop)
{
    chassis.mode = CHASSIS_LOCK;
    chassis.spin_flag = status.armed = 0;
    resume_after_link = false;
    status.reason = reason;
    chassis.yaw_delta = 0;
    ResetMotion();
    if (require_stop)
        stop_seen = 0;
}

int GetChassisSpinState(void) { return chassis.spin_flag; }

void ChassisInit(void)
{
    memset(&chassis, 0, sizeof(chassis));
    memset(&status, 0, sizeof(status));
    memset(chassis_feedforward, 0, sizeof(chassis_feedforward));
    stop_seen = have_tick = timing_fault = 0;
    body_velocity_filter_ready = body_outer_ready = body_reference_last_valid = 0;
    body_vx_correction = body_vy_correction = 0;
    body_outer_last_ms = 0;
    body_reference_last = (Reference_t){0};
    imu_snapshot = (IMUHeading_t){0};
    chassis.rc = NULL;
    const float body_gains[3] = {KP_CHASSIS_BODY_VEL, KI_CHASSIS_BODY_VEL, 0};
    /* 数组顺序和CAN 0x200电流槽一致：左前ID1、右前ID2、右后ID3、左后ID4。 */
    const float gains[4][3] = {
        {KP_OMNI_VEL_ID1, KI_OMNI_VEL_ID1, KD_OMNI_VEL_ID1},
        {KP_OMNI_VEL_ID2, KI_OMNI_VEL_ID2, KD_OMNI_VEL_ID2},
        {KP_OMNI_VEL_ID3, KI_OMNI_VEL_ID3, KD_OMNI_VEL_ID3},
        {KP_OMNI_VEL_ID4, KI_OMNI_VEL_ID4, KD_OMNI_VEL_ID4}};
    const float yaw_gains[3] = {KP_CHASSIS_YAW_RATE, KI_CHASSIS_YAW_RATE, KD_CHASSIS_YAW_RATE};
    ChassisPidInit(&chassis_pid.yaw_rate, yaw_gains, MAX_OUT_CHASSIS_YAW_RATE,
                   MAX_IOUT_CHASSIS_YAW_RATE, CHASSIS_PID_IMPROVE_BASE, 0.0f);
    const float heading_gains[3]={KP_CHASSIS_HEADING,KI_CHASSIS_HEADING,KD_CHASSIS_HEADING};
    ChassisPidInit(&chassis_pid.heading, heading_gains, CHASSIS_HEADING_MAX_RATE,
                   MAX_IOUT_CHASSIS_HEADING, CHASSIS_PID_IMPROVE_BASE, 0.0f);
    armed_imu_epoch=0;
    const uint8_t ids[4] = {WHEEL_1_ID, WHEEL_2_ID, WHEEL_3_ID, WHEEL_4_ID};
    const int8_t directions[4] = {WHEEL_1_DIRECTION, WHEEL_2_DIRECTION, WHEEL_3_DIRECTION, WHEEL_4_DIRECTION};
    const float ratios[4] = {WHEEL_1_RATIO, WHEEL_2_RATIO, WHEEL_3_RATIO, WHEEL_4_RATIO};
    /* 只校验当前直接速度控制链使用的参数。 */
    config_ok = isfinite(WHEEL_RADIUS) && WHEEL_RADIUS > 0 &&
        isfinite(WHEEL_CENTER_DISTANCE) && WHEEL_CENTER_DISTANCE > 0 &&
        isfinite(CHASSIS_RC_MAX_SPEED) && CHASSIS_RC_MAX_SPEED > 0 &&
        isfinite(CHASSIS_RC_MAX_VELOCITY) && CHASSIS_RC_MAX_VELOCITY > 0 &&
        isfinite(CHASSIS_BODY_KF_Q) && CHASSIS_BODY_KF_Q > 0 &&
        isfinite(CHASSIS_BODY_KF_R) && CHASSIS_BODY_KF_R > 0 &&
        isfinite(CHASSIS_BODY_KF_P0) && CHASSIS_BODY_KF_P0 > 0 &&
        (CHASSIS_BODY_KF_ENABLE == 0 || CHASSIS_BODY_KF_ENABLE == 1) &&
        isfinite(MAX_IOUT_OMNI_VEL) && MAX_IOUT_OMNI_VEL >= 0 &&
        isfinite(MAX_OUT_OMNI_VEL) && MAX_OUT_OMNI_VEL > 0 && MAX_OUT_OMNI_VEL <= 16384 &&
        (CHASSIS_BODY_VEL_ENABLE == 0 || CHASSIS_BODY_VEL_ENABLE == 1) &&
        isfinite(CHASSIS_BODY_MAX_SPEED) && CHASSIS_BODY_MAX_SPEED >= CHASSIS_RC_MAX_SPEED &&
        isfinite(KP_CHASSIS_BODY_VEL) && KP_CHASSIS_BODY_VEL >= 0 &&
        isfinite(KI_CHASSIS_BODY_VEL) && KI_CHASSIS_BODY_VEL >= 0 &&
        isfinite(MAX_IOUT_CHASSIS_BODY_VEL) && MAX_IOUT_CHASSIS_BODY_VEL >= 0 &&
        isfinite(MAX_OUT_CHASSIS_BODY_VEL) && MAX_OUT_CHASSIS_BODY_VEL > 0 &&
        CHASSIS_BODY_VEL_PERIOD_MS >= CHASSIS_CONTROL_PERIOD_MS &&
        CHASSIS_BODY_VEL_PERIOD_MS % CHASSIS_CONTROL_PERIOD_MS == 0 &&
        isfinite(CHASSIS_BODY_VEL_SETPOINT_DEADZONE) && CHASSIS_BODY_VEL_SETPOINT_DEADZONE >= 0 &&
        (CHASSIS_YAW_RATE_ENABLE==0 || CHASSIS_YAW_RATE_ENABLE==1) &&
        (CHASSIS_IMU_YAW_SIGN==1 || CHASSIS_IMU_YAW_SIGN==-1) &&
        (CHASSIS_GIMBAL_YAW_SIGN==1 || CHASSIS_GIMBAL_YAW_SIGN==-1) &&
        isfinite(KP_CHASSIS_YAW_RATE) && KP_CHASSIS_YAW_RATE>=0 &&
        isfinite(KI_CHASSIS_YAW_RATE) && KI_CHASSIS_YAW_RATE>=0 &&
        isfinite(KD_CHASSIS_YAW_RATE) && KD_CHASSIS_YAW_RATE>=0 &&
        isfinite(MAX_IOUT_CHASSIS_YAW_RATE) && MAX_IOUT_CHASSIS_YAW_RATE>=0 &&
        isfinite(MAX_OUT_CHASSIS_YAW_RATE) && MAX_OUT_CHASSIS_YAW_RATE>0 &&
        isfinite(CHASSIS_YAW_COMMAND_MAX) && CHASSIS_YAW_COMMAND_MAX>=CHASSIS_RC_MAX_VELOCITY &&
        isfinite(CHASSIS_SPIN_WZ) && CHASSIS_SPIN_WZ>0 &&
        isfinite(CHASSIS_SPIN_WZ_LOW) && CHASSIS_SPIN_WZ_LOW>0 &&
        isfinite(CHASSIS_SPIN_WZ_HIGH) && CHASSIS_SPIN_WZ_HIGH>=CHASSIS_SPIN_WZ &&
        CHASSIS_SPIN_WZ>=CHASSIS_SPIN_WZ_LOW &&
        isfinite(CHASSIS_SPIN_MAX_SPEED) && CHASSIS_SPIN_MAX_SPEED>0 &&
        CHASSIS_SPIN_MAX_SPEED<=CHASSIS_RC_MAX_SPEED &&
        isfinite(CHASSIS_SPIN_COMMAND_MAX) &&
        CHASSIS_SPIN_COMMAND_MAX>=CHASSIS_SPIN_WZ_HIGH+MAX_OUT_CHASSIS_YAW_RATE &&
        isfinite(CHASSIS_SPIN_EXIT_RATE) && CHASSIS_SPIN_EXIT_RATE>0 &&
        CHASSIS_SPIN_EXIT_RATE<CHASSIS_SPIN_WZ &&
        CHASSIS_YAW_RATE_PERIOD_MS>=CHASSIS_CONTROL_PERIOD_MS &&
        CHASSIS_YAW_RATE_PERIOD_MS%CHASSIS_CONTROL_PERIOD_MS==0 &&
        (CHASSIS_HEADING_ENABLE==0 || CHASSIS_HEADING_ENABLE==1) &&
        (!CHASSIS_HEADING_ENABLE || CHASSIS_YAW_RATE_ENABLE) &&
        isfinite(KP_CHASSIS_HEADING) && KP_CHASSIS_HEADING>=0 &&
        isfinite(KI_CHASSIS_HEADING) && KI_CHASSIS_HEADING>=0 &&
        isfinite(KD_CHASSIS_HEADING) && KD_CHASSIS_HEADING>=0 &&
        isfinite(MAX_IOUT_CHASSIS_HEADING) && MAX_IOUT_CHASSIS_HEADING>=0 &&
        isfinite(CHASSIS_HEADING_MAX_RATE) && CHASSIS_HEADING_MAX_RATE>0 &&
        CHASSIS_HEADING_MAX_RATE<=CHASSIS_RC_MAX_VELOCITY &&
        isfinite(CHASSIS_HEADING_DEADBAND_RAD) && CHASSIS_HEADING_DEADBAND_RAD>=0 &&
        CHASSIS_HEADING_DEADBAND_RAD<0.1f &&
        CHASSIS_HEADING_PERIOD_MS>=CHASSIS_YAW_RATE_PERIOD_MS &&
        CHASSIS_HEADING_PERIOD_MS%CHASSIS_CONTROL_PERIOD_MS==0;
    for (unsigned i = 0; i < 4; i++)
    {
        for (unsigned j=0;j<3;j++)
            if (!isfinite(gains[i][j]) || gains[i][j]<0) config_ok=0;
        ChassisPidInit(&chassis_pid.wheel_velocity[i], gains[i], MAX_OUT_OMNI_VEL,
                       MAX_IOUT_OMNI_VEL, CHASSIS_WHEEL_PID_IMPROVE, CHASSIS_WHEEL_D_LPF_RC);
        /* 电机速度反馈不滤波；微分项走"微分先行"，未启用微分低通。
         * CHASSIS_WHEEL_D_LPF_RC 仍然传入，但要开 PID_DERIVATIVE_FILTER 才生效。 */
        MotorInit(&chassis.wheel[i], ids[i], CHASSIS_CAN, DJI_M3508, directions[i], ratios[i], 0);
        if ((directions[i] != 1 && directions[i] != -1) || !isfinite(ratios[i]) || ratios[i] <= 0.0f)
            config_ok = 0;
    }
    for (unsigned i = 0; i < 2; i++)
    {
        ChassisPidInit(&chassis_pid.body_velocity[i], body_gains, MAX_OUT_CHASSIS_BODY_VEL,
                       MAX_IOUT_CHASSIS_BODY_VEL, CHASSIS_PID_IMPROVE_BASE, 0.0f);
        /* 仅初始化时分配内存；Vx、Vy独立状态，零速也是有效测量。 */
        if (CHASSIS_BODY_KF_ENABLE)
        {
            Kalman_Filter_Init(&body_kf[i],1,0,1);
            body_kf[i].UseAutoAdjustment=0;
            body_kf[i].F_data[0]=body_kf[i].H_data[0]=1;
            body_kf[i].Q_data[0]=CHASSIS_BODY_KF_Q;
            body_kf[i].R_data[0]=CHASSIS_BODY_KF_R;
        }
    }
    Lock(config_ok ? CHASSIS_STOP_INITIALIZING : CHASSIS_STOP_CONFIG, 1);
    ChassisTelemetryInit();
    status.last_update_ms = HAL_GetTick();
    PublishStatus();
}

void ChassisObserver(void)
{
    /* Legacy status field: for the lower board this now means that a fresh,
     * valid upper-board navigation command is available. */
    status.remote_online = BoardLinkGetNavigation(&navigation_snapshot);
    (void)IMU_ReadHeading(&imu_snapshot);
    /* 统一为底盘坐标系Yaw正方向，供跟随PID和平移坐标转换共同使用。 */
    chassis.yaw_delta=CHASSIS_GIMBAL_YAW_SIGN*GetGimbalDeltaYawMid();
    status.motors_online = 1;
    for (unsigned i = 0; i < 4; i++)
    {
        GetMotorMeasure(&chassis.wheel[i]);
        /* 内环始终使用CAN原始转子速度，卡尔曼不在此路径。 */
        chassis.feedback[i] = chassis.wheel[i].fdb.vel;
        chassis_control_debug.raw_wheel_speed[i] = chassis.feedback[i];
        if (chassis.wheel[i].offline || !isfinite(chassis.feedback[i]))
            status.motors_online = 0;
    }
    float wheel_speed[4];
    bool body_velocity_valid = status.motors_online;
    for (unsigned i = 0; i < 4; i++)
    {
        wheel_speed[i] = chassis.feedback[i] * chassis.wheel[i].direction *
                         WHEEL_RADIUS / chassis.wheel[i].reduction_ratio;
        if (!isfinite(wheel_speed[i])) body_velocity_valid = false;
    }
    if (body_velocity_valid)
    {
        const float inv_4q = 0.3535533905932738f;
        chassis.feedback_body = (Reference_t){
            .vx = (-wheel_speed[0]+wheel_speed[1]+wheel_speed[2]-wheel_speed[3])*inv_4q,
            .vy = ( wheel_speed[0]+wheel_speed[1]-wheel_speed[2]-wheel_speed[3])*inv_4q,
            .wz = ( wheel_speed[0]+wheel_speed[1]+wheel_speed[2]+wheel_speed[3]) /
                  (4.0f*WHEEL_CENTER_DISTANCE)};
        chassis.feedback_body_filtered = chassis.feedback_body;
        /* 只平滑整车Vx/Vy，不叠加旧低通。轮速反算Wz仅记录，旋转环仍用IMU。 */
        if (CHASSIS_BODY_KF_ENABLE)
        {
            const float measured[2]={chassis.feedback_body.vx,chassis.feedback_body.vy};
            float *filtered[2]={&chassis.feedback_body_filtered.vx,&chassis.feedback_body_filtered.vy};
            for (unsigned i=0;i<2;i++)
            {
                KalmanFilter_t *kf=&body_kf[i];
                if (!body_velocity_filter_ready)
                {
                    kf->xhat_data[0]=kf->FilteredValue[0]=measured[i];
                    kf->P_data[0]=CHASSIS_BODY_KF_P0;
                    kf->K_data[0]=1;
                    kf->MatStatus=0;
                }
                else
                {
                    kf->MeasuredVector[0]=measured[i];
                    *filtered[i]=Kalman_Filter_Update(kf)[0];
                }
                chassis_body_kalman_debug[i][0]=kf->K_data[0];
                chassis_body_kalman_debug[i][1]=kf->P_data[0];
                if (!isfinite(*filtered[i]) || !isfinite(kf->P_data[0]) || kf->MatStatus!=0)
                    body_velocity_valid=false;
            }
        }
        body_velocity_filter_ready=body_velocity_valid;
    }
    if (!body_velocity_valid)
    {
        chassis.feedback_body = (Reference_t){0};
        chassis.feedback_body_filtered = (Reference_t){0};
        body_velocity_filter_ready = 0;
        memset(chassis_body_kalman_debug,0,sizeof(chassis_body_kalman_debug));
        /* 外环失效也必须停机，不能继续用无效反馈计算电机输出。 */
        status.motors_online=0;
    }
    chassis_control_debug.body_vx = chassis.feedback_body_filtered.vx;
    chassis_control_debug.body_vy = chassis.feedback_body_filtered.vy;
    chassis_control_debug.body_wz = chassis.feedback_body_filtered.wz;
    chassis_control_debug.body_valid = body_velocity_valid;
    uint32_t now = HAL_GetTick();
    status.imu_ready =
        imu_snapshot.ready && (uint32_t)(now - imu_snapshot.sample_ms) < IMU_HEADING_MAX_AGE_MS;
    chassis_control_debug.yaw_measured=CHASSIS_IMU_YAW_SIGN*imu_snapshot.yaw_rate_rad_s;
    chassis_control_debug.heading_actual=CHASSIS_IMU_YAW_SIGN*imu_snapshot.yaw_rad;
    timing_fault = have_tick && (uint32_t)(now - previous_tick) > CHASSIS_CONTROL_MAX_GAP_MS;
    previous_tick = now;
    have_tick = 1;
    status.last_update_ms = now;
}

static bool Neutral(void)
{
    return fabsf(navigation_snapshot.vx_m_s) <= CHASSIS_BODY_VEL_SETPOINT_DEADZONE &&
           fabsf(navigation_snapshot.vy_m_s) <= CHASSIS_BODY_VEL_SETPOINT_DEADZONE &&
           fabsf(navigation_snapshot.wz_rad_s) <= CHASSIS_BODY_VEL_SETPOINT_DEADZONE;
}

#if CHASSIS_DIAG_LOG
/* 1 Hz 底盘全景。放在所有提前 return 之前，保证任何状态下都有输出。
 * reason 直接告诉你卡在哪一步；NO_NAV_FROM_UPBOARD 表示上板没在发导航帧。 */
static void LogDiag(void)
{
    static uint32_t last_ms;
    static uint8_t printed;
    const uint32_t now = HAL_GetTick();
    if (printed && (uint32_t)(now - last_ms) < 1000U) return;
    printed = 1;
    last_ms = now;

    ChassisStatus_t s;
    if (!ChassisReadStatus(&s)) return;
    LOGINFO(
        "[chassis] init=%u arm=%u nav=%u motor=%u imu=%u reason=%s mode=%s "
        "navvx=%ld navvy=%ld navwz=%ld yawdelta=%ld",
        (unsigned)s.initialized, (unsigned)s.armed, (unsigned)s.remote_online,
        (unsigned)s.motors_online, (unsigned)s.imu_ready,
        StopReasonName(s.reason), ModeName(s.mode),
        (long)(navigation_snapshot.vx_m_s * 1000.0f),
        (long)(navigation_snapshot.vy_m_s * 1000.0f),
        (long)(navigation_snapshot.wz_rad_s * 1000.0f),
        (long)(chassis.yaw_delta * 1000.0f));
#if CHASSIS_POWER_LIMIT_ENABLE || SUP_CAP_ENABLE
    {
        const PowerControllerOutput *pw = PowerLimitGetDebug();
        const PowerEnergyStatus *en = PowerEnergyGetDebug();
        SupCap_s cap;
        GetSupCapSnapshot(&cap);
        /* SEGGER_RTT_printf 不支持 %f，功率值按 0.1 W 整数打印（如 800 表示 80.0 W）。 */
        LOGINFO(
            "[power] cap_st=%u cap_ok=%u cap_fl=0x%02X cap_e=%u cap_p10=%ld ref_ok=%u ref_lim10=%ld "
            "buf=%u plo10=%ld phi10=%ld pup10=%ld pmax10=%ld ppre10=%ld ppost10=%ld lim=%u feas=%u",
            (unsigned)cap.state, (unsigned)en->cap_feedback_valid,
            (unsigned)en->cap_status_flags, (unsigned)en->cap_energy,
            (long)(en->measured_chassis_power_w * 10.0f),
            (unsigned)en->referee_feedback_valid, (long)(en->referee_power_limit_w * 10.0f),
            (unsigned)en->referee_energy_buffer,
            (long)(en->full_max_power_w * 10.0f),
            (long)(en->base_max_power_w * 10.0f),
            (long)(en->power_upper_limit_w * 10.0f),
            (long)(en->final_power_limit_w * 10.0f),
            (long)(pw->power_before_w * 10.0f),
            (long)(pw->power_after_w * 10.0f),
            (unsigned)pw->limited, (unsigned)pw->feasible);
    }
#endif
}
#endif

void ChassisSetMode(void)
{
#if CHASSIS_DIAG_LOG
    LogDiag();
#endif
    if (!config_ok || !status.initialized)
    {
        Lock(CHASSIS_STOP_INITIALIZING, 1);
        return;
    }
    if (!status.remote_online)
    {
        const bool resume = status.armed || resume_after_link;
        Lock(CHASSIS_STOP_REMOTE, 1);
        resume_after_link = resume;
        return;
    }
    if (!GetGimbalInitJudgeReturn() || !isfinite(chassis.yaw_delta))
    {
        const bool resume = isfinite(chassis.yaw_delta) &&
            (status.armed || resume_after_link);
        Lock(CHASSIS_STOP_INITIALIZING, 1);
        resume_after_link = resume;
        return;
    }
    if (!status.motors_online)
    {
        Lock(CHASSIS_STOP_MOTOR, 1);
        return;
    }
    if (timing_fault)
    {
        Lock(CHASSIS_STOP_TIMING, 1);
        return;
    }
    if (CHASSIS_YAW_RATE_ENABLE && (!status.imu_ready ||
        ((status.armed || resume_after_link) && imu_snapshot.epoch!=armed_imu_epoch)))
    {
        Lock(CHASSIS_STOP_IMU, 1);
        return;
    }
    if (!status.armed)
    {
        stop_seen=resume_after_link || Neutral();
        if (!stop_seen)
        {
            Lock(CHASSIS_STOP_WAIT_NEUTRAL, 0);
            return;
        }
        status.armed = 1;
        resume_after_link = false;
        armed_imu_epoch=imu_snapshot.epoch;
    }
    /* Navigation already contains the complete chassis vx/vy/wz request.
     * Do not generate another spin yaw request on the lower board. */
    const ChassisMode_e next_mode = navigation_snapshot.mode == BOARD_MODE_SPIN ? CHASSIS_SPIN :
        CHASSIS_NO_FOLLOW;
    if (chassis.mode!=next_mode)
    {
        /* 模式切换不继承航向或角速度积分，轮速PID保持连续。 */
        ResetHeading();
        spin_exit_pending=chassis.mode==CHASSIS_SPIN && next_mode!=CHASSIS_SPIN;
        ResetYaw();
        body_reference_last_valid=0;
    }
    chassis.mode = next_mode;
    chassis.spin_flag = next_mode==CHASSIS_SPIN;
    status.reason = CHASSIS_STOP_NONE;
}

/* 上板给出速度基准，Vx/Vy和Wz分别通过独立的外环。 */
static bool BodySetpointBoundaryChanged(float previous, float current)
{
    const bool previous_zero = fabsf(previous) <= CHASSIS_BODY_VEL_SETPOINT_DEADZONE;
    const bool current_zero = fabsf(current) <= CHASSIS_BODY_VEL_SETPOINT_DEADZONE;
    return previous_zero != current_zero ||
           (!previous_zero && !current_zero && previous * current < 0.0f);
}

static float HeadingRate(float manual)
{
    const float angle=chassis_control_debug.heading_actual;
    if (chassis.mode==CHASSIS_SPIN)
    {
        /* 小陀螺有独立旋转目标，禁止车体绝对航向保持介入。 */
        ResetHeading();
        chassis_control_debug.heading_target=angle;
        return manual;
    }
    if (spin_exit_pending)
    {
        if (manual==0 && fabsf(chassis_control_debug.yaw_measured)>CHASSIS_SPIN_EXIT_RATE)
        {
            ResetHeading();
            chassis_control_debug.heading_target=angle;
            return 0; // 先由角速度环制动，停稳后再捕获朝向；主动打方向立即接管
        }
        spin_exit_pending=0;
    }
    if (!CHASSIS_HEADING_ENABLE || manual!=0)
    {
        if (chassis_control_debug.heading_hold) ResetYaw();
        ResetHeading();
        chassis_control_debug.heading_target=angle;
        return manual; // 旋转摇杆始终优先，不追赶旧的航向目标
    }
    const uint32_t now=HAL_GetTick();
    if (!heading_ready)
    {
        ResetHeading(); ResetYaw();
        chassis_control_debug.heading_target=angle; // 解锁/松杆就地捕获，不回上电方向
        heading_ready=1;
    }
    chassis_control_debug.heading_hold=1;
    /* 最短角误差，跨过±pi时不会绕远路。 */
    float error=remainderf(chassis_control_debug.heading_target-angle,6.283185307179586f);
    chassis_control_debug.heading_error=error;
    float effective=fabsf(error)<=CHASSIS_HEADING_DEADBAND_RAD ? 0 :
        error-copysignf(CHASSIS_HEADING_DEADBAND_RAD,error);
    if (!heading_outer_ready || (uint32_t)(now-heading_last_ms)>=CHASSIS_HEADING_PERIOD_MS)
    {
        pid_type_def *pid=&chassis_pid.heading;
        /* 角度已先wrap，不能让PID直接减两个跨圈角度；限幅与抗积分饱和都在PID内部。 */
        float rate=PID_calc_dt(pid,0,effective,0.0f);
        if (effective==0) { PID_clear(pid); rate=0.0f; }
        chassis_control_debug.heading_rate=rate;
        heading_last_ms=now; heading_outer_ready=1;
    }
    return chassis_control_debug.heading_rate;
}

static void ApplyYawRate(void)
{
    float target=HeadingRate(chassis.reference_rc.wz);
    const float command_max=chassis.mode==CHASSIS_SPIN ?
        fminf(CHASSIS_SPIN_COMMAND_MAX,fabsf(chassis.reference_rc.wz)+MAX_OUT_CHASSIS_YAW_RATE) :
        /* 退出小陀螺的减速段 wz 仍可能高于普通上限，放行到小陀螺上限以内。 */
        fmaxf(CHASSIS_YAW_COMMAND_MAX,
              fminf(CHASSIS_SPIN_COMMAND_MAX,fabsf(chassis.reference_rc.wz)+MAX_OUT_CHASSIS_YAW_RATE));
    chassis_control_debug.yaw_requested=target;
    if (!CHASSIS_YAW_RATE_ENABLE) { chassis.reference.wz=target; return; }
    /* 角速度目标回零或反向清积分；航向保持时target来自更外层角度PID。 */
    if ((target==0 && yaw_last_target!=0) || target*yaw_last_target<0) ResetYaw();
    yaw_last_target=target;
    uint32_t now=HAL_GetTick();
    if (!yaw_outer_ready || (uint32_t)(now-yaw_outer_last_ms)>=CHASSIS_YAW_RATE_PERIOD_MS)
    {
        pid_type_def *pid=&chassis_pid.yaw_rate;
        float correction=PID_calc_dt(pid,chassis_control_debug.yaw_measured,target,0.0f);
        if (target==0) {
            /* 零速不积累陀螺零偏：清积分但保留P项阻尼，输出同步重算保持日志一致。 */
            pid->Iout=0;
            correction=fmaxf(-MAX_OUT_CHASSIS_YAW_RATE,
                             fminf(MAX_OUT_CHASSIS_YAW_RATE,pid->Pout+pid->Dout));
            pid->out=correction;
        }
        chassis_control_debug.yaw_correction=correction;
        chassis_control_debug.yaw_integral=pid->Iout;
        chassis_control_debug.yaw_limited=pid->saturated || chassis_control_debug.output_limited;
        yaw_outer_ready=1; yaw_outer_last_ms=now;
    }
    float requested=target+chassis_control_debug.yaw_correction;
    chassis.reference.wz=fmaxf(-command_max,fminf(command_max,requested));
    if (requested!=chassis.reference.wz) chassis_control_debug.yaw_limited=1;
}

void ChassisReference(void)
{
    chassis.reference = (Reference_t){0};
    if (chassis.mode == CHASSIS_LOCK) return;
    const float speed_max=CHASSIS_RC_MAX_SPEED;
    float body_forward = navigation_snapshot.vx_m_s;
    float body_left = navigation_snapshot.vy_m_s;
    float length = hypotf(body_forward, body_left);
    if (length > speed_max)
    {
        body_forward *= speed_max / length;
        body_left *= speed_max / length;
    }

    /* CAN2中的vx/vy已经由上板从G系转换到B系，下板不得二次旋转。 */

    /* 小陀螺角速度由上板按 CHASSIS_SPIN_WZ_MIN~MAX 规划，不再被普通模式的
     * CHASSIS_RC_MAX_VELOCITY(4 rad/s) 夹住；退出小陀螺的减速段同样沿用该上限，避免一步削速。 */
    const float wz_limit=fmaxf(CHASSIS_RC_MAX_VELOCITY,
        CHASSIS_SPIN_COMMAND_MAX-MAX_OUT_CHASSIS_YAW_RATE);
    const float target_wz=fmaxf(-wz_limit,
        fminf(wz_limit,navigation_snapshot.wz_rad_s));
    chassis.reference_rc = (Reference_t){.vx = body_forward, .vy = body_left,
        .wz = target_wz};

    if (!CHASSIS_BODY_VEL_ENABLE)
    {
        chassis.reference = chassis.reference_rc;
        ApplyYawRate();
        return;
    }
    /* 平移外环10ms，轮速内环2ms。旋转另由下方IMU外环处理。 */
    if (!body_reference_last_valid ||
        BodySetpointBoundaryChanged(body_reference_last.vx, chassis.reference_rc.vx) ||
        BodySetpointBoundaryChanged(body_reference_last.vy, chassis.reference_rc.vy))
    {
        PID_clear(&chassis_pid.body_velocity[0]);
        PID_clear(&chassis_pid.body_velocity[1]);
        body_vx_correction = body_vy_correction = 0.0f;
        body_outer_ready = 0;
    }
    body_reference_last = chassis.reference_rc;
    body_reference_last_valid = 1;

    const uint32_t now = HAL_GetTick();
    if (!body_outer_ready || (uint32_t)(now - body_outer_last_ms) >= CHASSIS_BODY_VEL_PERIOD_MS)
    {
        /* 抗积分饱和在 PID 内部按 max_out 判断，不再手工回滚 Iout。 */
        body_vx_correction = PID_calc_dt(&chassis_pid.body_velocity[0],
                                         chassis.feedback_body_filtered.vx,
                                         chassis.reference_rc.vx, 0.0f);
        body_vy_correction = PID_calc_dt(&chassis_pid.body_velocity[1],
                                         chassis.feedback_body_filtered.vy,
                                         chassis.reference_rc.vy, 0.0f);
        body_outer_last_ms = now;
        body_outer_ready = 1;
    }
    float corrected_vx = chassis.reference_rc.vx + body_vx_correction;
    float corrected_vy = chassis.reference_rc.vy + body_vy_correction;
    const float corrected_length = hypotf(corrected_vx, corrected_vy);
    chassis_control_debug.body_limited = corrected_length > CHASSIS_BODY_MAX_SPEED;
    if (corrected_length > CHASSIS_BODY_MAX_SPEED)
    {
        const float scale = CHASSIS_BODY_MAX_SPEED / corrected_length;
        corrected_vx *= scale;
        corrected_vy *= scale;
    }
    chassis.reference = (Reference_t){.vx = corrected_vx, .vy = corrected_vy,
        .wz = chassis.reference_rc.wz};
    chassis_control_debug.body_vx_correction = body_vx_correction;
    chassis_control_debug.body_vy_correction = body_vy_correction;
    ApplyYawRate();
}

static void ClearOutput(void)
{
    ResetYaw();
    ResetHeading();
    memset(chassis_feedforward, 0, sizeof(chassis_feedforward));
    for (unsigned i = 0; i < 4; i++)
    {
        chassis.set[i] = chassis.wheel[i].set.curr = 0;
        PID_clear(&chassis_pid.wheel_velocity[i]);
    }
    for (unsigned i = 0; i < 2; i++)
        PID_clear(&chassis_pid.body_velocity[i]);
    body_outer_ready = body_reference_last_valid = 0;
    body_outer_last_ms = 0;
    body_reference_last = (Reference_t){0};
    body_vx_correction = body_vy_correction = 0.0f;
    chassis_control_debug.body_vx_correction = 0;
    chassis_control_debug.body_vy_correction = 0;
    chassis_control_debug.body_limited = 0;
}

void ChassisConsole(void)
{
    if (chassis.mode == CHASSIS_LOCK)
    {
        ClearOutput();
        return;
    }
    const float f = chassis.reference.vx, s = chassis.reference.vy;
    const float t = WHEEL_CENTER_DISTANCE * chassis.reference.wz;
    if (!isfinite(f) || !isfinite(s) || !isfinite(t))
    {
        Lock(CHASSIS_STOP_CONFIG, 1);
        ClearOutput();
        return;
    }
    /* Dot product of each CCW unit tangent with [vx,vy] plus R*wz.
     * FL / FR / RR / RL. Direction affects targets only, never feedback. */
    const float q = 0.7071067811865475f;
    float targets[4] = {(-f + s) * q + t, (f + s) * q + t, (f - s) * q + t, (-f - s) * q + t};
    for (unsigned i = 0; i < 4; i++)
    {
        targets[i] *= chassis.wheel[i].reduction_ratio / WHEEL_RADIUS * chassis.wheel[i].direction;
        if (!isfinite(targets[i]))
        {
            Lock(CHASSIS_STOP_CONFIG, 1);
            ClearOutput();
            return;
        }
    }
    chassis_control_debug.output_limited = 0;
    for (unsigned i = 0; i < 4; i++)
    {
        /* 解算目标直接进入速度环，不做共同限速或轮速斜坡。 */
        chassis.set[i] = targets[i];
        pid_type_def *pid = &chassis_pid.wheel_velocity[i];
        float current = PID_calc_dt(pid, chassis.feedback[i], chassis.set[i], 0.0f);
        if (!isfinite(current))
        {
            Lock(CHASSIS_STOP_CONFIG, 1);
            ClearOutput();
            return;
        }
        if (pid->saturated) chassis_control_debug.output_limited = 1;
        chassis.wheel[i].set.curr = current; /* PID内部已做积分与输出限幅 */
    }
}

void ChassisSendCmd(void)
{
    HAL_StatusTypeDef tx = CanCmdDjiMotorChecked(
        CHASSIS_CAN, CHASSIS_STDID, (int16_t)chassis.wheel[0].set.curr, (int16_t)chassis.wheel[1].set.curr,
        (int16_t)chassis.wheel[2].set.curr, (int16_t)chassis.wheel[3].set.curr);
    if (tx != HAL_OK)
    {
        Lock(CHASSIS_STOP_CAN_TX, 1);
        ClearOutput();
    }
    else if (config_ok && !status.initialized)
    {
        /* First successful command is four zero currents, before any enable. */
        status.initialized = 1;
        Lock(CHASSIS_STOP_WAIT_DISABLE, 1);
    }
    /* 停机仍上传实测角度/角速度，结合imu_ready判断是否有效。 */
    chassis_control_debug.heading_actual = CHASSIS_IMU_YAW_SIGN * imu_snapshot.yaw_rad;
    chassis_control_debug.yaw_measured = CHASSIS_IMU_YAW_SIGN * imu_snapshot.yaw_rate_rad_s;
    status.mode = chassis.mode;
    PublishStatus();
    ChassisTelemetrySample();
}
#endif
