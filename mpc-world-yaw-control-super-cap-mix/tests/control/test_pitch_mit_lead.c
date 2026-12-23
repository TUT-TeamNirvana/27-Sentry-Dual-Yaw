/* Pitch 关节 MIT 位置超前量（±0.15 rad）与刚度/大Yaw搜索KP 单元测试（独立新建，不动既有测试与主干）。
 * 覆盖：
 *   1. 参数宏校验：BIG_YAW_SEARCH_KP == 9.0f（BIG_YAW_ANGLE_KP 保持 1.6f）、
 *      GIMBAL_PITCH_MOTION_KP == 80.0f（GIMBAL_PITCH_MOTION_KD 保持 6.5f）；
 *   2. 关节模式 MIT 帧携带 kp=80.0 与 kd（受 LINGZU_KD_MAX 封顶）；
 *   3. 2ms 周期下小误差 (+0.05 rad) 不被截断到 0.008 rad，完整保留 +0.05 rad 超前量；
 *   4. 大误差 (+0.40 rad / -0.40 rad) 相对当前实测 pitch_position 被限幅在 ±0.15 rad；
 *   5. 触及上下限位并向外驱动时，位置超前归零且速度与力矩清零保护。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "hardware.h"
#include "../../application/robot_cmd/CAN_cmd_lingzu.c"
#include "gimbal_yaw_double.h"

static CAN_Regs regs;
CAN_HandleTypeDef hcan1 = {&regs}, hcan2 = {&regs};
static uint32_t tick = 1000U;
static unsigned gain_frames;
static float last_position, last_velocity, last_kp, last_kd, last_torque;
static float drive_position;
static bool simulate_drive, drive_enabled;

uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }
int SEGGER_RTT_printf(unsigned channel, const char *format, ...)
{
    (void)channel;
    (void)format;
    return 0;
}

void MotorInit(Motor_s *m, uint8_t id, uint8_t can, MotorType_e type,
               int8_t direction, float ratio, uint16_t mode)
{
    memset(m, 0, sizeof(*m));
    m->id = id;
    m->can = can;
    m->type = type;
    m->direction = direction;
    m->reduction_ratio = ratio;
    m->mode = mode;
    m->offline = true;
}

static void EmitFeedback(void)
{
    const uint16_t angle = pack_u16(drive_position, LINGZU_POSITION_MIN, LINGZU_POSITION_MAX);
    const uint8_t data[8] = {(uint8_t)(angle >> 8), (uint8_t)angle, 0x80U, 0U};
    LingzuPitchReceive(&hcan1, (2U << 24) |
        ((uint32_t)(drive_enabled ? RUN_MODE : RESET_MODE) << 22) |
        ((uint32_t)GIMBAL_DIRECT_PITCH_ID << 8) | LINGZU_MASTER_ID, data);
}

HAL_StatusTypeDef CAN_SendTxMessage(CanCtrlData_s *p)
{
    const uint32_t type = p->tx_header.ExtId >> 24;
    if (type == 4U) drive_enabled = false;
    if (type == 3U) drive_enabled = true;
    if (type == 1U) {
        const uint16_t tor = (uint16_t)((p->tx_header.ExtId >> 8) & 0xFFFFU);
        const uint16_t pos = ((uint16_t)p->tx_data[0] << 8) | p->tx_data[1];
        const uint16_t vel = ((uint16_t)p->tx_data[2] << 8) | p->tx_data[3];
        const uint16_t kp = ((uint16_t)p->tx_data[4] << 8) | p->tx_data[5];
        const uint16_t kd = ((uint16_t)p->tx_data[6] << 8) | p->tx_data[7];
        last_torque = (float)tor * ((LINGZU_TORQUE_MAX - LINGZU_TORQUE_MIN) / 65535.0f) + LINGZU_TORQUE_MIN;
        last_position = (float)pos * ((LINGZU_POSITION_MAX - LINGZU_POSITION_MIN) / 65535.0f) + LINGZU_POSITION_MIN;
        last_velocity = (float)vel * ((LINGZU_VELOCITY_MAX - LINGZU_VELOCITY_MIN) / 65535.0f) + LINGZU_VELOCITY_MIN;
        last_kp = (float)kp * ((LINGZU_KP_MAX - LINGZU_KP_MIN) / 65535.0f) + LINGZU_KP_MIN;
        last_kd = (float)kd * ((LINGZU_KD_MAX - LINGZU_KD_MIN) / 65535.0f) + LINGZU_KD_MIN;
        if (kp != 0U) gain_frames++;
    }
    if (simulate_drive && (type == 1U || type == 3U || type == 4U)) EmitFeedback();
    return HAL_OK;
}

static void StepMs(uint32_t dt_ms)
{
    tick += dt_ms;
    LingzuPitchStep(true, true, 0);
}

int main(void)
{
    /* 1. 宏参数校验 */
    assert(BIG_YAW_SEARCH_KP == 9.0f);
    assert(BIG_YAW_ANGLE_KP == 1.6f);
    assert(fabsf(BIG_YAW_SOFT_DEADBAND_RAD - 0.20943951f) < 1e-6f); /* 12 deg soft deadband */
    assert(GIMBAL_PITCH_MOTION_KP == 80.0f);
    assert(GIMBAL_PITCH_MOTION_KD == 6.5f);

    /* 2. 上线并进入 RUNNING（保持物理转子静止在机械零点，便于观测 MIT 超前量） */
    LingzuPitchInit();
    drive_position = GIMBAL_EL05_PITCH_ZERO_RAD;
    simulate_drive = true;
    LingzuPitchSetLinkOnline(true);
    for (unsigned i = 0; i < 100U && gain_frames == 0U; ++i) StepMs(10U);
    assert(gain_frames > 0U && LingzuPitchOnline());
    assert(fabsf(last_kp - 80.0f) < 0.05f);
    assert(fabsf(last_kd - fminf(LINGZU_KD_MAX, GIMBAL_PITCH_MOTION_KD)) < 0.01f);

    /* 3. 2ms 控制周期下小误差 +0.05 rad：不被截断成 0.008 rad，应完整输出 +0.05 rad 超前 */
    LingzuPitchSetJointTarget(0.05f);
    LingzuPitchSetJointVelocity(0.0f);
    StepMs(2U);
    const float lead_small = (last_position - pitch_position) * (float)motor.direction;
    assert(fabsf(lead_small - 0.05f) < 0.002f);

    /* 4. 大正误差 +0.40 rad：相对 pitch_position 截断在 +0.15 rad */
    LingzuPitchSetJointTarget(0.40f);
    StepMs(2U);
    const float lead_pos_max = (last_position - pitch_position) * (float)motor.direction;
    assert(fabsf(lead_pos_max - 0.15f) < 0.002f);

    /* 5. 大负误差 -0.40 rad：相对 pitch_position 截断在 -0.15 rad */
    LingzuPitchSetJointTarget(-0.40f);
    StepMs(2U);
    const float lead_neg_max = (last_position - pitch_position) * (float)motor.direction;
    assert(fabsf(lead_neg_max + 0.15f) < 0.002f);

    /* 6. 上限位保护：达到上限继续向外驱动时，超前归零且速度/力矩清零 */
    drive_position = GIMBAL_EL05_PITCH_ZERO_RAD +
                     (float)motor.direction * (GIMBAL_UPPER_LIMIT_PITCH + 0.01f);
    EmitFeedback();
    LingzuPitchSetJointTarget(GIMBAL_UPPER_LIMIT_PITCH);
    LingzuPitchSetJointVelocity(1.5f);
    StepMs(2U);
    assert(fabsf(last_position - pitch_position) < 0.002f);
    assert(fabsf(last_velocity) < 0.005f);
    assert(fabsf(last_torque) < 0.05f);

    /* 7. 下限位保护：达到下限继续向外驱动时，超前归零且速度/力矩清零 */
    drive_position = GIMBAL_EL05_PITCH_ZERO_RAD +
                     (float)motor.direction * (GIMBAL_LOWER_LIMIT_PITCH - 0.01f);
    EmitFeedback();
    LingzuPitchSetJointTarget(GIMBAL_LOWER_LIMIT_PITCH);
    LingzuPitchSetJointVelocity(-1.5f);
    StepMs(2U);
    assert(fabsf(last_position - pitch_position) < 0.002f);
    assert(fabsf(last_velocity) < 0.005f);
    assert(fabsf(last_torque) < 0.05f);

    printf("PASS pitch MIT lead & PID: kp=%.1f, search_kp=%.1f, lead_small=%.4f, lead_clamp=[%.4f, %.4f]\n",
           last_kp, BIG_YAW_SEARCH_KP, lead_small, lead_neg_max, lead_pos_max);
    return 0;
}
