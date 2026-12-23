#include <assert.h>
#include <stdio.h>
#include "hardware.h"
#include "../../application/robot_cmd/CAN_cmd_lingzu.c"
static CAN_Regs regs;
CAN_HandleTypeDef hcan1 = {&regs}, hcan2 = {&regs};
static uint32_t tick = 1000U;
static unsigned enable_frames, parameter_reads, clear_frames, motion_frames, gain_frames;
static float last_position, last_velocity, last_kp, drive_position;
static uint8_t drive_mode;
static bool simulate_drive, drive_enabled;
static HAL_StatusTypeDef tx_result = HAL_OK;
uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }
int SEGGER_RTT_printf(unsigned channel, const char *format, ...)
{ (void)channel; (void)format; return 0; }
void MotorInit(Motor_s *m, uint8_t id, uint8_t can, MotorType_e type,
               int8_t direction, float ratio, uint16_t mode)
{
    memset(m, 0, sizeof(*m));
    m->id = id; m->can = can; m->type = type; m->direction = direction;
    m->reduction_ratio = ratio; m->mode = mode; m->offline = true;
}
static void Feedback(void)
{
    const uint16_t angle = pack_u16(drive_position, -LINGZU_POSITION_LIMIT, LINGZU_POSITION_LIMIT);
    const uint8_t data[8] = {(uint8_t)(angle >> 8), (uint8_t)angle, 0x80U, 0U};
    LingzuPitchReceive(&hcan1, (2U << 24) |
        ((uint32_t)(drive_enabled ? RUN_MODE : RESET_MODE) << 22) |
        ((uint32_t)GIMBAL_DIRECT_PITCH_ID << 8) | LINGZU_MASTER_ID, data);
}
HAL_StatusTypeDef CAN_SendTxMessage(CanCtrlData_s *p)
{
    if (tx_result != HAL_OK) return tx_result;
    assert(p->hcan == &hcan1 && p->tx_header.IDE == CAN_ID_EXT);
    assert((uint8_t)p->tx_header.ExtId == GIMBAL_DIRECT_PITCH_ID);
    const uint32_t type = p->tx_header.ExtId >> 24;
    if (type == 4U) { drive_enabled = false; if (p->tx_data[0] == 1U) clear_frames++; }
    if (type == 17U) parameter_reads++;
    if (type == 18U && p->tx_data[0] == 5U) drive_mode = p->tx_data[4];
    if (type == 3U) { enable_frames++; drive_enabled = true; }
    if (type == 1U) {
        motion_frames++;
        const uint16_t pos = ((uint16_t)p->tx_data[0] << 8) | p->tx_data[1];
        const uint16_t vel = ((uint16_t)p->tx_data[2] << 8) | p->tx_data[3];
        const uint16_t kp = ((uint16_t)p->tx_data[4] << 8) | p->tx_data[5];
        last_position = (float)pos * (2.0f * LINGZU_POSITION_LIMIT / 65535.0f) - LINGZU_POSITION_LIMIT;
        last_velocity = (float)vel * (100.0f / 65535.0f) - 50.0f;
        last_kp = (float)kp * (500.0f / 65535.0f);
        if (kp != 0U) {
            gain_frames++;
            assert(drive_enabled && drive_mode == LINGZU_MODE_MOTION && LingzuPitchOnline());
            if (simulate_drive) drive_position = last_position;
        }
    }
    if (simulate_drive && (type == 1U || type == 3U || type == 4U)) Feedback();
    return HAL_OK;
}
static void Step(void) { tick += 10U; LingzuPitchStep(true, true, 0); }
int main(void)
{
    LingzuPitchInit();
    drive_position = GIMBAL_EL05_PITCH_ZERO_RAD + 0.2f;
    simulate_drive = true;
    LingzuPitchSetLinkOnline(true);
    /* Real response pattern: Type 1/3/4 replies, no parameter readback. */
    for (unsigned i = 0; i < 100U && gain_frames == 0U; ++i) Step();
    assert(clear_frames > 0U && enable_frames > 0U && motion_frames > 0U);
    assert(parameter_reads == 0U && drive_mode == LINGZU_MODE_MOTION);
    assert(gain_frames > 0U && LingzuPitchOnline());
    /* Cold start snaps MIT hold to current pose (no yank-to-zero). */
    assert(fabsf(last_position - (GIMBAL_EL05_PITCH_ZERO_RAD + 0.2f)) < 0.02f);
    assert(home_reached && last_kp > 0.0f);
    assert(fabsf(LingzuPitchJointPosition() - 0.2f) < 0.025f);
    /* After ready, joint target + velocity command MIT rate. */
    LingzuPitchSetJointTarget(GIMBAL_UPPER_LIMIT_PITCH);
    LingzuPitchSetJointVelocity(2.0f);
    LingzuPitchSetJointTarget(0.0f);
    LingzuPitchSetJointVelocity(0.0f);
    Step();
    /* Decode the transmitted MIT frame: sign, magnitude, neutral and end stops. */
    LingzuPitchSetJointVelocity(1.0f);
    Step();
    assert(fabsf(last_velocity - GIMBAL_DIRECT_PITCH_DIRECTION * 1.0f) < 0.002f);
    LingzuPitchSetJointVelocity(-2.0f);
    Step();
    assert(fabsf(last_velocity + GIMBAL_DIRECT_PITCH_DIRECTION * 2.0f) < 0.002f);
    LingzuPitchSetJointVelocity(0.0f);
    Step();
    assert(fabsf(last_velocity) < 0.002f);
    drive_position = GIMBAL_EL05_PITCH_ZERO_RAD + GIMBAL_DIRECT_PITCH_DIRECTION * (GIMBAL_UPPER_LIMIT_PITCH + 0.01f);
    Feedback();
    LingzuPitchSetJointVelocity(2.0f);
    Step();
    assert(fabsf(last_velocity) < 0.002f);
    LingzuPitchSetJointVelocity(0.0f);
    simulate_drive = false;
    for (unsigned i = 0; i < 20U; ++i) Step();
    assert(!LingzuPitchOnline() && last_kp == 0.0f && state != RUNNING);
    const unsigned enabled_before = enable_frames;
    const unsigned gains_before = gain_frames;
    for (unsigned i = 0; i < 200U; ++i) Step();
    assert(enable_frames > enabled_before && gain_frames == gains_before && !LingzuPitchOnline());
    simulate_drive = true;
    for (unsigned i = 0; i < 200U && gain_frames == gains_before; ++i) Step();
    assert(gain_frames > gains_before && LingzuPitchOnline() && state == RUNNING);
    /* Silence permits only zero-gain probes and delayed startup retries. */
    simulate_drive = false;
    LingzuPitchInit();
    LingzuPitchSetLinkOnline(true);
    gain_frames = enable_frames = 0U;
    for (unsigned i = 0; i < 300U; ++i) Step();
    assert(enable_frames >= 2U && gain_frames == 0U && !LingzuPitchOnline());
    LingzuPitchInit();
    LingzuPitchSetLinkOnline(true);
    tx_result = HAL_BUSY;
    for (unsigned i = 0; i < 150U; ++i) Step();
    tx_result = HAL_OK;
    simulate_drive = true;
    for (unsigned i = 0; i < 300U && gain_frames == 0U; ++i) Step();
    assert(gain_frames > 0U && LingzuPitchOnline());
    replies.faults = 1U;
    Step();
    const unsigned enabled_at_fault = enable_frames;
    for (unsigned i = 0; i < 200U; ++i) Step();
    assert(state == LOCKED && enable_frames == enabled_at_fault && last_kp == 0.0f);
    puts("PASS EL05 motion: reference handshake without reads; bounded homing; zero gains before feedback; delayed power/BUSY retry; runtime/fault stop");
    return 0;
}
