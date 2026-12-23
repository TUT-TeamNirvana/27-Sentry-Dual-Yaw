/**
  ****************************(C) COPYRIGHT 2026 Polarbear****************************
  * @file       CAN_cmd_n630.c
  * @brief      N630/VESC CAN command and feedback implementation.
  ****************************(C) COPYRIGHT 2026 Polarbear****************************
  */

#include "CAN_cmd_n630.h"

#include "bsp_can.h"
#include "cmsis_os.h"
#include "limits.h"
#include "math.h"
#include "robot_typedef.h"

static N630Measure_t n630_measure[2][N630_MAX_ID + 1];

static hcan_t * N630GetCanHandle(uint8_t can)
{
    if (can == 1) return &hcan1;
    if (can == 2) return &hcan2;
    return NULL;
}

static uint32_t N630MakeExtId(N630CanPacketId_e packet_id, uint8_t controller_id)
{
    return (((uint32_t)packet_id & 0xFFU) << 8) | controller_id;
}

static int32_t N630FloatToScaledInt(float value, float scale)
{
    const float scaled = value * scale;
    if (scaled >= (float)INT32_MAX) return INT32_MAX;
    if (scaled <= (float)INT32_MIN) return INT32_MIN;
    return (int32_t)scaled;
}

static void N630WriteInt32Be(uint8_t data[4], int32_t value)
{
    const uint32_t raw = (uint32_t)value;
    data[0] = (uint8_t)(raw >> 24);
    data[1] = (uint8_t)(raw >> 16);
    data[2] = (uint8_t)(raw >> 8);
    data[3] = (uint8_t)raw;
}

static int16_t N630ReadInt16Be(const uint8_t data[2])
{
    return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

static int32_t N630ReadInt32Be(const uint8_t data[4])
{
    return (int32_t)(((uint32_t)data[0] << 24) |
                     ((uint32_t)data[1] << 16) |
                     ((uint32_t)data[2] << 8) |
                     data[3]);
}

static void N630SendScaled(
    uint8_t can, uint8_t controller_id, N630CanPacketId_e packet_id, float value, float scale)
{
    hcan_t * hcan = N630GetCanHandle(can);
    if (hcan == NULL) return;

    CanCtrlData_s tx = {
        .hcan = hcan,
        .tx_header = {
            .ExtId = N630MakeExtId(packet_id, controller_id),
            .IDE = CAN_ID_EXT,
            .RTR = CAN_RTR_DATA,
            .DLC = 4,
        },
        .tx_data = {0},
    };
    N630WriteInt32Be(tx.tx_data, N630FloatToScaledInt(value, scale));
    CAN_SendTxMessage(&tx);
}

void N630SendDuty(uint8_t can, uint8_t controller_id, float duty)
{
    N630SendScaled(can, controller_id, N630_CAN_PACKET_SET_DUTY, duty, 100000.0f);
}

void N630SendCurrent(uint8_t can, uint8_t controller_id, float current)
{
    N630SendScaled(can, controller_id, N630_CAN_PACKET_SET_CURRENT, current, 1000.0f);
}

void N630SendCurrentBrake(uint8_t can, uint8_t controller_id, float current)
{
    N630SendScaled(can, controller_id, N630_CAN_PACKET_SET_CURRENT_BRAKE, current, 1000.0f);
}

void N630SendErpm(uint8_t can, uint8_t controller_id, float erpm)
{
    N630SendScaled(can, controller_id, N630_CAN_PACKET_SET_ERPM, erpm, 1.0f);
}

void N630SendPosition(uint8_t can, uint8_t controller_id, float position_degree)
{
    N630SendScaled(can, controller_id, N630_CAN_PACKET_SET_POS, position_degree, 1000000.0f);
}

void N630SendStop(uint8_t can, uint8_t controller_id)
{
    N630SendCurrent(can, controller_id, 0.0f);
}

uint8_t N630GetPolePairs(MotorType_e motor_type)
{
    switch (motor_type) {
        case N630_M3508:
        case N630_M2006:
            return 7;
        default:
            return 1;
    }
}

void N630SendMotor(Motor_s * motor)
{
    if (motor == NULL) return;

    switch (motor->mode) {
        case N630_MODE_DUTY:
            N630SendDuty(motor->can, motor->id, motor->set.value);
            break;
        case N630_MODE_CURRENT:
            N630SendCurrent(motor->can, motor->id, motor->set.curr);
            break;
        case N630_MODE_ERPM: {
            const float mechanical_rpm = motor->set.vel / RPM_TO_OMEGA;
            N630SendErpm(
                motor->can,
                motor->id,
                mechanical_rpm * (float)N630GetPolePairs(motor->type));
        } break;
        case N630_MODE_POSITION:
            N630SendPosition(motor->can, motor->id, motor->set.pos * RAD_TO_DEGREE);
            break;
        default:
            N630SendStop(motor->can, motor->id);
            break;
    }
}

bool N630IsStatusExtId(uint32_t ext_id)
{
    /* VESC uses only bits 15:0. Keep other extended-ID protocols (for
     * example Cybergear, which uses the upper ID bits) out of this decoder. */
    if ((ext_id & 0x1FFF0000U) != 0U) return false;

    const uint8_t packet_id = (uint8_t)((ext_id >> 8) & 0xFFU);
    const uint8_t controller_id = (uint8_t)(ext_id & 0xFFU);

    if (controller_id > N630_MAX_ID) return false;
    return packet_id == N630_CAN_PACKET_STATUS ||
           packet_id == N630_CAN_PACKET_STATUS_2 ||
           packet_id == N630_CAN_PACKET_STATUS_3 ||
           packet_id == N630_CAN_PACKET_STATUS_4 ||
           packet_id == N630_CAN_PACKET_STATUS_5 ||
           packet_id == N630_CAN_PACKET_STATUS_6;
}

void N630DecodeStatus(uint8_t can, uint32_t ext_id, const uint8_t rx_data[8])
{
    if (can < 1 || can > 2) return;

    const uint8_t packet_id = (uint8_t)((ext_id >> 8) & 0xFFU);
    const uint8_t controller_id = (uint8_t)(ext_id & 0xFFU);
    if (controller_id > N630_MAX_ID) return;

    N630Measure_t * measure = &n630_measure[can - 1][controller_id];
    switch (packet_id) {
        case N630_CAN_PACKET_STATUS:
            measure->erpm = N630ReadInt32Be(&rx_data[0]);
            measure->current_x10 = N630ReadInt16Be(&rx_data[4]);
            measure->duty_x1000 = N630ReadInt16Be(&rx_data[6]);
            measure->status_mask |= N630_STATUS_1_VALID;
            measure->last_status_time = HAL_GetTick();
            break;
        case N630_CAN_PACKET_STATUS_4:
            measure->temp_fet_x10 = N630ReadInt16Be(&rx_data[0]);
            measure->temp_motor_x10 = N630ReadInt16Be(&rx_data[2]);
            measure->current_in_x10 = N630ReadInt16Be(&rx_data[4]);
            measure->pid_pos_x50 = N630ReadInt16Be(&rx_data[6]);
            measure->status_mask |= N630_STATUS_4_VALID;
            break;
        case N630_CAN_PACKET_STATUS_5:
            measure->tachometer_x6 = N630ReadInt32Be(&rx_data[0]);
            measure->voltage_in_x10 = N630ReadInt16Be(&rx_data[4]);
            measure->status_mask |= N630_STATUS_5_VALID;
            break;
        default:
            /* The remaining VESC status groups are reserved for future fields. */
            break;
    }
}

const N630Measure_t * N630GetMeasurePoint(uint8_t can, uint8_t controller_id)
{
    if (can < 1 || can > 2 || controller_id > N630_MAX_ID) return NULL;
    return &n630_measure[can - 1][controller_id];
}
