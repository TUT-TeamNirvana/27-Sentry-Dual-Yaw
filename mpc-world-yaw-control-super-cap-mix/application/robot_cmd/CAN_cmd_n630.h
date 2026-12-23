/**
  ****************************(C) COPYRIGHT 2026 Polarbear****************************
  * @file       CAN_cmd_n630.h
  * @brief      N630/VESC CAN command and feedback interface.
  *
  * N630 uses the VESC CAN protocol:
  *   extended_id = (command_id << 8) | controller_id
  * Simple command payloads are signed big-endian integers.
  ****************************(C) COPYRIGHT 2026 Polarbear****************************
  */

#ifndef CAN_CMD_N630_H
#define CAN_CMD_N630_H

#include "motor.h"
#include "stdint.h"

/* VESC controller IDs are 8-bit values (0..255). */
#ifndef N630_MAX_ID
#define N630_MAX_ID 255
#endif

/* N630 status frames are user-configurable in VESC Tool. */
#ifndef N630_OFFLINE_TIME_MS
#define N630_OFFLINE_TIME_MS 100
#endif

/* VESC CAN command IDs used by N630. */
typedef enum {
    N630_CAN_PACKET_SET_DUTY = 0,
    N630_CAN_PACKET_SET_CURRENT = 1,
    N630_CAN_PACKET_SET_CURRENT_BRAKE = 2,
    N630_CAN_PACKET_SET_ERPM = 3,
    N630_CAN_PACKET_SET_POS = 4,
    N630_CAN_PACKET_SET_CURRENT_REL = 10,
    N630_CAN_PACKET_SET_CURRENT_BRAKE_REL = 11,
    N630_CAN_PACKET_SET_CURRENT_HANDBRAKE = 12,
    N630_CAN_PACKET_SET_CURRENT_HANDBRAKE_REL = 13,
    N630_CAN_PACKET_STATUS = 9,
    N630_CAN_PACKET_STATUS_2 = 14,
    N630_CAN_PACKET_STATUS_3 = 15,
    N630_CAN_PACKET_STATUS_4 = 16,
    N630_CAN_PACKET_STATUS_5 = 27,
    N630_CAN_PACKET_STATUS_6 = 58,
} N630CanPacketId_e;

/* Motor_s::mode values for N630SendMotor(). */
#define N630_MODE_DUTY       ((uint16_t)0x6300)
#define N630_MODE_CURRENT    ((uint16_t)0x6301)
#define N630_MODE_ERPM       ((uint16_t)0x6302)
#define N630_MODE_POSITION   ((uint16_t)0x6303)

/* Status groups received from a VESC/N630 controller. */
#define N630_STATUS_1_VALID  ((uint8_t)0x01)
#define N630_STATUS_4_VALID  ((uint8_t)0x02)
#define N630_STATUS_5_VALID  ((uint8_t)0x04)

typedef struct {
    int32_t erpm;
    int16_t current_x10;
    int16_t duty_x1000;
    int16_t temp_fet_x10;
    int16_t temp_motor_x10;
    int16_t current_in_x10;
    int16_t pid_pos_x50;
    int32_t tachometer_x6;
    int16_t voltage_in_x10;
    uint32_t last_status_time;
    uint8_t status_mask;
} N630Measure_t;

/* Direct VESC CAN commands. */
extern void N630SendDuty(uint8_t can, uint8_t controller_id, float duty);
extern void N630SendCurrent(uint8_t can, uint8_t controller_id, float current);
extern void N630SendCurrentBrake(uint8_t can, uint8_t controller_id, float current);
extern void N630SendErpm(uint8_t can, uint8_t controller_id, float erpm);
extern void N630SendPosition(uint8_t can, uint8_t controller_id, float position_degree);
extern void N630SendStop(uint8_t can, uint8_t controller_id);

/* Adapt the common Motor_s interface to N630's VESC units. */
extern void N630SendMotor(Motor_s * motor);
extern uint8_t N630GetPolePairs(MotorType_e motor_type);

/* Extended-ID receive path used by CAN_receive.c. */
extern bool N630IsStatusExtId(uint32_t ext_id);
extern void N630DecodeStatus(uint8_t can, uint32_t ext_id, const uint8_t rx_data[8]);
extern const N630Measure_t * N630GetMeasurePoint(uint8_t can, uint8_t controller_id);

#endif  // CAN_CMD_N630_H
