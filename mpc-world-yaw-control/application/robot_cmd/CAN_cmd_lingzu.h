#ifndef CAN_CMD_LINGZU_H
#define CAN_CMD_LINGZU_H

#include "motor.h"
#include "stm32f4xx_hal.h"

#define LINGZU_NUM             127U
#define LINGZU_MASTER_ID       0xFDU
#define LINGZU_POSITION_LIMIT  12.57f
#define LINGZU_FEEDBACK_SPEED_LIMIT 50.0f
#define LINGZU_SPEED_LIMIT     10.0f
#define LINGZU_TORQUE_LIMIT    6.0f
#define LINGZU_CURRENT_LIMIT   1.0f

#define LINGZU_MODE_MOTION   0U
#define LINGZU_MODE_PP       1U
#define LINGZU_MODE_SPEED    2U
#define LINGZU_MODE_CURRENT  3U
#define LINGZU_MODE_CSP      5U

/* 发送诊断计数（2026-11-26），定义在 CAN_cmd_lingzu.c。
 * 配合 CAN_receive.h 里的 LingzuExtRx* 一起判读收发哪一侧断了。 */
extern volatile uint32_t LingzuTxOk;
extern volatile uint32_t LingzuTxBusy;
extern volatile uint32_t LingzuTxErr;

HAL_StatusTypeDef LingzuControl(
    Motor_s *p_motor, float torque, float position, float velocity, float kp, float kd);
HAL_StatusTypeDef LingzuMotionControl(Motor_s *p_motor, float kp, float kd);
HAL_StatusTypeDef LingzuSpeedControl(Motor_s *p_motor);
HAL_StatusTypeDef LingzuCurrentControl(Motor_s *p_motor);
HAL_StatusTypeDef LingzuEnable(Motor_s *p_motor);
HAL_StatusTypeDef LingzuSetMode(Motor_s *p_motor, uint8_t mode);
HAL_StatusTypeDef LingzuSetActiveReport(Motor_s *p_motor, bool enable);
HAL_StatusTypeDef LingzuEnableEl05Report(Motor_s *p_motor);
HAL_StatusTypeDef LingzuRequestFeedback(Motor_s *p_motor);
HAL_StatusTypeDef LingzuReadParam(Motor_s *p_motor, uint16_t index);
HAL_StatusTypeDef LingzuWriteParam(Motor_s *p_motor, uint16_t index, float value);
HAL_StatusTypeDef LingzuWriteParamU32(Motor_s *p_motor, uint16_t index, uint32_t value);
HAL_StatusTypeDef LingzuWriteParamU8(Motor_s *p_motor, uint16_t index, uint8_t value);
HAL_StatusTypeDef LingzuSendTarget(Motor_s *p_motor, float kp, float kd);
HAL_StatusTypeDef LingzuStop(Motor_s *p_motor, bool clear_fault);

void LingzuPitchSetLinkOnline(bool online);
bool LingzuPitchOnline(void);
bool LingzuPitchMitReady(void); /* RUNNING：可跟 MIT */
void LingzuPitchInit(void);
/* Legacy joint-space setters (manual fallback when IMU track not armed). */
void LingzuPitchSetJointTarget(float target_rad);
void LingzuPitchSetJointVelocity(float velocity_rad_s);
/* IMU-outer MIT: encoder only builds relative pos cmd; feedback is imu_err/rate. */
void LingzuPitchSetImuTrack(float imu_pitch_err_rad, float rate_cmd_rad_s,
                            float torque_ff_nm);
void LingzuPitchClearImuTrack(void);
/* 限位标定：RUNNING 后只发零增益 MIT， encoders 仍更新。 */
void LingzuPitchSetObserveOnly(bool enable);
/* MIT 力矩前馈（N·m），默认重力补偿；视觉加速度前馈叠在这上面。 */
void LingzuPitchSetTorqueFeedforward(float torque_nm);
void LingzuPitchStep(bool online, bool control_allowed, int16_t stick);
float LingzuPitchJointPosition(void);
float LingzuPitchMotorPosition(void);
/* Called from the CAN ISR for 8-byte extended data frames. */
void LingzuPitchReceive(const CAN_HandleTypeDef *bus, uint32_t id, const uint8_t data[8]);

#endif /* CAN_CMD_LINGZU_H */
