#ifndef IMU_H
#define IMU_H

#include "struct_typedef.h"
#include "macro_typedef.h"
#include <stdbool.h>

/* Relative yaw from the existing six-axis EKF. Z positive is CCW. */
#define IMU_HEADING_MAX_AGE_MS 10U
#define IMU_HEADING_MAX_GAP_MS 5U
#define IMU_HEADING_WARMUP_MS 500U
typedef struct {
    float yaw_rad, yaw_rate_rad_s;
    uint32_t sample_ms, samples, epoch;
    uint8_t ready;
} IMUHeading_t;
/* Only the IMU task resets/publishes. Readers receive a coherent, freshness-checked copy. */
void IMU_HeadingReset(void);
void IMU_HeadingPublish(float yaw, float rate, bool solution_valid, uint32_t sample_ms);
bool IMU_ReadHeading(IMUHeading_t *out);

/* Solver-frame quaternion and bias-corrected body angular velocity from ONE
 * EKF sample. Installation/heading-rate conversion belongs to the consumer. */
typedef struct {
    float q[4], gyro[3];
    uint32_t sample_ms, epoch;
    uint8_t ready;
} IMUAttitude_t;
void IMU_AttitudePublish(const float q[4], const float gyro[3], bool solution_valid,
                         uint32_t sample_ms);
bool IMU_ReadAttitude(IMUAttitude_t *out);

extern float GetImuAngle(uint8_t axis);
extern float GetImuVelocity(uint8_t axis);
extern float GetImuAccel(uint8_t axis);
extern float GetYawBias(void);

extern float get_raw_gyro(uint8_t axis);
extern float get_raw_accel(uint8_t axis);

#endif  // IMU_H
/*------------------------------ End of File ------------------------------*/
