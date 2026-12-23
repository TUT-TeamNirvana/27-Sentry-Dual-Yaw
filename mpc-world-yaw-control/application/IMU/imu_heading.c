#include "IMU.h"
#include "main.h"
#include <math.h>
#include <string.h>

static IMUHeading_t heading;
static IMUAttitude_t attitude;
static uint32_t valid_since;

void IMU_HeadingReset(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t epoch = heading.epoch + 1U;
    heading = (IMUHeading_t){.epoch = epoch};
    attitude = (IMUAttitude_t){.epoch = epoch};
    valid_since = 0;
    __set_PRIMASK(mask);
}

void IMU_HeadingPublish(float yaw, float rate, bool solution_valid, uint32_t sample_ms)
{
    bool valid =
        solution_valid && isfinite(yaw) && fabsf(yaw) <= 3.142f && isfinite(rate) && fabsf(rate) <= 35.0f;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool gap = heading.samples && (uint32_t)(sample_ms - heading.sample_ms) > IMU_HEADING_MAX_GAP_MS;
    if (!valid || gap)
    {
        if (heading.samples)
            heading.epoch++;
        heading.samples = heading.ready = 0;
    }
    if (valid)
    {
        if (!heading.samples)
            valid_since = sample_ms;
        if (heading.samples != UINT32_MAX)
            heading.samples++;
        heading.yaw_rad = yaw;
        heading.yaw_rate_rad_s = rate;
        heading.sample_ms = sample_ms;
        heading.ready = (uint32_t)(sample_ms - valid_since) >= IMU_HEADING_WARMUP_MS;
    }
    __set_PRIMASK(mask);
}

bool IMU_ReadHeading(IMUHeading_t *out)
{
    if (out == NULL)
        return false;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = heading;
    __set_PRIMASK(mask);
    out->ready =
        out->ready && out->samples && (uint32_t)(HAL_GetTick() - out->sample_ms) < IMU_HEADING_MAX_AGE_MS;
    return out->ready != 0;
}

void IMU_AttitudePublish(const float q[4], const float gyro[3], bool solution_valid,
                         uint32_t sample_ms)
{
    IMUAttitude_t next = {.sample_ms = sample_ms};
    bool valid = solution_valid && q != NULL && gyro != NULL;
    float norm = 0;
    if (valid) {
        for (unsigned i = 0; i < 4; i++) {
            next.q[i] = q[i];
            norm += q[i] * q[i];
            valid = valid && isfinite(q[i]);
        }
        for (unsigned i = 0; i < 3; i++) {
            next.gyro[i] = gyro[i];
            valid = valid && isfinite(gyro[i]) && fabsf(gyro[i]) <= 35;
        }
        valid = valid && norm >= 0.25f && norm <= 2.25f;
    }
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    next.epoch = heading.epoch;
    next.ready = valid && heading.ready && heading.sample_ms == sample_ms;
    attitude = next;
    __set_PRIMASK(mask);
}

bool IMU_ReadAttitude(IMUAttitude_t *out)
{
    if (!out)
        return false;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = attitude;
    out->ready = out->ready && heading.ready && out->epoch == heading.epoch;
    __set_PRIMASK(mask);
    out->ready = out->ready &&
                 (uint32_t)(HAL_GetTick() - out->sample_ms) < IMU_HEADING_MAX_AGE_MS;
    return out->ready != 0;
}
