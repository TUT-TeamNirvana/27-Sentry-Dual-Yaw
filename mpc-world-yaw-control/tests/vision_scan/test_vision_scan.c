#include "vision_scan_state.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    VisionScanController controller;
    VisionScanOutput output;
    VisionScanInput input = {0};
    VisionScanInit(&controller);

    VisionScanStep(&controller, &input, 1000U, &output);
    assert(output.state == VISION_SCAN_SEARCH);
    assert(fabsf(output.yaw_rate_rad_s) > 0.0f);
    assert(output.pitch_target_rad > 0.0f);
    const float first_yaw = output.yaw_rate_rad_s;
    VisionScanStep(&controller, &input, 4000U, &output);
    assert(output.yaw_rate_rad_s == -first_yaw);
    input.mode = 1U;
    input.yaw_rad = 1.25f;
    input.pitch_rad = -0.12f;
    for (unsigned i = 0; i < 10U; ++i)
        VisionScanStep(&controller, &input, 10U, &output);
    assert(output.state == VISION_SCAN_HANDOFF_READY);
    assert(output.handoff_ready);
    assert(output.yaw_rate_rad_s == 0.0f);
    assert(output.yaw_target_rad == 1.25f);
    assert(output.pitch_target_rad == -0.12f);
    input.mode = 2U;
    VisionScanStep(&controller, &input, 299U, &output);
    assert(output.state == VISION_SCAN_HANDOFF_READY);
    VisionScanStep(&controller, &input, 1U, &output);
    assert(output.state == VISION_SCAN_SEARCH);
    assert(!output.handoff_ready);
    puts("vision scan state tests passed");
    return 0;
}
