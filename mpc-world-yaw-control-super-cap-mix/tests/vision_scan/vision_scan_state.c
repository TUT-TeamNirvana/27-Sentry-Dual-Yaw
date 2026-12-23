#include "vision_scan_state.h"

#define SEARCH_YAW_RATE_RAD_S 0.8f
#define SEARCH_YAW_REVERSAL_MS 4000U
#define PITCH_MIN_RAD (-0.25f)
#define PITCH_MAX_RAD 0.25f
#define PITCH_SCAN_RATE_RAD_S 0.20f
#define LOCK_CONFIRM_MS 100U
#define LOCK_LOSS_TIMEOUT_MS 300U

static float clampf(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

void VisionScanInit(VisionScanController *controller)
{
    if (!controller) return;
    *controller = (VisionScanController){
        .state = VISION_SCAN_SEARCH,
        .yaw_rate_rad_s = SEARCH_YAW_RATE_RAD_S,
        .pitch_direction = 1.0f,
    };
}

void VisionScanStep(VisionScanController *controller, const VisionScanInput *input,
                    unsigned elapsed_ms, VisionScanOutput *output)
{
    if (!controller || !output) return;
    const bool vision_locked = input && input->mode == 1U;

    if (controller->state == VISION_SCAN_HANDOFF_READY) {
        if (!vision_locked) {
            controller->lost_ms += elapsed_ms;
            if (controller->lost_ms >= LOCK_LOSS_TIMEOUT_MS) {
                controller->state = VISION_SCAN_SEARCH;
                controller->lost_ms = 0U;
                controller->lock_ms = 0U;
            }
        } else {
            controller->lost_ms = 0U;
        }
    } else if (vision_locked) {
        controller->lock_ms += elapsed_ms;
        controller->lost_ms = 0U;
        if (controller->lock_ms >= LOCK_CONFIRM_MS)
            controller->state = VISION_SCAN_HANDOFF_READY;
        else
            controller->state = VISION_SCAN_LOCK_CONFIRM;
    } else {
        controller->lock_ms = 0U;
        controller->lost_ms = 0U;
        controller->state = VISION_SCAN_SEARCH;
    }

    if (controller->state == VISION_SCAN_SEARCH) {
        controller->yaw_phase_ms += elapsed_ms;
        while (controller->yaw_phase_ms >= SEARCH_YAW_REVERSAL_MS) {
            controller->yaw_phase_ms -= SEARCH_YAW_REVERSAL_MS;
            controller->yaw_rate_rad_s = -controller->yaw_rate_rad_s;
        }
        controller->pitch_target_rad = clampf(
            controller->pitch_target_rad + controller->pitch_direction *
            PITCH_SCAN_RATE_RAD_S * ((float)elapsed_ms / 1000.0f),
            PITCH_MIN_RAD, PITCH_MAX_RAD);
        if (controller->pitch_target_rad >= PITCH_MAX_RAD ||
            controller->pitch_target_rad <= PITCH_MIN_RAD)
            controller->pitch_direction = -controller->pitch_direction;
        output->yaw_rate_rad_s = controller->yaw_rate_rad_s;
        output->yaw_target_rad = 0.0f;
        output->pitch_target_rad = controller->pitch_target_rad;
        output->handoff_ready = false;
    } else {
        output->yaw_rate_rad_s = 0.0f;
        output->yaw_target_rad = (input && vision_locked) ? input->yaw_rad : 0.0f;
        output->pitch_target_rad = (input && vision_locked) ? input->pitch_rad : controller->pitch_target_rad;
        output->handoff_ready = controller->state == VISION_SCAN_HANDOFF_READY;
    }
    output->state = controller->state;
}
