#ifndef VISION_SCAN_STATE_H
#define VISION_SCAN_STATE_H

#include <stdbool.h>

typedef enum {
    VISION_SCAN_SEARCH = 0,
    VISION_SCAN_LOCK_CONFIRM,
    VISION_SCAN_HANDOFF_READY,
} VisionScanState;

typedef struct {
    VisionScanState state;
    float yaw_rate_rad_s;
    float yaw_target_rad;
    float pitch_target_rad;
    bool handoff_ready;
} VisionScanOutput;

typedef struct {
    unsigned mode; /* 0=stop, 1=upper-computer aim, 2=fire (rejected), 3=aux search */
    float yaw_rad;
    float pitch_rad;
} VisionScanInput;

typedef struct {
    VisionScanState state;
    float yaw_rate_rad_s;
    float pitch_target_rad;
    float pitch_direction;
    unsigned yaw_phase_ms;
    unsigned lock_ms;
    unsigned lost_ms;
} VisionScanController;

void VisionScanInit(VisionScanController *controller);
void VisionScanStep(VisionScanController *controller, const VisionScanInput *input,
                    unsigned elapsed_ms, VisionScanOutput *output);

#endif
