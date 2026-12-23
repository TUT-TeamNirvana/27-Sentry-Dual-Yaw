#ifndef SP_VISION_PROTOCOL_H
#define SP_VISION_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SP_VISION_RX_BYTES 37U
#define SP_VISION_TX_BYTES 43U
#define SP_VISION_TIMEOUT_MS 200U

typedef enum {
    SP_VISION_IDLE = 0,
    SP_VISION_AIM = 1,
    SP_VISION_AIM_FIRE = 2,
    SP_VISION_SEARCH = 3,
} SpVisionMode;

typedef struct {
    uint8_t mode;
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    float big_yaw_yaw;
    float big_yaw_pitch;
} SpVisionCommand;

typedef struct {
    uint8_t mode;
    float q[4];
    float yaw;
    float yaw_vel;
    float pitch;
    float pitch_vel;
    float bullet_speed;
    uint16_t bullet_count;
} SpGimbalState;

typedef struct {
    uint8_t bytes[SP_VISION_RX_BYTES];
    size_t used;
    SpVisionCommand command;
    uint32_t command_ms;
    uint32_t command_count;
    uint32_t crc_errors;
    uint32_t invalid_frames;
    bool command_seen;
} SpVisionParser;

void SpVisionParserInit(SpVisionParser *parser);
void SpVisionParserFeed(SpVisionParser *parser, const uint8_t *data,
                        size_t length, uint32_t received_ms);
bool SpVisionCommandRead(const SpVisionParser *parser, uint32_t now_ms,
                         SpVisionCommand *out);
bool SpVisionEncodeState(const SpGimbalState *state,
                         uint8_t out[SP_VISION_TX_BYTES]);

#endif
