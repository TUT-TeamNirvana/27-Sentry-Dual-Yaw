#include "sp_vision_protocol.h"

#include "CRC8_CRC16.h"

#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == 4U, "SP vision protocol requires float32");

static float ReadFloat(const uint8_t *bytes)
{
    uint32_t bits = (uint32_t)bytes[0] |
        ((uint32_t)bytes[1] << 8) |
        ((uint32_t)bytes[2] << 16) |
        ((uint32_t)bytes[3] << 24);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void WriteFloat(uint8_t *bytes, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    bytes[0] = (uint8_t)bits;
    bytes[1] = (uint8_t)(bits >> 8);
    bytes[2] = (uint8_t)(bits >> 16);
    bytes[3] = (uint8_t)(bits >> 24);
}

static bool FiniteCommand(const SpVisionCommand *command)
{
    const float values[] = {
        command->yaw, command->yaw_vel, command->yaw_acc,
        command->pitch, command->pitch_vel, command->pitch_acc,
        command->big_yaw_yaw, command->big_yaw_pitch,
    };
    if (command->mode > SP_VISION_SEARCH) return false;
    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)
        if (!isfinite(values[i])) return false;
    return true;
}

static void Drop(SpVisionParser *parser, size_t count)
{
    parser->used -= count;
    memmove(parser->bytes, parser->bytes + count, parser->used);
}

void SpVisionParserInit(SpVisionParser *parser)
{
    if (parser != NULL) memset(parser, 0, sizeof(*parser));
}

void SpVisionParserFeed(SpVisionParser *parser, const uint8_t *data,
                        size_t length, uint32_t received_ms)
{
    if (parser == NULL || data == NULL) return;
    for (size_t i = 0; i < length; ++i) {
        parser->bytes[parser->used++] = data[i];
        while (parser->used != 0U) {
            if (parser->bytes[0] != 'S' ||
                (parser->used >= 2U && parser->bytes[1] != 'P')) {
                Drop(parser, 1U);
                continue;
            }
            if (parser->used < SP_VISION_RX_BYTES) break;
            if (!verify_CRC16_check_sum(parser->bytes, SP_VISION_RX_BYTES)) {
                ++parser->crc_errors;
                Drop(parser, 1U);
                continue;
            }
            SpVisionCommand command = {
                .mode = parser->bytes[2],
                .yaw = ReadFloat(parser->bytes + 3U),
                .yaw_vel = ReadFloat(parser->bytes + 7U),
                .yaw_acc = ReadFloat(parser->bytes + 11U),
                .pitch = ReadFloat(parser->bytes + 15U),
                .pitch_vel = ReadFloat(parser->bytes + 19U),
                .pitch_acc = ReadFloat(parser->bytes + 23U),
                .big_yaw_yaw = ReadFloat(parser->bytes + 27U),
                .big_yaw_pitch = ReadFloat(parser->bytes + 31U),
            };
            if (FiniteCommand(&command)) {
                parser->command = command;
                parser->command_ms = received_ms;
                parser->command_seen = true;
                ++parser->command_count;
            } else {
                ++parser->invalid_frames;
            }
            Drop(parser, SP_VISION_RX_BYTES);
        }
    }
}

bool SpVisionCommandRead(const SpVisionParser *parser, uint32_t now_ms,
                         SpVisionCommand *out)
{
    if (out != NULL) memset(out, 0, sizeof(*out));
    if (parser == NULL || out == NULL || !parser->command_seen ||
        (uint32_t)(now_ms - parser->command_ms) >= SP_VISION_TIMEOUT_MS)
        return false;
    *out = parser->command;
    return true;
}

bool SpVisionEncodeState(const SpGimbalState *state,
                         uint8_t out[SP_VISION_TX_BYTES])
{
    if (state == NULL || out == NULL || state->mode > SP_VISION_SEARCH ||
        !isfinite(state->yaw) || !isfinite(state->yaw_vel) ||
        !isfinite(state->pitch) || !isfinite(state->pitch_vel) ||
        !isfinite(state->bullet_speed) || state->bullet_speed <= 0.0f)
        return false;

    float norm2 = 0.0f;
    for (unsigned i = 0; i < 4U; ++i) {
        if (!isfinite(state->q[i])) return false;
        norm2 += state->q[i] * state->q[i];
    }
    if (!isfinite(norm2) || norm2 < 0.25f || norm2 > 2.25f) return false;
    const float inverse_norm = 1.0f / sqrtf(norm2);

    memset(out, 0, SP_VISION_TX_BYTES);
    out[0] = 'S';
    out[1] = 'P';
    out[2] = state->mode;
    for (unsigned i = 0; i < 4U; ++i)
        WriteFloat(out + 3U + i * 4U, state->q[i] * inverse_norm);
    WriteFloat(out + 19U, state->yaw);
    WriteFloat(out + 23U, state->yaw_vel);
    WriteFloat(out + 27U, state->pitch);
    WriteFloat(out + 31U, state->pitch_vel);
    WriteFloat(out + 35U, state->bullet_speed);
    out[39] = (uint8_t)state->bullet_count;
    out[40] = (uint8_t)(state->bullet_count >> 8);
    append_CRC16_check_sum(out, SP_VISION_TX_BYTES);
    return true;
}
