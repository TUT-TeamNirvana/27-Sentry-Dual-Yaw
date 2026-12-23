#include "sp_vision_protocol.h"
#include "CRC8_CRC16.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const uint8_t stop_frame[SP_VISION_RX_BYTES] = {
    0x53,0x50,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xb2,
};
static const uint8_t aim_frame[SP_VISION_RX_BYTES] = {
    0x53,0x50,0x01,0xcd,0xcc,0xcc,0x3d,0xcd,0xcc,0x4c,0x3e,0x9a,0x99,
    0x99,0x3e,0xcd,0xcc,0x4c,0xbd,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xb1,0x79,
};
static const uint8_t search_frame[SP_VISION_RX_BYTES] = {
    0x53,0x50,0x03,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0xd8,0x0f,0x49,0x3f,0xcd,0xcc,0x4c,0x3d,0xc6,0x30,
};
static const uint8_t state_frame[SP_VISION_TX_BYTES] = {
    0x53,0x50,0x01,0x00,0x00,0x80,0x3f,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x80,0x3e,0x00,0x00,0x00,
    0x00,0xcd,0xcc,0xcc,0xbd,0x00,0x00,0x00,0x00,0x00,0x00,0xc0,0x41,
    0x01,0x00,0x0b,0x31,
};

int main(void)
{
    SpVisionParser parser;
    SpVisionParserInit(&parser);
    const uint8_t noise[] = {0x00, 'S', 0x00, 0x7f};
    SpVisionParserFeed(&parser, noise, sizeof(noise), 10U);
    SpVisionParserFeed(&parser, aim_frame, 9U, 20U);
    SpVisionParserFeed(&parser, aim_frame + 9U, sizeof(aim_frame) - 9U, 20U);
    SpVisionCommand command;
    assert(SpVisionCommandRead(&parser, 20U, &command));
    assert(command.mode == SP_VISION_AIM);
    assert(fabsf(command.yaw - 0.10f) < 1e-6f);
    assert(fabsf(command.pitch + 0.05f) < 1e-6f);
    assert(fabsf(command.yaw_vel - 0.20f) < 1e-6f);
    assert(fabsf(command.yaw_acc - 0.30f) < 1e-6f);
    assert(!SpVisionCommandRead(&parser, 220U, &command));

    SpVisionParserFeed(&parser, search_frame, sizeof(search_frame), 221U);
    assert(SpVisionCommandRead(&parser, 221U, &command));
    assert(command.mode == SP_VISION_SEARCH);
    assert(fabsf(command.big_yaw_yaw - 0.785398f) < 1e-5f);
    assert(fabsf(command.big_yaw_pitch - 0.05f) < 1e-6f);
    SpVisionParserFeed(&parser, stop_frame, sizeof(stop_frame), 222U);
    assert(SpVisionCommandRead(&parser, 222U, &command));
    assert(command.mode == SP_VISION_IDLE);

    uint8_t corrupt[SP_VISION_RX_BYTES];
    memcpy(corrupt, aim_frame, sizeof(corrupt));
    corrupt[8] ^= 0x80U;
    const uint32_t accepted = parser.command_count;
    SpVisionParserFeed(&parser, corrupt, sizeof(corrupt), 223U);
    assert(parser.command_count == accepted);
    assert(parser.crc_errors != 0U);
    /* Even unused mode3 fields must not inject NaN/Inf through the parser. */
    uint8_t invalid[SP_VISION_RX_BYTES];
    memcpy(invalid,search_frame,sizeof(invalid));
    const float nan_value=NAN;
    memcpy(invalid+11,&nan_value,sizeof(nan_value));
    append_CRC16_check_sum(invalid,sizeof(invalid));
    SpVisionParserFeed(&parser,invalid,sizeof(invalid),224U);
    assert(parser.command_count==accepted && parser.invalid_frames==1);
    const float inf_value=INFINITY;
    memcpy(invalid+11,&inf_value,sizeof(inf_value));
    append_CRC16_check_sum(invalid,sizeof(invalid));
    SpVisionParserFeed(&parser,invalid,sizeof(invalid),225U);
    assert(parser.command_count==accepted && parser.invalid_frames==2);
    uint8_t joined[2*SP_VISION_RX_BYTES];
    memcpy(joined,search_frame,SP_VISION_RX_BYTES);
    memcpy(joined+SP_VISION_RX_BYTES,aim_frame,SP_VISION_RX_BYTES);
    SpVisionParserFeed(&parser,joined,sizeof(joined),226U);
    assert(parser.command_count==accepted+2 && parser.command.mode==SP_VISION_AIM);

    const SpGimbalState state = {
        .mode = SP_VISION_AIM,
        .q = {1.0f, 0.0f, 0.0f, 0.0f},
        .yaw = 0.25f,
        .pitch = -0.10f,
        .bullet_speed = 24.0f,
        .bullet_count = 1U,
    };
    uint8_t encoded[SP_VISION_TX_BYTES];
    assert(SpVisionEncodeState(&state, encoded));
    assert(memcmp(encoded, state_frame, sizeof(encoded)) == 0);
    puts("PASS sp_vision_25: 37B RX, 43B TX, split/noise/CRC/watchdog");
    return 0;
}
