/* 同口帧头解复用 + G→B：镜像 pc_usb_link DemuxFeedByte（完整帧顺序，同帧可半包）。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "CRC8_CRC16.h"
#include "pc_vision.h"
#include "sp_vision_protocol.h"

static void Write16(uint8_t *p, uint16_t v)
{ p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void WriteFloat(uint8_t *p, float f)
{
    uint32_t bits; memcpy(&bits,&f,4);
    for (unsigned i=0;i<4;i++) p[i]=(uint8_t)(bits>>(8*i));
}
static void EncodeNav(uint8_t out[PC_NAV_BYTES], uint16_t seq, float vx, float vy,
                      float wz, uint8_t enabled)
{
    memset(out,0,PC_NAV_BYTES);
    out[0]=0xA6; out[1]=1; Write16(out+2,seq);
    WriteFloat(out+4,vx); WriteFloat(out+8,vy); WriteFloat(out+12,wz);
    out[16]=enabled; append_CRC16_check_sum(out,PC_NAV_BYTES);
}

static const uint8_t aim_frame[SP_VISION_RX_BYTES] = {
    0x53,0x50,0x01,0xcd,0xcc,0xcc,0x3d,0xcd,0xcc,0x4c,0x3e,0x9a,0x99,
    0x99,0x3e,0xcd,0xcc,0x4c,0xbd,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xb1,0x79,
};

typedef enum { D_IDLE=0, D_SP, D_NAV, D_TARGET } DemuxKind;
static DemuxKind kind;
static uint8_t buf[PC_TARGET_BYTES];
static size_t used;
static uint32_t stamp;
static SpVisionParser vision;
static PcParser nav;

static void DemuxReset(void) { kind=D_IDLE; used=0; stamp=0; }
static void DemuxFeedByte(uint8_t byte, uint32_t t)
{
    if (used && (uint32_t)(t-stamp) >= PC_TARGET_TIMEOUT_MS) DemuxReset();
    if (kind==D_IDLE) {
        if (byte==(uint8_t)'S') { kind=D_SP; buf[0]=byte; used=1; stamp=t; }
        else if (byte==0xA6U) { kind=D_NAV; buf[0]=byte; used=1; stamp=t; }
        else if (byte==0xA5U) { kind=D_TARGET; buf[0]=byte; used=1; stamp=t; }
        return;
    }
    if (kind==D_SP && used==1U && byte!=(uint8_t)'P') {
        DemuxReset(); DemuxFeedByte(byte,t); return;
    }
    if (used >= sizeof(buf)) { DemuxReset(); DemuxFeedByte(byte,t); return; }
    buf[used++]=byte; stamp=t;
    size_t need = kind==D_SP ? SP_VISION_RX_BYTES :
                  kind==D_NAV ? PC_NAV_BYTES :
                  kind==D_TARGET ? PC_TARGET_BYTES : 0U;
    if (!need || used < need) return;
    if (kind==D_SP) SpVisionParserFeed(&vision, buf, need, t);
    else PcParserFeed(&nav, buf, need, t);
    DemuxReset();
}

static void Feed(const uint8_t *data, size_t len, uint32_t t)
{
    for (size_t i=0;i<len;i++) DemuxFeedByte(data[i], t);
}

int main(void)
{
    float vx,vy,wz;
    assert(PcNavGroundToBody(0.0f, 1.0f, 2.0f, 0.3f, &vx,&vy,&wz));
    assert(fabsf(vx-1.0f)<1e-6f && fabsf(vy-2.0f)<1e-6f && fabsf(wz-0.3f)<1e-6f);
    assert(PcNavGroundToBody(1.5707963f, 1.0f, 0.0f, -0.5f, &vx,&vy,&wz));
    assert(fabsf(vx-0.0f)<1e-5f && fabsf(vy+1.0f)<1e-5f);
    assert(!PcNavGroundToBody(0.0f, NAN, 0.0f, 0.0f, &vx,&vy,&wz));

    SpVisionParserInit(&vision);
    PcParserInit(&nav);
    DemuxReset();

    uint8_t nav_frame[PC_NAV_BYTES];
    EncodeNav(nav_frame, 1U, 1.5f, -0.25f, 0.4f, 1U);

    /* 噪声 + SP 半包粘包 + 完整 0xA6 + 又一条 SP */
    const uint8_t noise[] = {0x00,0x11,0x7F};
    Feed(noise, sizeof(noise), 50U);
    Feed(aim_frame, 12U, 100U);
    Feed(aim_frame+12U, SP_VISION_RX_BYTES-12U, 100U);
    Feed(nav_frame, 8U, 110U);
    Feed(nav_frame+8U, PC_NAV_BYTES-8U, 110U);
    Feed(aim_frame, SP_VISION_RX_BYTES, 120U);

    SpVisionCommand cmd;
    PcNavigation pc_nav;
    assert(SpVisionCommandRead(&vision, 120U, &cmd));
    assert(cmd.mode==SP_VISION_AIM && fabsf(cmd.yaw-0.10f)<1e-6f);
    assert(PcNavigationRead(&nav, 120U, &pc_nav));
    assert(pc_nav.enabled && fabsf(pc_nav.vx-1.5f)<1e-6f);
    assert(fabsf(pc_nav.vy+0.25f)<1e-6f && fabsf(pc_nav.wz-0.4f)<1e-6f);

    /* 导航超时独立 */
    assert(!PcNavigationRead(&nav, 120U+PC_NAV_TIMEOUT_MS, &pc_nav));
    assert(SpVisionCommandRead(&vision, 120U+50U, &cmd));

    puts("PASS pc demux+G2B: header router, ordered mixed SP/0xA6, timeout");
    return 0;
}