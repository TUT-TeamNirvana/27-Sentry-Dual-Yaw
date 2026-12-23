/* LIF协议适配：字段布局来自basic_framework_LIF/master_process.h。
 * 解析器重新实现，复用本工程DJI CRC16；没有执行控制的能力。 */
#include "pc_vision.h"
#include "CRC8_CRC16.h"
#include <float.h>
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && FLT_MANT_DIG == 24, "IEEE754 float32 required");
static uint16_t Read16(const uint8_t *p) { return (uint16_t)(p[0] | (uint16_t)p[1] << 8); }
static float ReadFloat(const uint8_t *p)
{
    uint32_t bits = (uint32_t)p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24;
    float f; memcpy(&f, &bits, 4); return f;
}
static void WriteFloat(uint8_t *p, float f)
{
    uint32_t bits; memcpy(&bits, &f, 4);
    for (unsigned i=0; i<4; ++i) p[i]=(uint8_t)(bits>>(8*i));
}
bool PcTargetValid(const PcTarget *t)
{
    if (!t || t->id > 7 || (t->armors_num != 2 && t->armors_num != 3 && t->armors_num != 4)) return false;
    return isfinite(t->x) && fabsf(t->x)<=100 && isfinite(t->y) && fabsf(t->y)<=100 &&
        isfinite(t->z) && fabsf(t->z)<=30 && isfinite(t->yaw) && fabsf(t->yaw)<=10000 &&
        isfinite(t->vx) && fabsf(t->vx)<=30 && isfinite(t->vy) && fabsf(t->vy)<=30 &&
        isfinite(t->vz) && fabsf(t->vz)<=30 && isfinite(t->v_yaw) && fabsf(t->v_yaw)<=100 &&
        isfinite(t->r1) && t->r1>0 && t->r1<=2 && isfinite(t->r2) && t->r2>0 && t->r2<=2 &&
        isfinite(t->dz) && fabsf(t->dz)<=2 && isfinite(t->p) && t->p>=0 &&
        isfinite(t->latency_s) && t->latency_s>=0 && t->latency_s<=1;
}
void PcParserInit(PcParser *p) { if (p) memset(p, 0, sizeof(*p)); }
static void Drop(PcParser *p, size_t n)
{
    p->used-=n; memmove(p->bytes, p->bytes+n, p->used);
}
static bool DecodeTarget(PcParser *p, uint32_t now)
{
    const uint8_t *b=p->bytes;
    if (b[1]&0x80U) { p->target_seen=false; return false; }
    /* tracking=0立即撤销旧目标，允许无目标包其他字段置零。 */
    if (!(b[1]&1U)) {
        memset(&p->target,0,sizeof(p->target));
        p->target_seen=true; p->target_ms=now; ++p->target_count;
        return true;
    }
    PcTarget t={.tracking=true, .id=(b[1]>>1)&7, .armors_num=(b[1]>>4)&7};
    float f[13]; for (unsigned i=0;i<13;++i) f[i]=ReadFloat(b+2+4*i);
    t.x=f[0]; t.y=f[1]; t.z=f[2]; t.yaw=f[3];
    t.vx=f[4]; t.vy=f[5]; t.vz=f[6]; t.v_yaw=f[7];
    t.r1=f[8]; t.r2=f[9]; t.dz=f[10]; t.p=f[11]; t.latency_s=f[12];
    if ((b[1]&0x80U) || !PcTargetValid(&t)) { p->target_seen=false; return false; }
    p->target=t; p->target_seen=true; p->target_ms=now; ++p->target_count; return true;
}
static bool DecodeNav(PcParser *p, uint32_t now)
{
    const uint8_t *b=p->bytes;
    PcNavigation n={.sequence=Read16(b+2), .vx=ReadFloat(b+4),
        .vy=ReadFloat(b+8), .wz=ReadFloat(b+12), .enabled=b[16]!=0};
    if (b[1]!=1 || b[16]>1 || b[17] || !isfinite(n.vx) || fabsf(n.vx)>10 ||
        !isfinite(n.vy) || fabsf(n.vy)>10 || !isfinite(n.wz) || fabsf(n.wz)>20) {
        p->nav.enabled=false; return false;
    }
    if (p->nav_seen) {
        uint16_t delta=(uint16_t)(n.sequence-p->nav.sequence);
        if (!delta || delta>=0x8000U) {
            /* PC重启归零只允许在超时后，以全零停止包重建序号基线。 */
            if ((uint32_t)(now-p->nav_ms)<PC_NAV_TIMEOUT_MS || n.enabled || n.vx || n.vy || n.wz) return false;
        }
    }
    if (!n.enabled) n.vx=n.vy=n.wz=0;
    p->nav=n; p->nav_seen=true; p->nav_ms=now; ++p->nav_count; return true;
}
void PcParserFeed(PcParser *p, const uint8_t *data, size_t len, uint32_t now)
{
    if (!p || !data) return;
    /* 断流后的残片不能与很久之后的新数据拼成一个旧目标。 */
    if (len && p->used && (uint32_t)(now-p->last_byte_ms)>=PC_TARGET_TIMEOUT_MS) p->used=0;
    if (len) p->last_byte_ms=now;
    for (size_t i=0;i<len;++i) {
        p->bytes[p->used++]=data[i];
        while (p->used) {
            size_t need=p->bytes[0]==0xA5 ? PC_TARGET_BYTES : (p->bytes[0]==0xA6 ? PC_NAV_BYTES : 0);
            if (!need) { Drop(p,1); continue; }
            if (p->used<need) break;
            if (!verify_CRC16_check_sum(p->bytes,(uint32_t)need)) {
                ++p->crc_errors; Drop(p,1); continue;
            }
            bool ok=need==PC_TARGET_BYTES ? DecodeTarget(p,now) : DecodeNav(p,now);
            if (!ok) ++p->invalid_frames;
            Drop(p,need);
        }
    }
}
bool PcTargetRead(const PcParser *p, uint32_t now, PcTarget *out)
{
    if (out) memset(out,0,sizeof(*out));
    if (!p || !out || !p->target_seen || !p->target.tracking ||
        (uint32_t)(now-p->target_ms)>=PC_TARGET_TIMEOUT_MS) return false;
    *out=p->target; return true;
}
bool PcNavigationRead(const PcParser *p, uint32_t now, PcNavigation *out)
{
    if (out) memset(out,0,sizeof(*out));
    if (!p || !out || !p->nav_seen || !p->nav.enabled ||
        (uint32_t)(now-p->nav_ms)>=PC_NAV_TIMEOUT_MS) return false;
    *out=p->nav; return true;
}
bool PcStateEncode(const PcState *s, uint8_t out[PC_STATE_BYTES])
{
    if (!s || !out || s->detect_color>1) return false;
    float f[6]={s->roll,s->pitch,s->yaw,s->aim_x,s->aim_y,s->aim_z};
    for (unsigned i=0;i<6;++i) if (!isfinite(f[i])) return false;
    out[0]=0x5A; out[1]=s->detect_color | ((uint8_t)s->reset_tracker<<1);
    for (unsigned i=0;i<6;++i) WriteFloat(out+2+4*i,f[i]);
    append_CRC16_check_sum(out,PC_STATE_BYTES); return true;
}

bool PcNavGroundToBody(float yaw_body_rad, float vx_g, float vy_g, float wz_g,
                       float *vx_b, float *vy_b, float *wz_b)
{
    if (vx_b) *vx_b = 0.0f;
    if (vy_b) *vy_b = 0.0f;
    if (wz_b) *wz_b = 0.0f;
    if (!vx_b || !vy_b || !wz_b) return false;
    if (!isfinite(yaw_body_rad) || !isfinite(vx_g) || !isfinite(vy_g) || !isfinite(wz_g))
        return false;
    const float c = cosf(yaw_body_rad);
    const float s = sinf(yaw_body_rad);
    *vx_b = c * vx_g + s * vy_g;
    *vy_b = -s * vx_g + c * vy_g;
    *wz_b = wz_g;
    return isfinite(*vx_b) && isfinite(*vy_b) && isfinite(*wz_b);
}