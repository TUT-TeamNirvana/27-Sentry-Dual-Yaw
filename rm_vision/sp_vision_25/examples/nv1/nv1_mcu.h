#ifndef NV1_MCU_H
#define NV1_MCU_H
#include "nv1.h"

typedef struct {
  uint8_t buf[37], used;
  Nv1Command last;
  uint64_t deadline_us;
} Nv1Receiver;
typedef void (*Nv1VisionHandler)(const uint8_t *sp37);

static inline uint16_t nv1_crc(const uint8_t *b, unsigned n) {
  uint16_t crc=0xffff;
  while (n--) {
    crc ^= *b++;
    for (unsigned k=0;k<8;k++) crc=(uint16_t)((crc>>1)^((crc&1)?0x8408:0));
  }
  return crc;
}

/* Feed each UART byte in order. host_ns=0 means synchronization is unavailable.
 * mono_us is a 64-bit monotonic MCU clock. Call from the same task as nv1_velocity.
 * Returns 1 for accepted NV, 2 for SP, -1 for rejected data, 0 for incomplete. */
static inline int nv1_feed(Nv1Receiver *r, uint8_t byte, uint64_t host_ns,
                           uint64_t mono_us, Nv1VisionHandler vision) {
  uint8_t *b=r->buf;
  r->buf[r->used++]=byte;
  int result=0;
  while (r->used>=2) {
    int nav=b[0]=='N' && b[1]=='V';
    int sp=b[0]=='S' && b[1]=='P';
    if (nav || sp) {
      unsigned len=nav?NV1_SIZE:37;
      if (r->used<len) return result;
      if (nv1_crc(b,len-2)==(uint16_t)(b[len-2]|(b[len-1]<<8))) {
        if (sp) {
          if (vision) vision(b);
          result=2;
        } else {
          Nv1Command c;
          if (!nv1_decode(b,&c)) {
            r->last.valid=0;
            result=-1;
          } else if (c.stamp_ns<=r->last.stamp_ns ||
                     (r->last.stamp_ns && (uint32_t)(c.sequence-r->last.sequence-1u)>=0x7fffffffu)) {
            result=-1; /* duplicate/out of order, never extend the deadline */
          } else if (!host_ns || c.stamp_ns>host_ns || (c.valid && c.expires_ns<=host_ns)) {
            r->last.valid=0;
            result=-1;
          } else {
            r->last=c;
            r->deadline_us=c.valid ? mono_us+(c.expires_ns-host_ns)/1000 : mono_us;
            result=1;
          }
        }
        r->used=(uint8_t)(r->used-len);
        memmove(b,b+len,r->used);
        continue;
      }
      if (nav) r->last.valid=0;
      result=-1;
    }
    --r->used;
    memmove(b,b+1,r->used);
  }
  return result;
}

/* Run every control cycle, even during UART silence. */
static inline int nv1_velocity(Nv1Receiver *r, uint64_t host_ns, uint64_t mono_us,
                               float *vx, float *vy) {
  if (!r->last.valid || host_ns<r->last.stamp_ns || host_ns>=r->last.expires_ns ||
      mono_us>=r->deadline_us) {
    r->last.valid=0;
    *vx=*vy=0;
    return 0;
  }
  *vx=r->last.vx;
  *vy=r->last.vy;
  return 1;
}
#endif
