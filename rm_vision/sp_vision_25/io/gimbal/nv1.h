#ifndef SP25_NV1_H
#define SP25_NV1_H
/* Shared with the MCU example. Little endian, IEEE754 binary32. */
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <float.h>
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__ || FLT_MANT_DIG != 24
#error "NV1 requires little endian binary32"
#endif
enum { NV1_SIZE = 34, NV1_BODY = 32 };
typedef struct {
  uint32_t sequence;
  uint64_t stamp_ns, expires_ns;
  float vx, vy;
  uint8_t valid;
} Nv1Command;

/* Decode after CRC verification on MCU, before CRC generation on host. */
static inline int nv1_decode(const uint8_t *b, Nv1Command *out) {
  Nv1Command c;
  if (b[0]!='N' || b[1]!='V' || b[2]!=1 || b[3]>1) return 0;
  c.valid=b[3];
  memcpy(&c.sequence,b+4,4);
  memcpy(&c.stamp_ns,b+8,8);
  memcpy(&c.expires_ns,b+16,8);
  memcpy(&c.vx,b+24,4);
  memcpy(&c.vy,b+28,4);
  if (!c.stamp_ns || !isfinite(c.vx) || !isfinite(c.vy)) return 0;
  if (c.valid) {
    if (c.expires_ns<=c.stamp_ns || c.expires_ns-c.stamp_ns>100000000ULL ||
        hypotf(c.vx,c.vy)>2.5f) return 0;
  } else if (c.vx!=0 || c.vy!=0 || c.expires_ns!=0) return 0;
  *out=c;
  return 1;
}
#endif
