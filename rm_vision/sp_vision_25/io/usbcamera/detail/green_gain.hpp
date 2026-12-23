#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

#if defined(__ARM_NEON) || defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace sp_camera {

constexpr double kMinGreenGain = 0.25;
constexpr double kMaxGreenGain = 2.0;
constexpr uint16_t kNeutralGreenGainQ7 = 128;

inline bool valid_green_gain(double gain) {
  return std::isfinite(gain) && gain >= kMinGreenGain && gain <= kMaxGreenGain;
}

inline uint16_t green_gain_to_q7(double gain) {
  if (!valid_green_gain(gain)) {
    throw std::invalid_argument("green_gain must be in [0.25, 2.0]");
  }
  return static_cast<uint16_t>(std::clamp<long>(std::lround(gain * 128.0), 32L, 256L));
}

inline void apply_bgr_green_gain_inplace(
    uint8_t * data, uint32_t width, uint32_t height, uint32_t stride, uint16_t g_q7) {
  if (!data || !width || !height || g_q7 == kNeutralGreenGainQ7) {
    return;
  }

#if defined(__ARM_NEON) || defined(__aarch64__)
  const uint16x8_t vg = vdupq_n_u16(g_q7);
  for (uint32_t y = 0; y < height; ++y) {
    uint8_t * p = data + static_cast<size_t>(y) * stride;
    uint32_t x = 0;
    for (; x + 16u <= width; x += 16u) {
      uint8x16x3_t bgr = vld3q_u8(p + static_cast<size_t>(x) * 3u);
      const uint16x8_t lo = vmulq_u16(vmovl_u8(vget_low_u8(bgr.val[1])), vg);
      const uint16x8_t hi = vmulq_u16(vmovl_u8(vget_high_u8(bgr.val[1])), vg);
      bgr.val[1] = vcombine_u8(vqrshrn_n_u16(lo, 7), vqrshrn_n_u16(hi, 7));
      vst3q_u8(p + static_cast<size_t>(x) * 3u, bgr);
    }
    for (; x < width; ++x) {
      const size_t idx = static_cast<size_t>(x) * 3u + 1u;
      const uint32_t v = (static_cast<uint32_t>(p[idx]) * g_q7 + 64u) >> 7;
      p[idx] = static_cast<uint8_t>(v > 255u ? 255u : v);
    }
  }
#else
  for (uint32_t y = 0; y < height; ++y) {
    uint8_t * p = data + static_cast<size_t>(y) * stride;
    for (uint32_t x = 0; x < width; ++x) {
      const size_t idx = static_cast<size_t>(x) * 3u + 1u;
      const uint32_t v = (static_cast<uint32_t>(p[idx]) * g_q7 + 64u) >> 7;
      p[idx] = static_cast<uint8_t>(v > 255u ? 255u : v);
    }
  }
#endif
}

}  // namespace sp_camera
