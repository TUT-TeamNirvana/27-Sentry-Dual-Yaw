// Copyright 2026 rm_vision contributors. Licensed under BSD-3-Clause; see LICENSE.
#ifndef USB_CAM__CAPTURE_CLOCK_HPP_
#define USB_CAM__CAPTURE_CLOCK_HPP_
#include <cstdint>
namespace usb_cam {
// Use a fresh clock pair for each frame. A startup-only epoch shift goes stale after NTP steps.
inline std::int64_t capture_epoch_us(std::int64_t capture_monotonic_us,
                                    std::int64_t monotonic_now_us, std::int64_t epoch_now_us) {
  return epoch_now_us - (monotonic_now_us - capture_monotonic_us);
}
}
#endif
