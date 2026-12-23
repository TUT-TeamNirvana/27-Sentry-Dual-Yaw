#pragma once

#include <libuvc/libuvc.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

namespace sp_camera {

inline bool is_mjpeg_mode_advertised(
  uvc_device_handle_t * handle, uint32_t width, uint32_t height, uint32_t fps)
{
  if (!handle || !fps) return false;
  for (const auto * format = uvc_get_format_descs(handle); format; format = format->next) {
    if (format->bDescriptorSubtype != UVC_VS_FORMAT_MJPEG) continue;
    for (const auto * frame = format->frame_descs; frame; frame = frame->next) {
      if (frame->wWidth != width || frame->wHeight != height) continue;
      if (frame->intervals) {
        for (const uint32_t * iv = frame->intervals; *iv; ++iv) {
          if (10000000 / *iv == fps) return true;
        }
      } else if (frame->dwMinFrameInterval > 0) {
        const uint32_t iv = 10000000 / fps;
        if (iv >= frame->dwMinFrameInterval && iv <= frame->dwMaxFrameInterval) return true;
      }
    }
  }
  return false;
}

inline uvc_stream_ctrl_t probe_mjpeg_stream_ctrl(
  uvc_device_handle_t * handle, const std::string & label,
  uint32_t width, uint32_t height, uint32_t fps)
{
  if (!is_mjpeg_mode_advertised(handle, width, height, fps)) {
    throw std::runtime_error(
      label + ": requested MJPEG mode " + std::to_string(width) + "x" +
      std::to_string(height) + "@" + std::to_string(fps) +
      " not advertised in USB descriptors");
  }

  uvc_stream_ctrl_t ctrl{};
  constexpr int kMaxProbeAttempts = 3;
  std::string last_reason = "payload=0";
  const double fps_tol = std::max(0.05, static_cast<double>(fps) * 0.01);
  for (int attempt = 1; attempt <= kMaxProbeAttempts; ++attempt) {
    ctrl = uvc_stream_ctrl_t{};
    const auto probe_rc = uvc_get_stream_ctrl_format_size(
      handle, &ctrl, UVC_FRAME_FORMAT_MJPEG, width, height, fps);
    if (probe_rc == UVC_SUCCESS && ctrl.dwMaxPayloadTransferSize != 0) {
      const double actual_fps =
        ctrl.dwFrameInterval != 0 ? (1e7 / static_cast<double>(ctrl.dwFrameInterval)) : 0.0;
      if (ctrl.dwFrameInterval != 0 &&
          std::abs(actual_fps - static_cast<double>(fps)) <= fps_tol) {
        return ctrl;
      }
      last_reason = "frame interval mismatch (got " + std::to_string(actual_fps) +
        " fps, want " + std::to_string(fps) + " fps)";
      std::clog << label << " UVC Probe " << last_reason << " (attempt " << attempt << "/"
                << kMaxProbeAttempts << ")\n";
      if (attempt < kMaxProbeAttempts) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      continue;
    }
    if (probe_rc == UVC_ERROR_INVALID_MODE) {
      std::clog << label << " UVC Probe returned Invalid mode for advertised MJPEG mode (attempt "
                << attempt << "/" << kMaxProbeAttempts << ")\n";
      if (attempt == kMaxProbeAttempts) {
        throw std::runtime_error(
          std::string("UVC Probe: ") + uvc_strerror(static_cast<uvc_error_t>(probe_rc)));
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      continue;
    }
    if (probe_rc != UVC_SUCCESS) {
      throw std::runtime_error(
        std::string("UVC Probe: ") + uvc_strerror(static_cast<uvc_error_t>(probe_rc)));
    }
    last_reason = "payload=0";
    std::clog << label << " UVC Probe returned payload=0 (attempt " << attempt << "/"
              << kMaxProbeAttempts << ")\n";
    if (attempt < kMaxProbeAttempts) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
  throw std::runtime_error(
    label + ": UVC Probe failed (" + last_reason + ") after " +
    std::to_string(kMaxProbeAttempts) + " attempts");
}

}  // namespace sp_camera
