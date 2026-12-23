#pragma once
#include <chrono>
#include <memory>
#include <string>
#include <opencv2/core.hpp>
#include "buffer.hpp"

namespace sp_camera {
// Keep the complete Frame alive while using bgr: Mat alone does not own DMA memory.
struct Frame {
  std::shared_ptr<const Buffer> owner;
  cv::Mat bgr;
  std::chrono::steady_clock::time_point timestamp{};
  uint64_t sequence = 0;
  std::string camera;
  std::string timestamp_source;
};
enum class ReadStatus { frame, timeout, stopped, error };
}
