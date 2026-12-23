#pragma once
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
namespace sp_camera {
struct CaptureOptions {
  std::string device;
  uint32_t width = 0, height = 0;
  double fps = 0;
  int exposure = -1, gamma = -1, gain = -1;
};
struct JpegFrame {
  std::vector<uint8_t> bytes;
  std::chrono::steady_clock::time_point timestamp{};
  uint64_t sequence = 0;
  std::string timestamp_source;
};
class V4l2Capture {
 public:
  explicit V4l2Capture(const CaptureOptions & options);
  ~V4l2Capture();
  V4l2Capture(const V4l2Capture &) = delete;
  V4l2Capture & operator=(const V4l2Capture &) = delete;
  bool read(JpegFrame & frame); // bounded poll, false on timeout or corrupt buffer
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
