#pragma once

#include "GxIAPI.h"
#include "io/camera.hpp"

#include <cstdint>
#include <yaml-cpp/yaml.h>

namespace io
{
class Daheng final : public CameraBase
{
public:
  explicit Daheng(const YAML::Node & config);
  ~Daheng() override;
  Daheng(const Daheng &) = delete;
  Daheng & operator=(const Daheng &) = delete;

  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;

private:
  void cleanup() noexcept;

  bool lib_initialized_ = false;
  bool streaming_ = false;
  GX_DEV_HANDLE handle_ = nullptr;
  int grab_fifo_priority_ = 0;
  int timeout_ms_ = 200;
  int64_t width_ = 0;
  int64_t height_ = 0;
  int64_t pixel_format_ = 0;
  uint64_t incomplete_frame_count_ = 0;
  uint64_t timeout_count_ = 0;
};
}  // namespace io
