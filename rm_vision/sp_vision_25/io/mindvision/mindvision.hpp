#pragma once
#include "io/camera.hpp"
#include "CameraApi.h"
#include <yaml-cpp/yaml.h>

namespace io
{
// Synchronous adaptation of the manufacturer's SDK demo/OpenCv/main.cpp.
// Each read returns independently owned BGR storage; errors propagate to caller.
class MindVision final : public CameraBase
{
public:
  explicit MindVision(const YAML::Node & config);
  ~MindVision() override;
  MindVision(const MindVision &) = delete;
  MindVision & operator=(const MindVision &) = delete;
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;
private:
  CameraHandle handle_ = -1;
  int timeout_ms_ = 0;
  int max_width_ = 0, max_height_ = 0;
};
}
