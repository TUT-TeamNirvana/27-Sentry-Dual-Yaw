#include "perceptron.hpp"

#include <yaml-cpp/yaml.h>

#include <array>
#include <chrono>
#include <memory>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

#include "tasks/rm_detector/config.hpp"
#include "tasks/rm_detector/sp_adapter.hpp"
#include "tools/logger.hpp"

namespace omniperception
{
namespace
{
size_t parse_queue_size(const YAML::Node & omni_node)
{
  if (!omni_node || !omni_node["queue_size"]) return 10;
  const long long raw = omni_node["queue_size"].as<long long>();
  if (raw < 1) {
    throw std::invalid_argument("omniperception: queue_size must be >= 1");
  }
  return static_cast<size_t>(raw);
}
}  // namespace

Perceptron::Perceptron(
  io::USBCamera * usbcam1, io::USBCamera * usbcam2, io::USBCamera * usbcam3,
  io::USBCamera * usbcam4, const std::string & config_path)
: detection_queue_(parse_queue_size(YAML::LoadFile(config_path)["omniperception"])),
  decider_(config_path),
  opencv_num_threads_(1),
  read_timeout_ms_(100),
  stop_flag_(false)
{
  const YAML::Node yaml = YAML::LoadFile(config_path);
  if (const auto omni = yaml["omniperception"]) {
    if (omni["opencv_num_threads"]) {
      opencv_num_threads_ = omni["opencv_num_threads"].as<int>();
      if (opencv_num_threads_ < 0) {
        throw std::invalid_argument("omniperception: opencv_num_threads must be >= 0");
      }
    }
    if (omni["read_timeout_ms"]) {
      read_timeout_ms_ = omni["read_timeout_ms"].as<int>();
      if (read_timeout_ms_ <= 0) {
        throw std::invalid_argument("omniperception: read_timeout_ms must be > 0");
      }
    }
    if (omni["cpu_cores"]) {
      cpu_cores_ = omni["cpu_cores"].as<std::vector<int>>();
      if (!cpu_cores_.empty()) {
        if (cpu_cores_.size() != 4) {
          throw std::invalid_argument("omniperception: cpu_cores must contain 4 entries");
        }
        for (int core : cpu_cores_) {
          if (core < 0) {
            throw std::invalid_argument("omniperception: cpu_cores entries must be >= 0");
          }
        }
      }
    }
  }

  const std::array<io::USBCamera *, 4> cams = {usbcam1, usbcam2, usbcam3, usbcam4};
  bool any_cam = false;
  for (auto * cam : cams) {
    if (cam != nullptr) {
      any_cam = true;
      break;
    }
  }
  if (!any_cam) {
    throw std::invalid_argument("omniperception::Perceptron requires at least one non-null USBCamera");
  }

  if (opencv_num_threads_ > 0) {
    cv::setNumThreads(opencv_num_threads_);
  }

  const auto det_cfg = rm_detector::load_config(config_path, "omni_rm_detector");
  for (size_t i = 0; i < cams.size(); ++i) {
    if (!cams[i]) continue;
    auto detector = std::make_unique<rm_detector::Detector>(det_cfg);
    const int cpu_core = cpu_cores_.empty() ? -1 : cpu_cores_[i];
    threads_.emplace_back([this, cam = cams[i], det = std::move(detector), cpu_core]() mutable {
      parallel_infer(cam, std::move(det), cpu_core);
    });
  }

  tools::logger()->info(
    "Perceptron initialized with rm_detector ({} threads, cv::getNumThreads={}).",
    threads_.size(), cv::getNumThreads());
}

Perceptron::~Perceptron()
{
  stop_flag_.store(true, std::memory_order_release);
  for (auto & t : threads_) {
    if (t.joinable()) {
      t.join();
    }
  }
  tools::logger()->info("Perceptron destructed.");
}

std::vector<DetectionResult> Perceptron::get_detection_queue()
{
  std::vector<DetectionResult> result;
  DetectionResult temp;

  while (!detection_queue_.empty()) {
    detection_queue_.pop(temp);
    result.push_back(std::move(temp));
  }

  return result;
}

void Perceptron::parallel_infer(
  io::USBCamera * cam, std::unique_ptr<rm_detector::Detector> detector, int cpu_core)
{
  if (!cam || !detector) {
    tools::logger()->error("Perceptron worker received null camera or detector pointer!");
    return;
  }

#ifdef __linux__
  if (cpu_core >= 0) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu_core, &set);
    const int rc = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    if (rc != 0) {
      tools::logger()->error(
        "Perceptron camera {} failed to pin thread to CPU {}: err={}",
        cam->device_name, cpu_core, rc);
    }
  }
#else
  (void)cpu_core;
#endif

  try {
    while (!stop_flag_.load(std::memory_order_acquire)) {
      sp_camera::Frame frame;
      const auto status = cam->read_frame(frame, std::chrono::milliseconds(read_timeout_ms_));
      if (status == sp_camera::ReadStatus::stopped) break;
      if (status == sp_camera::ReadStatus::error) {
        tools::logger()->error(
          "Perceptron camera {} error: {}", cam->device_name, cam->error());
        break;
      }
      if (status != sp_camera::ReadStatus::frame) continue;

      // Keep the entire sp_camera::Frame alive across detection so DMA lease stays valid.
      auto armors = rm_detector::detect_sp(*detector, frame.bgr);
      if (!armors.empty()) {
        const auto delta_angle = decider_.delta_angle(armors, cam->device_name);

        DetectionResult dr;
        dr.armors = std::move(armors);
        dr.timestamp = frame.timestamp;
        dr.delta_yaw = delta_angle[0] * (CV_PI / 180.0);
        dr.delta_pitch = delta_angle[1] * (CV_PI / 180.0);
        dr.camera = cam->device_name;
        detection_queue_.push(dr);
      }
    }
  } catch (const std::exception & e) {
    tools::logger()->error("Exception in parallel_infer ({}): {}", cam->device_name, e.what());
  }
}

}  // namespace omniperception
