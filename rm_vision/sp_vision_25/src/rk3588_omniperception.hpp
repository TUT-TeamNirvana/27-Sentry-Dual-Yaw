#ifndef SRC__RK3588_OMNIPERCEPTION_HPP
#define SRC__RK3588_OMNIPERCEPTION_HPP

#include <chrono>
#include <list>
#include <memory>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "io/command.hpp"
#include "io/usbcamera/usbcamera.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/omniperception/decider.hpp"
#include "tasks/omniperception/detection.hpp"
#include "tasks/omniperception/perceptron.hpp"
#include "tasks/omniperception/search_holder.hpp"

namespace sp_rk3588
{
// Independent 4-camera omniperception auto-aim module:
// owns Decider + USBCameraGroup + Perceptron.
// Has zero configuration or hardware dependency on main industrial camera/Solver/Tracker/Planner.
class OmniAutoAimModule
{
public:
  static std::vector<std::string> validate_config(
    const YAML::Node & yaml, const std::string & config_path);

  OmniAutoAimModule(const std::string & config_path, bool init_hardware);

  void filter_and_prioritize(std::list<auto_aim::Armor> & armors);
  std::vector<omniperception::DetectionResult> poll_sorted();
  io::Command decide_search(
    const std::vector<omniperception::DetectionResult> & dq, double current_gimbal_yaw,
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now());
  io::Command update_switching(
    const omniperception::DetectionResult & switch_target, double current_gimbal_yaw,
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now());
  io::Command decide_search_relative(
    const std::vector<omniperception::DetectionResult> & dq,
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now());
  io::Command update_switching_relative(
    const omniperception::DetectionResult & switch_target,
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now());
  void clear_search_hold() noexcept;

  int poll_interval_ms() const { return poll_interval_ms_; }

private:
  omniperception::Decider decider_;
  omniperception::SearchTargetHolder search_holder_;
  int poll_interval_ms_;
  // Keep usb_cameras_ before perceptron_ so perceptron_ joins worker threads before cameras stop.
  std::unique_ptr<io::USBCameraGroup> usb_cameras_;
  std::unique_ptr<omniperception::Perceptron> perceptron_;
};

}  // namespace sp_rk3588

#endif  // SRC__RK3588_OMNIPERCEPTION_HPP
