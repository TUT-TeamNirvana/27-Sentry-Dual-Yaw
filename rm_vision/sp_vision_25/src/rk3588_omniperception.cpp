#include "rk3588_omniperception.hpp"

#include <cmath>
#include <filesystem>
#include <set>
#include <stdexcept>

#include "tasks/rm_detector/config.hpp"
#include "tools/math_tools.hpp"

namespace sp_rk3588
{
namespace
{
namespace fs = std::filesystem;

void require_node(const YAML::Node & node, const std::string & name)
{
  if (!node || !node.IsDefined() || node.IsNull()) {
    throw std::invalid_argument("Omniperception missing required config key: " + name);
  }
}

template <typename T>
T require_scalar(const YAML::Node & root, const std::string & name)
{
  require_node(root[name], name);
  try {
    return root[name].as<T>();
  } catch (const std::exception & e) {
    throw std::invalid_argument(
      "Omniperception invalid config value for '" + name + "': " + e.what());
  }
}

std::string require_nonempty_string(const YAML::Node & root, const std::string & name)
{
  const auto v = require_scalar<std::string>(root, name);
  if (v.empty()) {
    throw std::invalid_argument("Omniperception config key '" + name + "' must not be empty");
  }
  return v;
}

std::vector<std::string> parse_camera_keys(const YAML::Node & yaml)
{
  std::vector<std::string> keys = {"video0", "video2", "video4", "video6"};
  if (const auto omni = yaml["omniperception"]) {
    if (omni["camera_keys"]) {
      keys = omni["camera_keys"].as<std::vector<std::string>>();
      if (keys.size() != 4) {
        throw std::invalid_argument("omniperception.camera_keys must have 4 entries");
      }
      for (const auto & k : keys) {
        if (k.empty()) {
          throw std::invalid_argument("omniperception.camera_keys entries must not be empty");
        }
      }
    }
  }
  return keys;
}

int parse_poll_interval_ms(const YAML::Node & yaml)
{
  int interval = 10;
  if (const auto omni = yaml["omniperception"]) {
    if (omni["poll_interval_ms"]) {
      interval = omni["poll_interval_ms"].as<int>();
      if (interval <= 0) {
        throw std::invalid_argument("omniperception.poll_interval_ms must be > 0");
      }
    }
  }
  return interval;
}

omniperception::SearchHoldConfig parse_search_hold_config(const YAML::Node & yaml)
{
  omniperception::SearchHoldConfig cfg;
  if (const auto omni = yaml["omniperception"]) {
    if (omni["search_hold_time"]) {
      cfg.hold_time_s = omni["search_hold_time"].as<double>();
    }
    if (omni["switch_hold_time"]) {
      cfg.switch_hold_time_s = omni["switch_hold_time"].as<double>();
    }
    if (omni["search_max_age"]) {
      cfg.max_age_s = omni["search_max_age"].as<double>();
    }
    if (omni["search_refresh_angle_deg"]) {
      const double deg = omni["search_refresh_angle_deg"].as<double>();
      cfg.refresh_angle_rad = deg * omniperception::kSearchPi / 180.0;
    }
  }
  return cfg;
}
}  // namespace

std::vector<std::string> OmniAutoAimModule::validate_config(
  const YAML::Node & yaml, const std::string & config_path)
{
  const int mode = require_scalar<int>(yaml, "mode");
  if (mode != 1 && mode != 2) {
    throw std::invalid_argument("Decider 'mode' must be 1 or 2");
  }

  const auto det_cfg = rm_detector::load_config(config_path, "omni_rm_detector");
  if (!fs::is_regular_file(det_cfg.model_path)) {
    throw std::runtime_error("rm_detector model_path not found: " + det_cfg.model_path);
  }
  if (!fs::is_regular_file(det_cfg.label_path)) {
    throw std::runtime_error("rm_detector label_path not found: " + det_cfg.label_path);
  }

  if (const auto omni = yaml["omniperception"]) {
    if (omni["opencv_num_threads"] && omni["opencv_num_threads"].as<int>() < 0) {
      throw std::invalid_argument("omniperception.opencv_num_threads must be >= 0");
    }
    if (omni["queue_size"] && omni["queue_size"].as<long long>() < 1) {
      throw std::invalid_argument("omniperception.queue_size must be >= 1");
    }
    if (omni["read_timeout_ms"] && omni["read_timeout_ms"].as<int>() <= 0) {
      throw std::invalid_argument("omniperception.read_timeout_ms must be > 0");
    }
    if (omni["cpu_cores"]) {
      const auto cores = omni["cpu_cores"].as<std::vector<int>>();
      if (!cores.empty()) {
        if (cores.size() != 4) {
          throw std::invalid_argument("omniperception.cpu_cores must have 4 entries");
        }
        for (int core : cores) {
          if (core < 0) {
            throw std::invalid_argument("omniperception.cpu_cores entries must be >= 0");
          }
        }
      }
    }
  }
  (void)parse_poll_interval_ms(yaml);
  (void)omniperception::SearchTargetHolder(parse_search_hold_config(yaml));
  (void)omniperception::Decider(config_path);

  const auto keys = parse_camera_keys(yaml);
  const YAML::Node usb_cams = yaml["usb_cameras"];
  if (!usb_cams || !usb_cams.IsMap()) {
    throw std::invalid_argument("Config 'usb_cameras' mapping is required for omniperception");
  }
  std::set<std::string> seen_roles;
  std::set<std::string> seen_serials;
  std::set<std::string> seen_ports;
  for (const auto & key : keys) {
    const YAML::Node cam_node = usb_cams[key];
    if (!cam_node || !cam_node.IsMap()) {
      throw std::invalid_argument("Missing usb_cameras entry: " + key);
    }
    const auto role = require_nonempty_string(cam_node, "role");
    if (role.rfind("REPLACE", 0) == 0) {
      throw std::invalid_argument("usb_cameras." + key + ".role still contains placeholder: " + role);
    }
    if (!seen_roles.insert(role).second) {
      throw std::invalid_argument(
        "Duplicate usb_cameras role '" + role + "' across omniperception.camera_keys");
    }
    const std::string capture_backend =
      cam_node["capture_backend"] ? cam_node["capture_backend"].as<std::string>("") : "";
    const std::string serial =
      cam_node["serial"] ? cam_node["serial"].as<std::string>("") : "";
    const std::string usb_port =
      cam_node["usb_port"] ? cam_node["usb_port"].as<std::string>("") : "";
    if (capture_backend == "libuvc" && serial.empty() && usb_port.empty()) {
      throw std::invalid_argument(
        "usb_cameras." + key + " requires 'serial' or 'usb_port' for libuvc capture");
    }
    if (!serial.empty() && !seen_serials.insert(serial).second) {
      throw std::invalid_argument(
        "Duplicate usb_cameras serial '" + serial + "' across omniperception.camera_keys");
    }
    if (!usb_port.empty() && !seen_ports.insert(usb_port).second) {
      throw std::invalid_argument(
        "Duplicate usb_cameras usb_port '" + usb_port + "' across omniperception.camera_keys");
    }
    if (cam_node["max_decode_fps"]) {
      const double max_decode_fps = cam_node["max_decode_fps"].as<double>();
      if (!std::isfinite(max_decode_fps) || max_decode_fps < 0.0) {
        throw std::invalid_argument(
          "usb_cameras." + key + ".max_decode_fps must be finite and >= 0");
      }
    }
  }

  return keys;
}

OmniAutoAimModule::OmniAutoAimModule(const std::string & config_path, bool init_hardware)
: decider_(config_path),
  search_holder_(parse_search_hold_config(YAML::LoadFile(config_path))),
  poll_interval_ms_(10)
{
  const YAML::Node yaml = YAML::LoadFile(config_path);
  poll_interval_ms_ = parse_poll_interval_ms(yaml);
  const auto keys = parse_camera_keys(yaml);

  if (init_hardware) {
    usb_cameras_ = std::make_unique<io::USBCameraGroup>(keys, config_path);
    perceptron_ = std::make_unique<omniperception::Perceptron>(
      &usb_cameras_->at(0), &usb_cameras_->at(1), &usb_cameras_->at(2), &usb_cameras_->at(3),
      config_path);
  }
}

void OmniAutoAimModule::filter_and_prioritize(std::list<auto_aim::Armor> & armors)
{
  decider_.armor_filter(armors);
  decider_.set_priority(armors);
}

std::vector<omniperception::DetectionResult> OmniAutoAimModule::poll_sorted()
{
  if (!perceptron_) {
    throw std::logic_error("OmniAutoAimModule::poll_sorted called without initialized Perceptron");
  }
  auto dq = perceptron_->get_detection_queue();
  decider_.sort(dq);
  return dq;
}

io::Command OmniAutoAimModule::decide_search(
  const std::vector<omniperception::DetectionResult> & dq, double current_gimbal_yaw,
  std::chrono::steady_clock::time_point now)
{
  return search_holder_.update_lost(dq, current_gimbal_yaw, now);
}

io::Command OmniAutoAimModule::update_switching(
  const omniperception::DetectionResult & switch_target, double current_gimbal_yaw,
  std::chrono::steady_clock::time_point now)
{
  return search_holder_.latch_switch(switch_target, current_gimbal_yaw, now);
}

io::Command OmniAutoAimModule::decide_search_relative(
  const std::vector<omniperception::DetectionResult> & dq,
  std::chrono::steady_clock::time_point now)
{
  return search_holder_.update_lost_relative(dq, now);
}

io::Command OmniAutoAimModule::update_switching_relative(
  const omniperception::DetectionResult & switch_target,
  std::chrono::steady_clock::time_point now)
{
  return search_holder_.latch_switch_relative(switch_target, now);
}

void OmniAutoAimModule::clear_search_hold() noexcept { search_holder_.clear(); }

}  // namespace sp_rk3588
