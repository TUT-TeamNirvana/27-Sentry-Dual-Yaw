#include "rk3588_main_auto_aim.hpp"

#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <tuple>

#include "tasks/rm_detector/config.hpp"
#include "tasks/rm_detector/sp_adapter.hpp"
#include "tools/math_tools.hpp"

namespace sp_rk3588
{
namespace
{
namespace fs = std::filesystem;

void require_node(const YAML::Node & node, const std::string & name)
{
  if (!node || !node.IsDefined() || node.IsNull()) {
    throw std::invalid_argument("MainAutoAim missing required config key: " + name);
  }
}

template <typename T>
T require_scalar(const YAML::Node & root, const std::string & name)
{
  require_node(root[name], name);
  try {
    return root[name].as<T>();
  } catch (const std::exception & e) {
    throw std::invalid_argument("MainAutoAim invalid config value for '" + name + "': " + e.what());
  }
}

std::string require_nonempty_string(const YAML::Node & root, const std::string & name)
{
  const auto v = require_scalar<std::string>(root, name);
  if (v.empty()) {
    throw std::invalid_argument("MainAutoAim config key '" + name + "' must not be empty");
  }
  return v;
}

void require_seq_size(const YAML::Node & root, const std::string & name, size_t expected_size)
{
  require_node(root[name], name);
  if (!root[name].IsSequence() || root[name].size() != expected_size) {
    throw std::invalid_argument(
      "MainAutoAim config key '" + name + "' must be a sequence of length " +
      std::to_string(expected_size));
  }
  (void)root[name].as<std::vector<double>>();
}
}  // namespace

void MainAutoAimModule::validate_config(
  const YAML::Node & yaml, const std::string & config_path, const std::string & comm_type)
{
  const auto camera_name = require_nonempty_string(yaml, "camera_name");
  const double exposure_ms = require_scalar<double>(yaml, "exposure_ms");
  if (!std::isfinite(exposure_ms) || exposure_ms <= 0.0) {
    throw std::invalid_argument("MainAutoAim config 'exposure_ms' must be > 0");
  }
  if (camera_name == "mindvision") {
    (void)require_nonempty_string(yaml, "serial");
    if (require_scalar<double>(yaml, "gamma") <= 0.0) {
      throw std::invalid_argument("MindVision 'gamma' must be > 0");
    }
    if (require_scalar<int>(yaml, "frame_speed") < 0) {
      throw std::invalid_argument("MindVision 'frame_speed' must be >= 0");
    }
    if (require_scalar<int>(yaml, "grab_timeout_ms") <= 0) {
      throw std::invalid_argument("MindVision 'grab_timeout_ms' must be > 0");
    }
  } else if (camera_name == "daheng") {
    (void)require_nonempty_string(yaml, "serial");
    const double gain = require_scalar<double>(yaml, "gain");
    if (!std::isfinite(gain) || gain < 0.0) {
      throw std::invalid_argument("Daheng 'gain' must be >= 0");
    }
    if (require_scalar<int>(yaml, "grab_timeout_ms") <= 0) {
      throw std::invalid_argument("Daheng 'grab_timeout_ms' must be > 0");
    }
    if (yaml["max_fps"]) {
      const double max_fps = require_scalar<double>(yaml, "max_fps");
      if (!std::isfinite(max_fps) || max_fps < 0.0) {
        throw std::invalid_argument("Daheng 'max_fps' must be >= 0");
      }
    }
    if (yaml["buffer_count"]) {
      const int buffer_count = require_scalar<int>(yaml, "buffer_count");
      if (buffer_count < 2 || buffer_count > 64) {
        throw std::invalid_argument("Daheng 'buffer_count' must be in [2, 64]");
      }
    }
  } else if (camera_name == "hikrobot") {
    (void)require_scalar<double>(yaml, "gain");
    (void)require_nonempty_string(yaml, "vid_pid");
  } else {
    throw std::invalid_argument(
      "MainAutoAim unknown camera_name '" + camera_name + "' (expected mindvision/daheng/hikrobot)");
  }

  require_seq_size(yaml, "R_gimbal2imubody", 9);
  require_seq_size(yaml, "R_camera2gimbal", 9);
  require_seq_size(yaml, "t_camera2gimbal", 3);
  require_seq_size(yaml, "camera_matrix", 9);
  require_seq_size(yaml, "distort_coeffs", 5);

  if (require_scalar<int>(yaml, "min_detect_count") <= 0) {
    throw std::invalid_argument("MainAutoAim 'min_detect_count' must be > 0");
  }
  if (require_scalar<int>(yaml, "max_temp_lost_count") < 0 ||
      require_scalar<int>(yaml, "outpost_max_temp_lost_count") < 0) {
    throw std::invalid_argument("MainAutoAim lost counts must be >= 0");
  }
  for (const char * key : {"ekf_r_yaw", "ekf_r_pitch", "ekf_v1", "ekf_v2", "ekf_p0_r"}) {
    if (yaml[key] && yaml[key].IsDefined() && !yaml[key].IsNull()) {
      const double v = require_scalar<double>(yaml, key);
      if (!std::isfinite(v) || v <= 0.0) {
        throw std::invalid_argument(std::string("MainAutoAim '") + key + "' must be finite and > 0");
      }
    }
  }
  (void)auto_aim::Tracker::parse_ekf_adaptive_config(yaml);

  const auto det_cfg = rm_detector::load_config(config_path, "main_rm_detector");
  if (!fs::is_regular_file(det_cfg.model_path)) {
    throw std::runtime_error("rm_detector model_path not found: " + det_cfg.model_path);
  }
  if (!fs::is_regular_file(det_cfg.label_path)) {
    throw std::runtime_error("rm_detector label_path not found: " + det_cfg.label_path);
  }

  (void)require_scalar<double>(yaml, "yaw_offset");
  (void)require_scalar<double>(yaml, "pitch_offset");
  (void)require_scalar<double>(yaml, "decision_speed");
  (void)require_scalar<double>(yaml, "high_speed_delay_time");
  (void)require_scalar<double>(yaml, "low_speed_delay_time");

  if (comm_type == "gimbal") {
    (void)require_scalar<double>(yaml, "fire_thresh");
    (void)require_scalar<double>(yaml, "max_yaw_acc");
    (void)require_scalar<double>(yaml, "max_pitch_acc");
    require_seq_size(yaml, "Q_yaw", 2);
    require_seq_size(yaml, "R_yaw", 1);
    require_seq_size(yaml, "Q_pitch", 2);
    require_seq_size(yaml, "R_pitch", 1);
  } else {
    (void)require_scalar<double>(yaml, "comming_angle");
    (void)require_scalar<double>(yaml, "leaving_angle");
    (void)require_scalar<double>(yaml, "first_tolerance");
    (void)require_scalar<double>(yaml, "second_tolerance");
    (void)require_scalar<double>(yaml, "judge_distance");
    (void)require_scalar<bool>(yaml, "auto_fire");
  }
}

MainAutoAimModule::MainAutoAimModule(
  const std::string & config_path, const std::string & comm_type, bool init_hardware)
: detector_(rm_detector::load_config(config_path, "main_rm_detector")),
  solver_(config_path),
  tracker_(config_path, solver_)
{
  if (comm_type == "gimbal") {
    planner_ = std::make_unique<auto_aim::Planner>(config_path);
  } else if (comm_type == "cboard") {
    aimer_ = std::make_unique<auto_aim::Aimer>(config_path);
    shooter_ = std::make_unique<auto_aim::Shooter>(config_path);
  } else {
    throw std::invalid_argument("MainAutoAim unsupported comm_type: " + comm_type);
  }

  if (init_hardware) {
    camera_ = std::make_unique<io::Camera>(config_path);
  }
}

void MainAutoAimModule::read_frame(cv::Mat & img, std::chrono::steady_clock::time_point & t)
{
  if (!camera_) {
    throw std::logic_error("MainAutoAimModule::read_frame called without initialized camera");
  }
  camera_->read(img, t);
  if (img.empty()) {
    throw std::runtime_error("Main industrial camera returned an empty frame");
  }
}

Eigen::Vector3d MainAutoAimModule::set_gimbal_pose(const Eigen::Quaterniond & q)
{
  solver_.set_R_gimbal2world(q);
  return tools::eulers(solver_.R_gimbal2world(), 2, 1, 0);
}

std::list<auto_aim::Armor> MainAutoAimModule::detect(const cv::Mat & img)
{
  return rm_detector::detect_sp(detector_, img);
}

std::list<auto_aim::Target> MainAutoAimModule::track_standalone(
  std::list<auto_aim::Armor> & armors, std::chrono::steady_clock::time_point t)
{
  return tracker_.track(armors, t);
}

std::tuple<omniperception::DetectionResult, std::list<auto_aim::Target>>
MainAutoAimModule::track_with_omni(
  const std::vector<omniperception::DetectionResult> & dq, std::list<auto_aim::Armor> & armors,
  std::chrono::steady_clock::time_point t)
{
  return tracker_.track(dq, armors, t);
}

std::string MainAutoAimModule::tracker_state() const { return tracker_.state(); }

auto_aim::Plan MainAutoAimModule::plan(
  const std::optional<auto_aim::Target> & target, double bullet_speed)
{
  if (!planner_) {
    throw std::logic_error("MainAutoAimModule::plan called without Planner");
  }
  return planner_->plan(target, bullet_speed);
}

io::Command MainAutoAimModule::aim(
  const std::list<auto_aim::Target> & targets, std::chrono::steady_clock::time_point t,
  double bullet_speed)
{
  if (!aimer_) {
    throw std::logic_error("MainAutoAimModule::aim called without Aimer");
  }
  return aimer_->aim(targets, t, bullet_speed);
}

bool MainAutoAimModule::shoot(
  const io::Command & command, const std::list<auto_aim::Target> & targets,
  const Eigen::Vector3d & gimbal_pos)
{
  if (!shooter_ || !aimer_) {
    throw std::logic_error("MainAutoAimModule::shoot called without Aimer/Shooter");
  }
  return shooter_->shoot(command, *aimer_, targets, gimbal_pos);
}

}  // namespace sp_rk3588
