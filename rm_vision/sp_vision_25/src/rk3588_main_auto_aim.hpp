#ifndef SRC__RK3588_MAIN_AUTO_AIM_HPP
#define SRC__RK3588_MAIN_AUTO_AIM_HPP

#include <chrono>
#include <list>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <yaml-cpp/yaml.h>

#include "io/camera.hpp"
#include "io/command.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/rm_detector/detector.hpp"

namespace sp_rk3588
{
// Independent main-camera auto-aim module:
// owns industrial camera + detector + PnP solver + EKF tracker + planner/aimer/shooter.
// Has zero configuration or hardware dependency on omniperception/USB cameras.
class MainAutoAimModule
{
public:
  static void validate_config(
    const YAML::Node & yaml, const std::string & config_path, const std::string & comm_type);

  MainAutoAimModule(
    const std::string & config_path, const std::string & comm_type, bool init_hardware);

  void read_frame(cv::Mat & img, std::chrono::steady_clock::time_point & t);
  Eigen::Vector3d set_gimbal_pose(const Eigen::Quaterniond & q);

  std::list<auto_aim::Armor> detect(const cv::Mat & img);

  std::list<auto_aim::Target> track_standalone(
    std::list<auto_aim::Armor> & armors, std::chrono::steady_clock::time_point t);

  std::tuple<omniperception::DetectionResult, std::list<auto_aim::Target>> track_with_omni(
    const std::vector<omniperception::DetectionResult> & dq, std::list<auto_aim::Armor> & armors,
    std::chrono::steady_clock::time_point t);

  std::string tracker_state() const;

  auto_aim::Plan plan(const std::optional<auto_aim::Target> & target, double bullet_speed);

  io::Command aim(
    const std::list<auto_aim::Target> & targets, std::chrono::steady_clock::time_point t,
    double bullet_speed);

  bool shoot(
    const io::Command & command, const std::list<auto_aim::Target> & targets,
    const Eigen::Vector3d & gimbal_pos);

  bool has_planner() const { return static_cast<bool>(planner_); }
  bool has_aimer_shooter() const { return static_cast<bool>(aimer_) && static_cast<bool>(shooter_); }

private:
  rm_detector::Detector detector_;
  auto_aim::Solver solver_;
  auto_aim::Tracker tracker_;
  std::unique_ptr<auto_aim::Planner> planner_;
  std::unique_ptr<auto_aim::Aimer> aimer_;
  std::unique_ptr<auto_aim::Shooter> shooter_;
  std::unique_ptr<io::Camera> camera_;
};

}  // namespace sp_rk3588

#endif  // SRC__RK3588_MAIN_AUTO_AIM_HPP
