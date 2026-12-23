#ifndef AUTO_AIM__PLANNER_HPP
#define AUTO_AIM__PLANNER_HPP

#include <Eigen/Dense>
#include <list>
#include <optional>
#include <utility>
#include <vector>

#include "tasks/auto_aim/target.hpp"
#include "tinympc/tiny_api.hpp"

namespace auto_aim
{
constexpr double DT = 0.01;
constexpr int HALF_HORIZON = 50;
constexpr int HORIZON = HALF_HORIZON * 2;

using Trajectory = Eigen::Matrix<double, 4, HORIZON>;  // yaw, yaw_vel, pitch, pitch_vel

struct Plan
{
  bool control;
  bool fire;
  float target_yaw;
  float target_pitch;
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
  float fire_dist = 0.0f;
  float fire_yaw_thresh = 0.0f;
  float fire_pitch_thresh = 0.0f;
};

struct FireThresholds
{
  double yaw;
  double pitch;
};

class Planner
{
public:
  Eigen::Vector4d debug_xyza;
  Planner(const std::string & config_path);

  Plan plan(Target target, double bullet_speed);
  Plan plan(std::optional<Target> target, double bullet_speed);
  FireThresholds compute_fire_thresholds(double distance, ArmorType armor_type) const;

private:
  double yaw_offset_;
  double pitch_offset_;
  double fire_thresh_;
  bool use_dynamic_fire_thresh_ = false;
  double fire_width_ratio_ = 0.0;
  double fire_height_half_ = 0.0;
  double fire_thresh_max_ = 0.0;
  double fire_dist_power_ = 1.0;
  std::vector<std::pair<double, double>> fire_thresh_table_;  // distance (m), small yaw (rad)
  double fire_pitch_scale_ = 1.0;
  double low_speed_delay_time_, high_speed_delay_time_, decision_speed_;
  double default_bullet_speed_ = 24.0;

  TinySolver * yaw_solver_;
  TinySolver * pitch_solver_;

  void setup_yaw_solver(const std::string & config_path);
  void setup_pitch_solver(const std::string & config_path);

  Eigen::Matrix<double, 2, 1> aim(const Target & target, double bullet_speed);
  Trajectory get_trajectory(
    Target & target, double yaw0, double bullet_speed, int shoot_index, double & shoot_dist);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__PLANNER_HPP