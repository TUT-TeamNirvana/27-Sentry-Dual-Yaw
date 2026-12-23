#include "planner.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace auto_aim
{
namespace
{
constexpr double kSmallArmorHalfWidth = 0.135 * 0.5;  // m, match solver.cpp SMALL_ARMOR_WIDTH
constexpr double kBigArmorHalfWidth = 0.230 * 0.5;    // m, match solver.cpp BIG_ARMOR_WIDTH

bool is_defined_scalar(const YAML::Node & node)
{
  return node && node.IsDefined() && !node.IsNull();
}
}  // namespace

Planner::Planner(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  yaw_offset_ = tools::read<double>(yaml, "yaw_offset") / 57.3;
  pitch_offset_ = tools::read<double>(yaml, "pitch_offset") / 57.3;
  fire_thresh_ = tools::read<double>(yaml, "fire_thresh");
  if (!std::isfinite(fire_thresh_) || fire_thresh_ <= 0.0) {
    throw std::invalid_argument("Planner fire_thresh must be finite and > 0");
  }

  const int dyn_count =
    (is_defined_scalar(yaml["fire_width_ratio"]) ? 1 : 0) +
    (is_defined_scalar(yaml["fire_height_half"]) ? 1 : 0) +
    (is_defined_scalar(yaml["fire_thresh_max"]) ? 1 : 0);
  const auto mode = yaml["use_dynamic_fire_thresh"];
  const auto table = yaml["fire_thresh_table"];
  const auto scale = yaml["fire_pitch_scale"];
  const bool enable_dynamic = mode.IsDefined()
    ? tools::read<bool>(yaml, "use_dynamic_fire_thresh")
    : table.IsDefined() || scale.IsDefined() || dyn_count != 0 || is_defined_scalar(yaml["fire_dist_power"]);
  if (enable_dynamic) {
    if (!is_defined_scalar(yaml["fire_thresh_max"])) {
      throw std::invalid_argument("Planner dynamic fire threshold requires fire_thresh_max");
    }
    fire_thresh_max_ = tools::read<double>(yaml, "fire_thresh_max");
    if (!std::isfinite(fire_thresh_max_) || fire_thresh_max_ < fire_thresh_ || fire_thresh_max_ > 0.5) {
      throw std::invalid_argument(
        "Planner fire_thresh_max must be finite and in [fire_thresh, 0.5] rad");
    }
    use_dynamic_fire_thresh_ = true;
  }
  if (enable_dynamic && table.IsDefined()) {
    if (!table.IsSequence() || table.size() < 2) {
      throw std::invalid_argument("Planner fire_thresh_table requires at least two points");
    }
    if (scale.IsDefined()) {
      fire_pitch_scale_ = scale.as<double>();
      if (!std::isfinite(fire_pitch_scale_) || fire_pitch_scale_ <= 0.0) {
        throw std::invalid_argument("Planner fire_pitch_scale must be finite and positive");
      }
    }
    for (const auto & point : table) {
      if (!point.IsSequence() || point.size() != 2) {
        throw std::invalid_argument("Planner fire_thresh_table expects [distance_m, yaw_rad]");
      }
      const double d = point[0].as<double>();
      const double y = point[1].as<double>();
      if (!std::isfinite(d) || d <= 0.0 ||
          (!fire_thresh_table_.empty() && d <= fire_thresh_table_.back().first)) {
        throw std::invalid_argument("Planner fire_thresh_table distances must be finite, positive and increasing");
      }
      if (!std::isfinite(y) || y < fire_thresh_ || y > fire_thresh_max_) {
        throw std::invalid_argument("Planner fire_thresh_table yaw must be finite and within configured bounds");
      }
      fire_thresh_table_.emplace_back(d, y);
    }
  } else if (enable_dynamic) {
    if (scale.IsDefined()) {
      throw std::invalid_argument("Planner fire_pitch_scale requires fire_thresh_table");
    }
    if (dyn_count != 3) {
      throw std::invalid_argument(
        "Planner dynamic fire threshold requires all three of: "
        "fire_width_ratio, fire_height_half, fire_thresh_max");
    }
    fire_width_ratio_ = tools::read<double>(yaml, "fire_width_ratio");
    fire_height_half_ = tools::read<double>(yaml, "fire_height_half");
    if (!std::isfinite(fire_width_ratio_) || fire_width_ratio_ <= 0.0 || fire_width_ratio_ > 2.0) {
      throw std::invalid_argument("Planner fire_width_ratio must be finite and in (0, 2.0]");
    }
    if (!std::isfinite(fire_height_half_) || fire_height_half_ <= 0.0 || fire_height_half_ > 0.5) {
      throw std::invalid_argument("Planner fire_height_half must be finite and in (0, 0.5] m");
    }
    if (is_defined_scalar(yaml["fire_dist_power"])) {
      fire_dist_power_ = tools::read<double>(yaml, "fire_dist_power");
      if (!std::isfinite(fire_dist_power_) || fire_dist_power_ <= 0.0 || fire_dist_power_ > 3.0) {
        throw std::invalid_argument("Planner fire_dist_power must be finite and in (0, 3.0]");
      }
    }
  }

  decision_speed_ = tools::read<double>(yaml, "decision_speed");
  high_speed_delay_time_ = tools::read<double>(yaml, "high_speed_delay_time");
  low_speed_delay_time_ = tools::read<double>(yaml, "low_speed_delay_time");
  if (yaml["default_bullet_speed"].IsDefined()) {
    default_bullet_speed_ = tools::read<double>(yaml, "default_bullet_speed");
    if (!std::isfinite(default_bullet_speed_) || default_bullet_speed_ < 10.0 ||
        default_bullet_speed_ > 25.0) {
      throw std::invalid_argument(
        "Planner default_bullet_speed must be finite and within [10.0, 25.0] m/s");
    }
  }

  setup_yaw_solver(config_path);
  setup_pitch_solver(config_path);
}

Plan Planner::plan(Target target, double bullet_speed)
{
  // 0. Check bullet speed
  if (!std::isfinite(bullet_speed) || bullet_speed < 10 || bullet_speed > 25) {
    bullet_speed = default_bullet_speed_;
  }

  // 1. Predict fly_time
  Eigen::Vector3d xyz;
  auto min_dist = 1e10;
  for (auto & xyza : target.armor_xyza_list()) {
    auto dist = xyza.head<2>().norm();
    if (dist < min_dist) {
      min_dist = dist;
      xyz = xyza.head<3>();
    }
  }
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  target.predict_state_only(bullet_traj.fly_time);

  // 2. Get trajectory
  constexpr int kShootOffset = 2;
  constexpr int kShootIndex = HALF_HORIZON + kShootOffset;
  double yaw0;
  double shoot_dist = 0.0;
  Trajectory traj;
  try {
    yaw0 = aim(target, bullet_speed)(0);
    traj = get_trajectory(target, yaw0, bullet_speed, kShootIndex, shoot_dist);
  } catch (const std::exception & e) {
    tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
    return {false};
  }

  // 3. Solve yaw
  Eigen::VectorXd x0(2);
  x0 << traj(0, 0), traj(1, 0);
  tiny_set_x0(yaw_solver_, x0);

  yaw_solver_->work->Xref = traj.block(0, 0, 2, HORIZON);
  tiny_solve(yaw_solver_);

  // 4. Solve pitch
  x0 << traj(2, 0), traj(3, 0);
  tiny_set_x0(pitch_solver_, x0);

  pitch_solver_->work->Xref = traj.block(2, 0, 2, HORIZON);
  tiny_solve(pitch_solver_);

  Plan plan;
  plan.control = true;

  plan.target_yaw = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
  plan.target_pitch = traj(2, HALF_HORIZON);

  plan.yaw = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);
  plan.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
  plan.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);

  plan.pitch = pitch_solver_->work->x(0, HALF_HORIZON);
  plan.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
  plan.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);

  const double dyaw = std::abs(traj(0, kShootIndex) - yaw_solver_->work->x(0, kShootIndex));
  const double dpitch = std::abs(traj(2, kShootIndex) - pitch_solver_->work->x(0, kShootIndex));
  plan.fire_dist = static_cast<float>(shoot_dist);
  if (!std::isfinite(dyaw) || !std::isfinite(dpitch) || !std::isfinite(shoot_dist) ||
      shoot_dist <= 1e-3) {
    plan.fire_yaw_thresh = 0.0f;
    plan.fire_pitch_thresh = 0.0f;
    plan.fire = false;
  } else if (use_dynamic_fire_thresh_) {
    const auto thresh = compute_fire_thresholds(shoot_dist, target.armor_type);
    plan.fire_yaw_thresh = static_cast<float>(thresh.yaw);
    plan.fire_pitch_thresh = static_cast<float>(thresh.pitch);
    plan.fire = (dyaw < thresh.yaw) && (dpitch < thresh.pitch);
  } else {
    plan.fire_yaw_thresh = static_cast<float>(fire_thresh_);
    plan.fire_pitch_thresh = static_cast<float>(fire_thresh_);
    plan.fire = std::hypot(dyaw, dpitch) < fire_thresh_;
  }
  return plan;
}

FireThresholds Planner::compute_fire_thresholds(double distance, ArmorType armor_type) const
{
  if (!use_dynamic_fire_thresh_) {
    return {fire_thresh_, fire_thresh_};
  }
  if (!std::isfinite(distance) || distance <= 1e-3) {
    return {0.0, 0.0};
  }
  if (!fire_thresh_table_.empty()) {
    double base = fire_thresh_table_.back().second;
    if (distance <= fire_thresh_table_.front().first) {
      base = fire_thresh_table_.front().second;
    } else if (distance < fire_thresh_table_.back().first) {
      for (size_t i = 1; i < fire_thresh_table_.size(); ++i) {
        const auto [d2, y2] = fire_thresh_table_[i];
        if (distance > d2) continue;
        const auto [d1, y1] = fire_thresh_table_[i - 1];
        const double t = (distance - d1) / (d2 - d1);
        base = distance == d2 ? y2 : std::exp((1.0 - t) * std::log(y1) + t * std::log(y2));
        break;
      }
    }
    const double yaw_scale =
      armor_type == ArmorType::big ? kBigArmorHalfWidth / kSmallArmorHalfWidth : 1.0;
    return {
      std::clamp(base * yaw_scale, fire_thresh_, fire_thresh_max_),
      std::clamp(base * fire_pitch_scale_, fire_thresh_, fire_thresh_max_)};
  }
  const double effective_dist =
    (fire_dist_power_ == 1.0) ? distance : std::pow(distance, fire_dist_power_);
  if (!std::isfinite(effective_dist) || effective_dist <= 1e-6) {
    return {0.0, 0.0};
  }
  const double half_width =
    (armor_type == ArmorType::big) ? kBigArmorHalfWidth : kSmallArmorHalfWidth;
  const double yaw_thresh = std::clamp(
    std::atan2(half_width * fire_width_ratio_, effective_dist), fire_thresh_, fire_thresh_max_);
  const double pitch_thresh =
    std::clamp(std::atan2(fire_height_half_, effective_dist), fire_thresh_, fire_thresh_max_);
  return {yaw_thresh, pitch_thresh};
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  if (!target.has_value()) return {false};

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  auto future = std::chrono::steady_clock::now() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict_state_only(future);

  return plan(*target, bullet_speed);
}

void Planner::setup_yaw_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
  auto Q_yaw = tools::read<std::vector<double>>(yaml, "Q_yaw");
  auto R_yaw = tools::read<std::vector<double>>(yaml, "R_yaw");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_yaw.data());
  Eigen::Matrix<double, 1, 1> R(R_yaw.data());
  tiny_setup(&yaw_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_yaw_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_yaw_acc);
  tiny_set_bound_constraints(yaw_solver_, x_min, x_max, u_min, u_max);

  yaw_solver_->settings->max_iter = 10;
}

void Planner::setup_pitch_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
  auto Q_pitch = tools::read<std::vector<double>>(yaml, "Q_pitch");
  auto R_pitch = tools::read<std::vector<double>>(yaml, "R_pitch");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_pitch.data());
  Eigen::Matrix<double, 1, 1> R(R_pitch.data());
  tiny_setup(&pitch_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_pitch_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_pitch_acc);
  tiny_set_bound_constraints(pitch_solver_, x_min, x_max, u_min, u_max);

  pitch_solver_->settings->max_iter = 10;
}

Eigen::Matrix<double, 2, 1> Planner::aim(const Target & target, double bullet_speed)
{
  Eigen::Vector3d xyz;
  double yaw;
  auto min_dist = 1e10;

  for (auto & xyza : target.armor_xyza_list()) {
    auto dist = xyza.head<2>().norm();
    if (dist < min_dist) {
      min_dist = dist;
      xyz = xyza.head<3>();
      yaw = xyza[3];
    }
  }
  debug_xyza = Eigen::Vector4d(xyz.x(), xyz.y(), xyz.z(), yaw);

  auto azim = std::atan2(xyz.y(), xyz.x());
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

  return {tools::limit_rad(azim + yaw_offset_), -bullet_traj.pitch - pitch_offset_};
}

Trajectory Planner::get_trajectory(
  Target & target, double yaw0, double bullet_speed, int shoot_index, double & shoot_dist)
{
  Trajectory traj;
  shoot_dist = 0.0;

  target.predict_state_only(-DT * (HALF_HORIZON + 1));
  auto yaw_pitch_last = aim(target, bullet_speed);

  target.predict_state_only(DT);  // [0] = -HALF_HORIZON * DT -> [HHALF_HORIZON] = 0
  auto yaw_pitch = aim(target, bullet_speed);
  double aim_dist = debug_xyza.head<3>().norm();

  for (int i = 0; i < HORIZON; i++) {
    target.predict_state_only(DT);
    auto yaw_pitch_next = aim(target, bullet_speed);
    const double next_aim_dist = debug_xyza.head<3>().norm();

    if (i == shoot_index) {
      shoot_dist = aim_dist;
    }

    auto yaw_vel = tools::limit_rad(yaw_pitch_next(0) - yaw_pitch_last(0)) / (2 * DT);
    auto pitch_vel = (yaw_pitch_next(1) - yaw_pitch_last(1)) / (2 * DT);

    traj.col(i) << tools::limit_rad(yaw_pitch(0) - yaw0), yaw_vel, yaw_pitch(1), pitch_vel;

    yaw_pitch_last = yaw_pitch;
    yaw_pitch = yaw_pitch_next;
    aim_dist = next_aim_dist;
  }

  return traj;
}

}  // namespace auto_aim