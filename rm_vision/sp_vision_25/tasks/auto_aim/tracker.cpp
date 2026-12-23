#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>
#include <tuple>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
double read_optional_positive_double(
  const YAML::Node & yaml, const std::string & key, double default_val)
{
  const auto node = yaml[key];
  if (!node || !node.IsDefined() || node.IsNull()) {
    return default_val;
  }
  double val = 0.0;
  try {
    val = node.as<double>();
  } catch (const std::exception & e) {
    throw std::invalid_argument("Invalid config value for '" + key + "': " + e.what());
  }
  if (!std::isfinite(val) || val <= 0.0) {
    throw std::invalid_argument("Config key '" + key + "' must be finite and > 0");
  }
  return val;
}

template <typename T>
T require_ekf_adaptive_field(const YAML::Node & node, const std::string & key)
{
  const auto child = node[key];
  if (!child || !child.IsDefined() || child.IsNull()) {
    throw std::invalid_argument("Missing required config key 'ekf_adaptive." + key + "'");
  }
  try {
    return child.as<T>();
  } catch (const std::exception & e) {
    throw std::invalid_argument(
      "Invalid config value for 'ekf_adaptive." + key + "': " + e.what());
  }
}
}  // namespace

tools::EkfAdaptiveConfig Tracker::parse_ekf_adaptive_config(const YAML::Node & yaml)
{
  tools::EkfAdaptiveConfig cfg{};
  const auto node = yaml["ekf_adaptive"];
  if (!node || !node.IsDefined() || node.IsNull()) {
    return cfg;
  }
  if (!node.IsMap()) {
    throw std::invalid_argument("Config key 'ekf_adaptive' must be a YAML map");
  }

  cfg.enable_stf_fading = require_ekf_adaptive_field<bool>(node, "enable_stf_fading");
  cfg.enable_adaptive_q = require_ekf_adaptive_field<bool>(node, "enable_adaptive_q");
  cfg.enable_angle_dynamic_r = require_ekf_adaptive_field<bool>(node, "enable_angle_dynamic_r");

  cfg.nis_adapt_thresh = require_ekf_adaptive_field<double>(node, "nis_adapt_thresh");
  cfg.gate_reject_thresh = require_ekf_adaptive_field<double>(node, "gate_reject_thresh");
  cfg.max_fading_factor = require_ekf_adaptive_field<double>(node, "max_fading_factor");
  cfg.max_consecutive_rejects = require_ekf_adaptive_field<int>(node, "max_consecutive_rejects");

  cfg.nis_enter_thresh = require_ekf_adaptive_field<double>(node, "nis_enter_thresh");
  cfg.nis_exit_thresh = require_ekf_adaptive_field<double>(node, "nis_exit_thresh");
  cfg.nis_enter_frames = require_ekf_adaptive_field<int>(node, "nis_enter_frames");
  cfg.max_q_scale = require_ekf_adaptive_field<double>(node, "max_q_scale");
  cfg.q_decay_gamma = require_ekf_adaptive_field<double>(node, "q_decay_gamma");

  cfg.angle_deadzone_deg = require_ekf_adaptive_field<double>(node, "angle_deadzone_deg");
  cfg.angle_clamp_deg = require_ekf_adaptive_field<double>(node, "angle_clamp_deg");
  cfg.angle_k_dist = require_ekf_adaptive_field<double>(node, "angle_k_dist");
  cfg.angle_k_yaw = require_ekf_adaptive_field<double>(node, "angle_k_yaw");
  cfg.max_angle_r_scale = require_ekf_adaptive_field<double>(node, "max_angle_r_scale");

  cfg.validate();
  return cfg;
}

Tracker::Tracker(const std::string & config_path, Solver & solver)
: solver_{solver},
  detect_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  pre_state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now()),
  omni_target_priority_{ArmorPriority::fifth}
{
  auto yaml = YAML::LoadFile(config_path);
  enemy_color_ = (yaml["enemy_color"].as<std::string>() == "red") ? Color::red : Color::blue;
  min_detect_count_ = yaml["min_detect_count"].as<int>();
  max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
  outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();
  normal_temp_lost_count_ = max_temp_lost_count_;

  ekf_params_.r_yaw = read_optional_positive_double(yaml, "ekf_r_yaw", ekf_params_.r_yaw);
  ekf_params_.r_pitch = read_optional_positive_double(yaml, "ekf_r_pitch", ekf_params_.r_pitch);
  ekf_params_.v1 = read_optional_positive_double(yaml, "ekf_v1", ekf_params_.v1);
  ekf_params_.v2 = read_optional_positive_double(yaml, "ekf_v2", ekf_params_.v2);
  ekf_p0_r_ = read_optional_positive_double(yaml, "ekf_p0_r", ekf_p0_r_);
  ekf_params_.adaptive = parse_ekf_adaptive_config(yaml);
  tools::logger()->info(
    "[Tracker] EKF params: r_yaw={}, r_pitch={}, v1={}, v2={}, p0_r={}, adaptive(stf={}, q={}, angle_r={})",
    ekf_params_.r_yaw, ekf_params_.r_pitch, ekf_params_.v1, ekf_params_.v2, ekf_p0_r_,
    ekf_params_.adaptive.enable_stf_fading, ekf_params_.adaptive.enable_adaptive_q,
    ekf_params_.adaptive.enable_angle_dynamic_r);

  if (yaml["camera_matrix"] && yaml["camera_matrix"].IsSequence() && yaml["camera_matrix"].size() == 9) {
    auto cm = yaml["camera_matrix"].as<std::vector<double>>();
    img_center_ = cv::Point2f(static_cast<float>(cm[2]), static_cast<float>(cm[5]));
  } else if (yaml["image_width"] && yaml["image_height"]) {
    img_center_ = cv::Point2f(
      static_cast<float>(yaml["image_width"].as<double>() / 2.0),
      static_cast<float>(yaml["image_height"].as<double>() / 2.0));
  } else {
    img_center_ = cv::Point2f(720.0f, 540.0f);
  }
}

std::string Tracker::state() const { return state_; }

std::list<Target> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > 0.1) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }
  // 过滤掉非我方装甲板
  armors.remove_if([&](const auto_aim::Armor & a) { return a.color != enemy_color_; });

  // 过滤前哨站顶部装甲板
  // armors.remove_if([this](const auto_aim::Armor & a) {
  //   return a.name == ArmorName::outpost &&
  //          solver_.oupost_reprojection_error(a, 27.5 * CV_PI / 180.0) <
  //            solver_.oupost_reprojection_error(a, -15 * CV_PI / 180.0);
  // });

  // 优先选择靠近图像中心的装甲板
  armors.sort([this](const Armor & a, const Armor & b) {
    auto distance_1 = cv::norm(a.center - img_center_);
    auto distance_2 = cv::norm(b.center - img_center_);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort(
    [](const auto_aim::Armor & a, const auto_aim::Armor & b) { return a.priority < b.priority; });

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {};
  }

  // 收敛效果检测：
  if (
    std::accumulate(
      target_.ekf().recent_nis_failures.begin(), target_.ekf().recent_nis_failures.end(), 0) >=
    (0.4 * target_.ekf().window_size)) {
    tools::logger()->debug("[Target] Bad Converge Found!");
    state_ = "lost";
    return {};
  }

  if (state_ == "lost") return {};

  std::list<Target> targets = {target_};
  return targets;
}

std::tuple<omniperception::DetectionResult, std::list<Target>> Tracker::track(
  const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
  std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  omniperception::DetectionResult switch_target{std::list<Armor>(), t, 0, 0};
  omniperception::DetectionResult temp_target{std::list<Armor>(), t, 0, 0};
  if (!detection_queue.empty()) {
    temp_target = detection_queue.front();
  }

  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > 0.1) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }

  // 优先选择靠近图像中心的装甲板
  armors.sort([this](const Armor & a, const Armor & b) {
    auto distance_1 = cv::norm(a.center - img_center_);
    auto distance_2 = cv::norm(b.center - img_center_);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort([](const Armor & a, const Armor & b) { return a.priority < b.priority; });

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  // 此时主相机画面中出现了优先级更高的装甲板，切换目标
  else if (state_ == "tracking" && !armors.empty() && armors.front().priority < target_.priority) {
    found = set_target(armors, t);
    tools::logger()->debug("auto_aim switch target to {}", ARMOR_NAMES[armors.front().name]);
  }

  // 此时全向感知相机画面中出现了优先级更高的装甲板，切换目标
  else if (
    state_ == "tracking" && !temp_target.armors.empty() &&
    temp_target.armors.front().priority < target_.priority && target_.convergened()) {
    state_ = "switching";
    switch_target = omniperception::DetectionResult{
      temp_target.armors, t, temp_target.delta_yaw, temp_target.delta_pitch};
    omni_target_priority_ = temp_target.armors.front().priority;
    found = false;
    tools::logger()->debug("omniperception find higher priority target");
  }

  else if (state_ == "switching") {
    found = !armors.empty() && armors.front().priority == omni_target_priority_;
  }

  else if (state_ == "detecting" && pre_state_ == "switching") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  pre_state_ = state_;
  // 更新状态机
  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {switch_target, {}};  // 返回switch_target和空的targets
  }

  if (state_ == "lost") return {switch_target, {}};  // 返回switch_target和空的targets

  std::list<Target> targets = {target_};
  return {switch_target, targets};
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;

    state_ = "detecting";
    detect_count_ = 1;
  }

  else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      if (detect_count_ >= min_detect_count_) state_ = "tracking";
    } else {
      detect_count_ = 0;
      state_ = "lost";
    }
  }

  else if (state_ == "tracking") {
    if (found) return;

    temp_lost_count_ = 1;
    state_ = "temp_lost";
  }

  else if (state_ == "switching") {
    if (found) {
      state_ = "detecting";
    } else {
      temp_lost_count_++;
      if (temp_lost_count_ > 200) state_ = "lost";
    }
  }

  else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
    } else {
      temp_lost_count_++;
      if (target_.name == ArmorName::outpost)
        //前哨站的temp_lost_count需要设置的大一些
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      else
        max_temp_lost_count_ = normal_temp_lost_count_;

      if (temp_lost_count_ > max_temp_lost_count_) state_ = "lost";
    }
  }
}

bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) return false;

  auto & armor = armors.front();
  solver_.solve(armor);

  // 根据兵种优化初始化参数
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);

  if (is_balance) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, ekf_p0_r_, 1, 1}};
    target_ = Target(armor, t, 0.2, 2, P0_dig, ekf_params_);
  }

  else if (armor.name == ArmorName::outpost) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0, 0}};
    target_ = Target(armor, t, 0.2765, 3, P0_dig, ekf_params_);
  }

  else if (armor.name == ArmorName::base) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0}};
    target_ = Target(armor, t, 0.3205, 3, P0_dig, ekf_params_);
  }

  else {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, ekf_p0_r_, 1, 1}};
    target_ = Target(armor, t, 0.2, 4, P0_dig, ekf_params_);
  }

  return true;
}

bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  target_.predict(t);

  int found_count = 0;
  double min_x = 1e10;  // 画面最左侧
  for (const auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;
    found_count++;
    min_x = armor.center.x < min_x ? armor.center.x : min_x;
  }

  if (found_count == 0) return false;

  for (auto & armor : armors) {
    if (
      armor.name != target_.name || armor.type != target_.armor_type
      //  || armor.center.x != min_x
    )
      continue;

    solver_.solve(armor);

    target_.update(armor);
  }

  return true;
}

}  // namespace auto_aim