#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tools/extended_kalman_filter.hpp"
#include "tools/math_tools.hpp"

#define REQUIRE(cond)                                                                      \
  do {                                                                                     \
    if (!(cond)) {                                                                         \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " (" << #cond << ")\n";    \
      return 1;                                                                            \
    }                                                                                      \
  } while (0)

namespace
{
using Clock = std::chrono::steady_clock;

template <typename Fn>
bool throws_invalid_arg(Fn && fn)
{
  try {
    fn();
  } catch (const std::invalid_argument &) {
    return true;
  }
  return false;
}

auto_aim::Armor make_armor(
  const Eigen::Vector3d & xyz_world, double armor_yaw_world,
  auto_aim::ArmorName name = auto_aim::ArmorName::three)
{
  const std::vector<cv::Point2f> keypoints{
    {0.0f, 0.0f}, {20.0f, 0.0f}, {20.0f, 10.0f}, {0.0f, 10.0f}};
  auto_aim::Armor armor(0, 0.99f, cv::Rect(0, 0, 20, 10), keypoints);
  armor.name = name;
  armor.type = auto_aim::ArmorType::small;
  armor.priority = auto_aim::ArmorPriority::third;
  armor.xyz_in_world = xyz_world;
  armor.xyz_in_gimbal = xyz_world;
  armor.ypd_in_world = tools::xyz2ypd(xyz_world);
  armor.ypr_in_world = Eigen::Vector3d(tools::limit_rad(armor_yaw_world), 0.0, 0.0);
  armor.ypr_in_gimbal = armor.ypr_in_world;
  return armor;
}

Eigen::VectorXd default_p0_dig()
{
  return Eigen::VectorXd{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
}

auto_aim::TargetEkfParams load_rk3588_adaptive_params()
{
  const auto yaml = YAML::LoadFile("configs/rk3588_sentry.yaml");
  auto_aim::TargetEkfParams params{};
  if (yaml["ekf_r_yaw"]) params.r_yaw = yaml["ekf_r_yaw"].as<double>();
  if (yaml["ekf_r_pitch"]) params.r_pitch = yaml["ekf_r_pitch"].as<double>();
  if (yaml["ekf_v1"]) params.v1 = yaml["ekf_v1"].as<double>();
  if (yaml["ekf_v2"]) params.v2 = yaml["ekf_v2"].as<double>();
  params.adaptive = auto_aim::Tracker::parse_ekf_adaptive_config(yaml);
  return params;
}

struct VisibleArmorObs
{
  Eigen::Vector3d xyz;
  double yaw;
  double delta_angle;
  int id;
};

VisibleArmorObs select_visible_armor(
  const Eigen::Vector3d & center, double center_angle, double radius, int armor_num)
{
  VisibleArmorObs best{};
  double best_abs_delta = 1e9;
  for (int id = 0; id < armor_num; ++id) {
    const double a = tools::limit_rad(center_angle + id * 2.0 * CV_PI / armor_num);
    const Eigen::Vector3d xyz(
      center.x() - radius * std::cos(a), center.y() - radius * std::sin(a), center.z());
    const double center_yaw = std::atan2(xyz.y(), xyz.x());
    const double delta = tools::limit_rad(a - center_yaw);
    if (std::abs(delta) < best_abs_delta) {
      best_abs_delta = std::abs(delta);
      best = {xyz, a, delta, id};
    }
  }
  return best;
}

struct BrakeMetrics
{
  double brake_settle_ms = 1e9;
  double brake_rmse = 0.0;
  double reverse_settle_ms = 1e9;
  double reverse_rmse = 0.0;
  double max_r_err = 0.0;
  double brake_r_drift = 0.0;
  double max_lambda = 1.0;
  double max_q_scale = 1.0;
  bool ever_diverged = false;
};

BrakeMetrics run_brake_and_reverse_sim(
  double dt, const auto_aim::TargetEkfParams & params,
  std::vector<std::tuple<double, double, double, double, double, double>> * trace = nullptr)
{
  const double radius = 0.25;
  Eigen::Vector3d center(3.0, -1.0, 0.0);
  double center_angle = 0.0;

  const auto t0 = Clock::now();
  const auto init_obs = select_visible_armor(center, center_angle, radius, 4);
  // Start with a realistic converged radius prior (P0_r = 0.01) so pure-translation
  // tests isolate translational braking/reversal without cold-start unobservable r drift.
  Eigen::VectorXd p0 = default_p0_dig();
  p0[8] = 0.01;
  auto_aim::Target target(make_armor(init_obs.xyz, init_obs.yaw), t0, radius, 4, p0, params);

  const double t_warmup = 1.0;
  const double t_brake_end = 2.0;
  const double t_total = 3.0;
  const int steps = static_cast<int>(std::round(t_total / dt));

  BrakeMetrics m{};
  double brake_sq_sum = 0.0;
  int brake_count = 0;
  double rev_sq_sum = 0.0;
  int rev_count = 0;
  double r_at_warmup = radius;

  for (int i = 1; i <= steps; ++i) {
    const double t = i * dt;
    double true_vy = 0.0;
    if (t <= t_warmup) {
      true_vy = 3.0;
    } else if (t <= t_brake_end) {
      true_vy = 0.0;
    } else {
      true_vy = -2.5;
    }
    center.y() += true_vy * dt;

    target.predict(dt);
    const auto obs = select_visible_armor(center, center_angle, radius, 4);
    target.update(make_armor(obs.xyz, obs.yaw));

    const auto x = target.ekf_x();
    const auto & dbg = target.ekf().debug_info();
    const double vy_est = x[3];
    if (t <= t_warmup) {
      r_at_warmup = x[8];
    } else {
      m.max_r_err = std::max(m.max_r_err, std::abs(x[8] - radius));
      m.brake_r_drift = std::max(m.brake_r_drift, std::abs(x[8] - r_at_warmup));
      m.max_lambda = std::max(m.max_lambda, dbg.fading_factor);
      m.max_q_scale = std::max(m.max_q_scale, dbg.q_scale);
      if (target.diverged()) m.ever_diverged = true;
    }

    if (trace) {
      trace->emplace_back(t, true_vy, vy_est, dbg.nis, dbg.fading_factor, dbg.q_scale);
    }

    if (t > t_warmup && t <= t_brake_end) {
      const double err = vy_est - 0.0;
      brake_sq_sum += err * err;
      brake_count++;
      if (m.brake_settle_ms >= 1e8 && std::abs(err) < 0.25) {
        m.brake_settle_ms = (t - t_warmup) * 1000.0;
      }
    } else if (t > t_brake_end) {
      const double err = vy_est - (-2.5);
      rev_sq_sum += err * err;
      rev_count++;
      if (m.reverse_settle_ms >= 1e8 && std::abs(err) < 0.25) {
        m.reverse_settle_ms = (t - t_brake_end) * 1000.0;
      }
    }
  }

  m.brake_rmse = std::sqrt(brake_sq_sum / std::max(1, brake_count));
  m.reverse_rmse = std::sqrt(rev_sq_sum / std::max(1, rev_count));
  return m;
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string csv_path;
  for (int i = 1; i + 1 < argc; ++i) {
    if (std::string(argv[i]) == "--csv") {
      csv_path = argv[i + 1];
    }
  }

  const auto adaptive_params = load_rk3588_adaptive_params();
  auto_aim::TargetEkfParams legacy_params = adaptive_params;
  legacy_params.adaptive = tools::EkfAdaptiveConfig{};  // all switches false

  // =========================================================================
  // 1. Legacy 100% equivalence regression when all 3 switches are false
  // =========================================================================
  {
    auto_aim::TargetEkfParams explicit_off = adaptive_params;
    explicit_off.adaptive.enable_stf_fading = false;
    explicit_off.adaptive.enable_adaptive_q = false;
    explicit_off.adaptive.enable_angle_dynamic_r = false;

    const double radius = 0.25;
    Eigen::Vector3d center(3.2, -0.8, 0.1);
    double angle = 0.2;
    const auto t0 = Clock::now();
    const auto init_obs = select_visible_armor(center, angle, radius, 4);

    auto_aim::Target t_default(
      make_armor(init_obs.xyz, init_obs.yaw), t0, radius, 4, default_p0_dig(), legacy_params);
    auto_aim::Target t_off(
      make_armor(init_obs.xyz, init_obs.yaw), t0, radius, 4, default_p0_dig(), explicit_off);

    double max_x_diff = 0.0;
    double max_p_diff = 0.0;
    for (int i = 1; i <= 200; ++i) {
      const double dt = 0.01;
      const double vy = (i < 80) ? 2.5 : ((i < 140) ? 0.0 : -2.0);
      const double w = (i < 100) ? 4.0 : 8.5;
      center.y() += vy * dt;
      angle = tools::limit_rad(angle + w * dt);

      t_default.predict(dt);
      t_off.predict(dt);

      const auto obs = select_visible_armor(center, angle, radius, 4);
      const auto armor = make_armor(obs.xyz, obs.yaw);
      t_default.update(armor);
      t_off.update(armor);

      max_x_diff = std::max(max_x_diff, (t_default.ekf_x() - t_off.ekf_x()).lpNorm<Eigen::Infinity>());
      max_p_diff = std::max(max_p_diff, (t_default.ekf().P - t_off.ekf().P).lpNorm<Eigen::Infinity>());

      const auto & dbg = t_off.ekf().debug_info();
      REQUIRE(dbg.fading_factor == 1.0);
      REQUIRE(dbg.q_scale == 1.0);
      REQUIRE(dbg.angle_r_scale_dist == 1.0);
      REQUIRE(dbg.angle_r_scale_yaw == 1.0);
      REQUIRE(!dbg.gate_rejected);
    }
    std::cout << "[Test 1] Legacy equivalence: max_x_diff=" << max_x_diff
              << ", max_p_diff=" << max_p_diff << '\n';
    REQUIRE(max_x_diff < 1e-12);
    REQUIRE(max_p_diff < 1e-12);
  }

  // =========================================================================
  // 2. Hard braking & abrupt reversal convergence (33 Hz, 100 Hz, and 140 Hz)
  // =========================================================================
  std::vector<std::tuple<double, double, double, double, double, double>> leg_trace_100;
  std::vector<std::tuple<double, double, double, double, double, double>> adp_trace_100;
  for (const double dt : {0.03, 0.01, 1.0 / 140.0}) {
    const bool record = (dt == 0.01 && !csv_path.empty());
    const auto leg = run_brake_and_reverse_sim(dt, legacy_params, record ? &leg_trace_100 : nullptr);
    const auto adp = run_brake_and_reverse_sim(dt, adaptive_params, record ? &adp_trace_100 : nullptr);

    std::cout << "[Test 2] dt=" << dt * 1000.0 << "ms | "
              << "brake_settle: legacy=" << leg.brake_settle_ms << "ms vs adaptive=" << adp.brake_settle_ms
              << "ms | brake_rmse: " << leg.brake_rmse << " vs " << adp.brake_rmse
              << " | rev_settle: " << leg.reverse_settle_ms << "ms vs " << adp.reverse_settle_ms
              << "ms | rev_rmse: " << leg.reverse_rmse << " vs " << adp.reverse_rmse
              << " | max_lambda=" << adp.max_lambda << ", max_q_scale=" << adp.max_q_scale
              << ", brake_r_drift: leg=" << leg.brake_r_drift << " vs adp=" << adp.brake_r_drift
              << '\n';

    REQUIRE(!adp.ever_diverged);
    REQUIRE(adp.max_lambda > 1.05);
    REQUIRE(adp.max_q_scale > 1.05);
    REQUIRE(adp.brake_settle_ms < leg.brake_settle_ms);
    REQUIRE(adp.brake_rmse < leg.brake_rmse);
    REQUIRE(adp.reverse_settle_ms < leg.reverse_settle_ms);
    REQUIRE(adp.reverse_rmse < leg.reverse_rmse);
    REQUIRE(adp.brake_r_drift < 0.08);
  }

  if (!csv_path.empty()) {
    std::ofstream ofs(csv_path);
    REQUIRE(ofs.good());
    ofs << "t,true_vy,legacy_vy,adaptive_vy,prior_nis,fading_factor,q_scale\n";
    ofs << std::fixed << std::setprecision(6);
    for (size_t i = 0; i < std::min(leg_trace_100.size(), adp_trace_100.size()); ++i) {
      const auto & [t, true_vy, leg_vy, l_nis, l_lam, l_q] = leg_trace_100[i];
      const auto & [at, a_true_vy, adp_vy, a_nis, a_lam, a_q] = adp_trace_100[i];
      (void)l_nis;
      (void)l_lam;
      (void)l_q;
      (void)at;
      (void)a_true_vy;
      ofs << t << ',' << true_vy << ',' << leg_vy << ',' << adp_vy << ','
          << a_nis << ',' << a_lam << ',' << a_q << '\n';
    }
    std::cout << "[CSV] Wrote 100Hz braking comparison to " << csv_path << '\n';
  }

  // =========================================================================
  // 3. Variable-speed spinning + large viewing-angle oblique PnP noise
  // =========================================================================
  {
    auto_aim::TargetEkfParams no_angle_r_params = adaptive_params;
    no_angle_r_params.adaptive.enable_angle_dynamic_r = false;

    const double dt = 0.01;
    const double radius = 0.25;
    const Eigen::Vector3d center(3.2, 0.0, 0.0);
    double angle = 0.0;

    const auto t0 = Clock::now();
    const auto init_obs = select_visible_armor(center, angle, radius, 4);
    auto_aim::Target t_leg(
      make_armor(init_obs.xyz, init_obs.yaw), t0, radius, 4, default_p0_dig(), legacy_params);
    auto_aim::Target t_full(
      make_armor(init_obs.xyz, init_obs.yaw), t0, radius, 4, default_p0_dig(), adaptive_params);
    auto_aim::Target t_no_ar(
      make_armor(init_obs.xyz, init_obs.yaw), t0, radius, 4, default_p0_dig(), no_angle_r_params);

    std::mt19937 rng(42);
    std::normal_distribution<double> n01(0.0, 1.0);

    double leg_w_sq = 0.0, full_w_sq = 0.0;
    int w_change_cnt = 0;
    double full_v_sq = 0.0, no_ar_v_sq = 0.0;
    int steady_v_cnt = 0;
    double max_r_scale_dist = 1.0, max_r_scale_yaw = 1.0;

    for (int i = 1; i <= 360; ++i) {
      const double t = i * dt;
      const double true_w = (t <= 1.2) ? 4.0 : ((t <= 2.4) ? 9.0 : 2.0);
      angle = tools::limit_rad(angle + true_w * dt);

      const auto obs = select_visible_armor(center, angle, radius, 4);
      const double abs_theta = std::abs(obs.delta_angle);
      const bool oblique = abs_theta > (38.0 * CV_PI / 180.0);
      const double dist_noise = oblique ? (0.18 * n01(rng)) : (0.01 * n01(rng));
      const double yaw_noise = oblique ? (0.22 * n01(rng)) : (0.015 * n01(rng));

      Eigen::Vector3d ypd = tools::xyz2ypd(obs.xyz);
      ypd[2] = std::max(0.5, ypd[2] + dist_noise);
      const Eigen::Vector3d noisy_xyz = tools::ypd2xyz(ypd);
      const double noisy_yaw = tools::limit_rad(obs.yaw + yaw_noise);
      const auto armor = make_armor(noisy_xyz, noisy_yaw);

      t_leg.predict(dt);
      t_full.predict(dt);
      t_no_ar.predict(dt);
      t_leg.update(armor);
      t_full.update(armor);
      t_no_ar.update(armor);

      const auto & dbg_full = t_full.ekf().debug_info();
      max_r_scale_dist = std::max(max_r_scale_dist, dbg_full.angle_r_scale_dist);
      max_r_scale_yaw = std::max(max_r_scale_yaw, dbg_full.angle_r_scale_yaw);

      if ((t > 1.2 && t <= 1.8) || (t > 2.4 && t <= 3.0)) {
        const double ew_leg = t_leg.ekf_x()[7] - true_w;
        const double ew_full = t_full.ekf_x()[7] - true_w;
        leg_w_sq += ew_leg * ew_leg;
        full_w_sq += ew_full * ew_full;
        w_change_cnt++;
      }
      if (t > 0.6) {
        const auto xf = t_full.ekf_x();
        const auto xn = t_no_ar.ekf_x();
        full_v_sq += xf[1] * xf[1] + xf[3] * xf[3];
        no_ar_v_sq += xn[1] * xn[1] + xn[3] * xn[3];
        steady_v_cnt++;
      }
      REQUIRE(!t_full.diverged());
    }

    const double leg_w_rmse = std::sqrt(leg_w_sq / std::max(1, w_change_cnt));
    const double full_w_rmse = std::sqrt(full_w_sq / std::max(1, w_change_cnt));
    const double full_v_rms = std::sqrt(full_v_sq / std::max(1, steady_v_cnt));
    const double no_ar_v_rms = std::sqrt(no_ar_v_sq / std::max(1, steady_v_cnt));

    std::cout << "[Test 3] Variable spin + oblique noise | w_rmse: legacy=" << leg_w_rmse
              << " vs adaptive=" << full_w_rmse << " | oblique v_rms: full=" << full_v_rms
              << " vs no_angle_r=" << no_ar_v_rms
              << " | max_angle_r_scale=(dist:" << max_r_scale_dist
              << ", yaw:" << max_r_scale_yaw << ")\n";

    REQUIRE(max_r_scale_dist > 1.5);
    REQUIRE(max_r_scale_yaw > 1.8);
    REQUIRE(full_w_rmse < leg_w_rmse);
    REQUIRE(full_v_rms <= no_ar_v_rms * 1.05);
  }

  // =========================================================================
  // 4. Steady-state constant velocity smoothness (no chattering / false fading)
  // =========================================================================
  {
    const double dt = 0.01;
    const double radius = 0.25;
    Eigen::Vector3d center(3.5, -1.5, 0.0);
    double angle = 0.0;
    const double true_vy = 1.5;
    const double true_w = 3.0;

    const auto t0 = Clock::now();
    const auto init_obs = select_visible_armor(center, angle, radius, 4);
    auto_aim::Target t_leg(
      make_armor(init_obs.xyz, init_obs.yaw), t0, radius, 4, default_p0_dig(), legacy_params);
    auto_aim::Target t_adp(
      make_armor(init_obs.xyz, init_obs.yaw), t0, radius, 4, default_p0_dig(), adaptive_params);

    std::mt19937 rng(123);
    std::normal_distribution<double> n01(0.0, 1.0);

    double leg_vy_sq = 0.0, adp_vy_sq = 0.0;
    double max_steady_lambda = 1.0;
    int steady_cnt = 0;

    for (int i = 1; i <= 200; ++i) {
      center.y() += true_vy * dt;
      angle = tools::limit_rad(angle + true_w * dt);
      const auto obs = select_visible_armor(center, angle, radius, 4);

      Eigen::Vector3d ypd = tools::xyz2ypd(obs.xyz);
      ypd[0] += 0.002 * n01(rng);
      ypd[1] += 0.002 * n01(rng);
      ypd[2] += 0.015 * n01(rng);
      const double noisy_yaw = tools::limit_rad(obs.yaw + 0.015 * n01(rng));
      const auto armor = make_armor(tools::ypd2xyz(ypd), noisy_yaw);

      t_leg.predict(dt);
      t_adp.predict(dt);
      t_leg.update(armor);
      t_adp.update(armor);

      if (i > 80) {
        const double el = t_leg.ekf_x()[3] - true_vy;
        const double ea = t_adp.ekf_x()[3] - true_vy;
        leg_vy_sq += el * el;
        adp_vy_sq += ea * ea;
        max_steady_lambda = std::max(max_steady_lambda, t_adp.ekf().debug_info().fading_factor);
        steady_cnt++;
      }
    }

    const double leg_vy_rmse = std::sqrt(leg_vy_sq / steady_cnt);
    const double adp_vy_rmse = std::sqrt(adp_vy_sq / steady_cnt);
    const double end_q_scale = t_adp.ekf().q_scale();

    std::cout << "[Test 4] Steady-state smoothness | vy_rmse: legacy=" << leg_vy_rmse
              << " vs adaptive=" << adp_vy_rmse << " | max_steady_lambda=" << max_steady_lambda
              << ", end_q_scale=" << end_q_scale << '\n';

    REQUIRE(max_steady_lambda == 1.0);
    REQUIRE(end_q_scale <= 1.01);
    REQUIRE(adp_vy_rmse <= leg_vy_rmse * 1.15 + 0.02);
  }

  // =========================================================================
  // 5. Outlier hard-skip & consecutive-reject deadlock release guard
  // =========================================================================
  {
    const double dt = 0.01;
    const double radius = 0.25;
    const Eigen::Vector3d center(3.0, 0.0, 0.0);
    const auto t0 = Clock::now();
    const auto init_obs = select_visible_armor(center, 0.0, radius, 4);

    auto_aim::Target target(
      make_armor(init_obs.xyz, init_obs.yaw), t0, radius, 4, default_p0_dig(), adaptive_params);

    // Warm up to steady state at (3.0, 0.0, 0.0)
    for (int i = 0; i < 60; ++i) {
      target.predict(dt);
      target.update(make_armor(init_obs.xyz, init_obs.yaw));
    }

    // 5a. Single-frame +2.0m outlier must be hard-skipped with zero contamination
    target.predict(dt);
    const Eigen::VectorXd x_before = target.ekf_x();
    const Eigen::MatrixXd P_before = target.ekf().P;
    const double q_before = target.ekf().q_scale();
    const int nis_fail_before = std::accumulate(
      target.ekf().recent_nis_failures.begin(), target.ekf().recent_nis_failures.end(), 0);

    const auto outlier = make_armor(Eigen::Vector3d(5.0, 2.0, 0.0), 0.0);
    target.update(outlier);

    const auto & dbg_outlier = target.ekf().debug_info();
    const int nis_fail_after = std::accumulate(
      target.ekf().recent_nis_failures.begin(), target.ekf().recent_nis_failures.end(), 0);
    REQUIRE(dbg_outlier.gate_rejected);
    REQUIRE(!dbg_outlier.deadlock_released);
    REQUIRE(dbg_outlier.consecutive_rejects == 1);
    REQUIRE((target.ekf_x() - x_before).norm() == 0.0);
    REQUIRE((target.ekf().P - P_before).norm() == 0.0);
    REQUIRE(target.ekf().q_scale() == q_before);
    REQUIRE(nis_fail_after == nis_fail_before);

    // Normal frame clears consecutive reject counter
    target.predict(dt);
    target.update(make_armor(init_obs.xyz, init_obs.yaw));
    REQUIRE(!target.ekf().debug_info().gate_rejected);
    REQUIRE(target.ekf().debug_info().consecutive_rejects == 0);

    // 5b. Consecutive (N + 1) frames of real large jump trigger deadlock release and converge
    const int N = adaptive_params.adaptive.max_consecutive_rejects;
    const Eigen::Vector3d jumped_center(3.0, 1.8, 0.0);
    const auto jumped_obs = select_visible_armor(jumped_center, 0.0, radius, 4);

    for (int k = 1; k <= N; ++k) {
      target.predict(dt);
      target.update(make_armor(jumped_obs.xyz, jumped_obs.yaw));
      REQUIRE(target.ekf().debug_info().gate_rejected);
      REQUIRE(!target.ekf().debug_info().deadlock_released);
      REQUIRE(target.ekf().debug_info().consecutive_rejects == k);
    }

    // Frame N + 1: deadlock released!
    target.predict(dt);
    target.update(make_armor(jumped_obs.xyz, jumped_obs.yaw));
    const auto & dbg_rel = target.ekf().debug_info();
    REQUIRE(!dbg_rel.gate_rejected);
    REQUIRE(dbg_rel.deadlock_released);
    REQUIRE(dbg_rel.consecutive_rejects == 0);
    REQUIRE(dbg_rel.fading_factor == adaptive_params.adaptive.max_fading_factor);
    REQUIRE(target.ekf().q_scale() == adaptive_params.adaptive.max_q_scale);

    // Follow-up frames must converge cleanly to jumped_center.y() == 1.8
    for (int i = 0; i < 60; ++i) {
      target.predict(dt);
      target.update(make_armor(jumped_obs.xyz, jumped_obs.yaw));
    }
    const double final_y_err = std::abs(target.ekf_x()[2] - jumped_center.y());
    std::cout << "[Test 5] Outlier skip + deadlock release (N=" << N
              << "): final_y_err=" << final_y_err << " m\n";
    REQUIRE(final_y_err < 0.15);
  }

  // =========================================================================
  // 6. Numerical robustness (NaN/Inf/+-90 deg) & Fail-Fast YAML validation
  // =========================================================================
  {
    const double dt = 0.01;
    const double radius = 0.25;
    const Eigen::Vector3d center(3.0, 0.0, 0.0);
    const auto t0 = Clock::now();
    const auto init_obs = select_visible_armor(center, 0.0, radius, 4);

    auto_aim::Target target(
      make_armor(init_obs.xyz, init_obs.yaw), t0, radius, 4, default_p0_dig(), adaptive_params);
    for (int i = 0; i < 10; ++i) {
      target.predict(dt);
      target.update(make_armor(init_obs.xyz, init_obs.yaw));
    }

    // 6a. NaN / Inf observation must never corrupt state or covariance
    const Eigen::VectorXd x_safe = target.ekf_x();
    auto bad_nan = make_armor(init_obs.xyz, init_obs.yaw);
    bad_nan.ypd_in_world[2] = std::numeric_limits<double>::quiet_NaN();
    target.update(bad_nan);
    REQUIRE(target.ekf_x().allFinite());
    REQUIRE(target.ekf().P.allFinite());
    REQUIRE(target.ekf().debug_info().gate_rejected);
    REQUIRE((target.ekf_x() - x_safe).norm() == 0.0);

    auto bad_inf = make_armor(init_obs.xyz, init_obs.yaw);
    bad_inf.ypr_in_world[0] = std::numeric_limits<double>::infinity();
    target.update(bad_inf);
    REQUIRE(target.ekf_x().allFinite());
    REQUIRE(target.ekf().P.allFinite());
    REQUIRE(target.ekf().debug_info().gate_rejected);
    REQUIRE((target.ekf_x() - x_safe).norm() == 0.0);

    // 6b. Extreme +-90 deg oblique viewing angle must stay finite, clamped, and P SPD
    target.predict(dt);
    const auto extreme_obs = make_armor(init_obs.xyz, CV_PI / 2.0);
    target.update(extreme_obs);
    const auto & dbg_ext = target.ekf().debug_info();
    REQUIRE(std::isfinite(dbg_ext.angle_r_scale_dist));
    REQUIRE(std::isfinite(dbg_ext.angle_r_scale_yaw));
    REQUIRE(dbg_ext.angle_r_scale_dist <= adaptive_params.adaptive.max_angle_r_scale);
    REQUIRE(dbg_ext.angle_r_scale_yaw <= adaptive_params.adaptive.max_angle_r_scale);
    REQUIRE(target.ekf_x().allFinite());
    REQUIRE(target.ekf().P.allFinite());
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(
      0.5 * (target.ekf().P + target.ekf().P.transpose()));
    REQUIRE(eig.info() == Eigen::Success);
    REQUIRE(eig.eigenvalues().minCoeff() > 0.0);

    // 6c. Production YAML configs parse cleanly
    for (const char * cfg_path : {
           "configs/rk3588_sentry.yaml", "configs/sentry.yaml",
           "configs/standard3.yaml", "configs/demo.yaml"}) {
      const auto y = YAML::LoadFile(cfg_path);
      const auto parsed = auto_aim::Tracker::parse_ekf_adaptive_config(y);
      REQUIRE(parsed.enable_stf_fading);
      REQUIRE(parsed.enable_adaptive_q);
      REQUIRE(parsed.enable_angle_dynamic_r);
    }

    // Legacy YAML without ekf_adaptive node returns all-off defaults
    {
      const auto empty_yaml = YAML::Load("min_detect_count: 3\n");
      const auto parsed = auto_aim::Tracker::parse_ekf_adaptive_config(empty_yaml);
      REQUIRE(!parsed.enable_stf_fading && !parsed.enable_adaptive_q && !parsed.enable_angle_dynamic_r);
    }

    // 6d. Fail-Fast validation rejects every malformed YAML
    const auto base_yaml = YAML::LoadFile("configs/rk3588_sentry.yaml");
    {
      YAML::Node bad = YAML::Clone(base_yaml);
      bad["ekf_adaptive"].remove("q_decay_gamma");
      REQUIRE(throws_invalid_arg([&]() { auto_aim::Tracker::parse_ekf_adaptive_config(bad); }));
    }
    {
      YAML::Node bad = YAML::Clone(base_yaml);
      bad["ekf_adaptive"]["nis_exit_thresh"] = bad["ekf_adaptive"]["nis_enter_thresh"].as<double>();
      REQUIRE(throws_invalid_arg([&]() { auto_aim::Tracker::parse_ekf_adaptive_config(bad); }));
    }
    {
      YAML::Node bad = YAML::Clone(base_yaml);
      bad["ekf_adaptive"]["gate_reject_thresh"] = bad["ekf_adaptive"]["nis_adapt_thresh"].as<double>();
      REQUIRE(throws_invalid_arg([&]() { auto_aim::Tracker::parse_ekf_adaptive_config(bad); }));
    }
    {
      YAML::Node bad = YAML::Clone(base_yaml);
      bad["ekf_adaptive"]["q_decay_gamma"] = 1.0;
      REQUIRE(throws_invalid_arg([&]() { auto_aim::Tracker::parse_ekf_adaptive_config(bad); }));
    }
    {
      YAML::Node bad = YAML::Clone(base_yaml);
      bad["ekf_adaptive"]["angle_clamp_deg"] = 90.0;
      REQUIRE(throws_invalid_arg([&]() { auto_aim::Tracker::parse_ekf_adaptive_config(bad); }));
    }
    {
      YAML::Node bad = YAML::Clone(base_yaml);
      bad["ekf_adaptive"]["max_consecutive_rejects"] = 0;
      REQUIRE(throws_invalid_arg([&]() { auto_aim::Tracker::parse_ekf_adaptive_config(bad); }));
    }
    {
      YAML::Node bad = YAML::Load("ekf_adaptive: 123\n");
      REQUIRE(throws_invalid_arg([&]() { auto_aim::Tracker::parse_ekf_adaptive_config(bad); }));
    }

    std::cout << "[Test 6] Numerical robustness & Fail-Fast YAML validation passed.\n";
  }

  std::cout << "[PASS] ekf_adaptive_test all 6 test suites passed.\n";
  return 0;
}
