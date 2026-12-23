#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>

#include "tasks/auto_aim/planner/planner.hpp"

#define REQUIRE(cond)                                                                      \
  do {                                                                                     \
    if (!(cond)) {                                                                         \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " (" << #cond << ")\n";    \
      return 1;                                                                            \
    }                                                                                      \
  } while (0)

namespace
{
struct TempYaml
{
  std::filesystem::path path;
  explicit TempYaml(const std::string & name, const std::string & body)
  : path(std::filesystem::temp_directory_path() / name)
  {
    std::ofstream ofs(path);
    ofs << body;
    ofs.close();
  }
  ~TempYaml()
  {
    std::error_code ec;
    std::filesystem::remove(path, ec);
  }
};

std::string make_planner_yaml(const std::string & fire_block)
{
  return
    "yaw_offset: 0.0\n"
    "pitch_offset: 0.0\n" +
    fire_block +
    "decision_speed: 7.0\n"
    "high_speed_delay_time: 0.015\n"
    "low_speed_delay_time: 0.015\n"
    "default_bullet_speed: 24.0\n"
    "max_yaw_acc: 40.0\n"
    "Q_yaw: [1.2e7, 0]\n"
    "R_yaw: [1]\n"
    "max_pitch_acc: 80.0\n"
    "Q_pitch: [6e6, 0]\n"
    "R_pitch: [1]\n";
}

bool near(double a, double b, double eps = 1e-6)
{
  return std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= eps;
}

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
}  // namespace

int main()
{
  // Use the production tuning with dynamic mode selected for the dynamic test cases.
  auto dynamic_yaml = YAML::LoadFile("configs/rk3588_sentry.yaml");
  dynamic_yaml["use_dynamic_fire_thresh"] = true;
  const TempYaml dynamic_cfg("planner_fire_explicit_dynamic.yaml", YAML::Dump(dynamic_yaml));

  using auto_aim::ArmorType;
  {
    const auto_aim::Planner fixed("configs/rk3588_sentry.yaml");
    const auto baseline = fixed.compute_fire_thresholds(1.5, ArmorType::big);
    REQUIRE(near(baseline.yaw, 0.00002, 1e-12) && near(baseline.pitch, 0.00002, 1e-12));

    const auto_aim::Planner lut(dynamic_cfg.path.string());
    const std::pair<double, double> samples[] = {
      {0.1, 0.066}, {1.0, 0.066}, {1.5, 0.065}, {1.75, std::sqrt(0.065 * 0.0035)},
      {2.0, 0.0035}, {2.5, std::sqrt(0.0035 * 0.0025)}, {3.0, 0.0025},
      {4.0, 0.0005}, {6.0, 0.0005}};
    for (const auto & [distance, expected] : samples) {
      const auto small = lut.compute_fire_thresholds(distance, ArmorType::small);
      const auto big = lut.compute_fire_thresholds(distance, ArmorType::big);
      REQUIRE(near(small.yaw, expected, 1e-12) && near(small.pitch, expected, 1e-12));
      REQUIRE(near(big.yaw, std::min(0.066, expected * 230 / 135), 1e-12));
      REQUIRE(near(big.pitch, expected, 1e-12));
    }
    for (double d : {-1.0, 0.0, 0.001, std::numeric_limits<double>::quiet_NaN(),
                     std::numeric_limits<double>::infinity()}) {
      const auto bad = lut.compute_fire_thresholds(d, ArmorType::small);
      REQUIRE(bad.yaw == 0.0 && bad.pitch == 0.0);
    }
  }
  {
    const std::string bounds = "fire_thresh: 0.001\nfire_thresh_max: 0.1\n";
    const TempYaml scaled("planner_fire_scaled.yaml", make_planner_yaml(
      bounds + "fire_pitch_scale: 0.5\nfire_thresh_table: [[1, 0.081], [3, 0.001]]\n"));
    const auto_aim::Planner lut(scaled.path.string());
    const auto q = lut.compute_fire_thresholds(1.5, ArmorType::small);
    REQUIRE(near(q.yaw, 0.027) && near(q.pitch, 0.0135));
    REQUIRE(near(lut.compute_fire_thresholds(4.0, ArmorType::big).pitch, 0.001));

    for (const char * invalid : {
           "null", "[]", "[[1, 0.01]]", "[[1], [2, 0.01]]", "[[0, 0.01], [2, 0.01]]",
           "[[1, 0.01], [1, 0.01]]", "[[2, 0.01], [1, 0.01]]", "[[1, 0], [2, 0.01]]",
           "[[1, 0.11], [2, 0.01]]", "[[1, 0.01], [.inf, 0.01]]", "[[1, .nan], [2, 0.01]]",
           "[[1, 0.01], [2, 0.01]]\nfire_pitch_scale: 0",
           "[[1, 0.01], [2, 0.01]]\nfire_pitch_scale: .inf"}) {
      const TempYaml bad("planner_fire_bad_lut.yaml", make_planner_yaml(
        bounds + "fire_thresh_table: " + invalid + "\n"));
      REQUIRE(throws_invalid_arg([&]() { auto_aim::Planner p(bad.path.string()); }));
    }
  }

  // 1. Keep the original power-law contract independent of the deployed LUT.
  {
    const TempYaml power_cfg("planner_fire_power.yaml", make_planner_yaml(
      "use_dynamic_fire_thresh: true\nfire_thresh: 0.003\nfire_width_ratio: 0.55\n"
      "fire_height_half: 0.035\nfire_thresh_max: 0.05\nfire_dist_power: 2.0\n"));
    const auto_aim::Planner planner(power_cfg.path.string());
    constexpr double kSmallHalfW = 0.135 * 0.5;
    constexpr double kBigHalfW = 0.230 * 0.5;
    constexpr double kWidthRatio = 0.55;
    constexpr double kHeightHalf = 0.035;
    constexpr double kMin = 0.003;
    constexpr double kMax = 0.05;
    constexpr double kPower = 2.0;

    // 1.0 m: generous close-range tolerance (~0.0371 / ~0.0350 rad)
    const auto d10_small = planner.compute_fire_thresholds(1.0, auto_aim::ArmorType::small);
    REQUIRE(near(d10_small.yaw, std::atan2(kSmallHalfW * kWidthRatio, 1.0)));
    REQUIRE(near(d10_small.pitch, std::atan2(kHeightHalf, 1.0)));

    // 1.5 m: matches ~0.0165 / 0.0156 rad (> 0.015)
    const auto d15_small = planner.compute_fire_thresholds(1.5, auto_aim::ArmorType::small);
    const auto d15_big = planner.compute_fire_thresholds(1.5, auto_aim::ArmorType::big);
    REQUIRE(near(d15_small.yaw, std::atan2(kSmallHalfW * kWidthRatio, std::pow(1.5, kPower))));
    REQUIRE(near(d15_small.pitch, std::atan2(kHeightHalf, std::pow(1.5, kPower))));
    REQUIRE(d15_small.yaw > 0.015 && d15_small.pitch > 0.015);
    REQUIRE(near(d15_big.yaw, std::atan2(kBigHalfW * kWidthRatio, std::pow(1.5, kPower))));
    REQUIRE(d15_big.yaw > d15_small.yaw);

    // 2.5 m anchor: ~0.00594 rad yaw / ~0.00560 rad pitch
    const auto anchor_small = planner.compute_fire_thresholds(2.5, auto_aim::ArmorType::small);
    REQUIRE(near(anchor_small.yaw, std::atan2(kSmallHalfW * kWidthRatio, std::pow(2.5, kPower))));
    REQUIRE(near(anchor_small.pitch, std::atan2(kHeightHalf, std::pow(2.5, kPower))));
    REQUIRE(near(anchor_small.yaw, 0.00594, 1e-4));
    REQUIRE(near(anchor_small.pitch, 0.00560, 1e-4));

    // Far (4.0 m & 6.0 m): small armor clamps cleanly to Tongji floor 0.003 rad
    const auto d40_small = planner.compute_fire_thresholds(4.0, auto_aim::ArmorType::small);
    const auto d60_small = planner.compute_fire_thresholds(6.0, auto_aim::ArmorType::small);
    REQUIRE(near(d40_small.yaw, kMin) && near(d40_small.pitch, kMin));
    REQUIRE(near(d60_small.yaw, kMin) && near(d60_small.pitch, kMin));

    // Very close (0.3 m): clamped cleanly to fire_thresh_max (0.05)
    const auto ultra_close = planner.compute_fire_thresholds(0.3, auto_aim::ArmorType::small);
    REQUIRE(near(ultra_close.yaw, kMax) && near(ultra_close.pitch, kMax));

    // Boundary & invalid distances (0, negative, NaN, Inf) -> fail-safe zero
    for (double bad_d : {
           0.0, 1e-4, -1.0, std::numeric_limits<double>::quiet_NaN(),
           std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}) {
      const auto bad = planner.compute_fire_thresholds(bad_d, auto_aim::ArmorType::small);
      REQUIRE(bad.yaw == 0.0 && bad.pitch == 0.0);
    }
  }

  // 2. Verify omitted fire_dist_power defaults to 1.0 (linear 1/d)
  TempYaml power1_cfg(
    "planner_fire_power1.yaml",
    make_planner_yaml(
      "fire_thresh: 0.003\nfire_width_ratio: 0.55\nfire_height_half: 0.035\nfire_thresh_max: 0.05\n"));
  {
    const auto_aim::Planner p1(power1_cfg.path.string());
    const auto at2 = p1.compute_fire_thresholds(2.0, auto_aim::ArmorType::small);
    REQUIRE(near(at2.yaw, std::atan2(0.135 * 0.5 * 0.55, 2.0)));
    REQUIRE(near(at2.pitch, std::atan2(0.035, 2.0)));
  }

  // 3. Verify legacy fallback YAML (without dynamic keys) keeps fixed fire_thresh
  TempYaml legacy_cfg(
    "planner_fire_legacy.yaml", make_planner_yaml("fire_thresh: 0.006\n"));
  {
    const auto_aim::Planner legacy(legacy_cfg.path.string());
    const auto t1 = legacy.compute_fire_thresholds(1.2, auto_aim::ArmorType::small);
    const auto t2 = legacy.compute_fire_thresholds(6.0, auto_aim::ArmorType::big);
    REQUIRE(near(t1.yaw, 0.006) && near(t1.pitch, 0.006));
    REQUIRE(near(t2.yaw, 0.006) && near(t2.pitch, 0.006));
  }

  // Selecting fixed mode while keeping the dynamic settings must use the fixed threshold.
  {
    TempYaml fixed_cfg(
      "planner_fire_explicit_fixed.yaml",
      make_planner_yaml(
        "use_dynamic_fire_thresh: false\nfire_thresh: 0.006\nfire_width_ratio: 0.55\n"
        "fire_height_half: 0.035\nfire_thresh_max: 0.05\nfire_dist_power: 2.0\n"));
    const auto_aim::Planner fixed(fixed_cfg.path.string());
    const auto close = fixed.compute_fire_thresholds(1.0, auto_aim::ArmorType::small);
    const auto far = fixed.compute_fire_thresholds(6.0, auto_aim::ArmorType::big);
    REQUIRE(near(close.yaw, 0.006) && near(close.pitch, 0.006));
    REQUIRE(near(far.yaw, 0.006) && near(far.pitch, 0.006));
  }

  // 4. Verify fail-fast config validation
  {
    TempYaml missing_dynamic_cfg(
      "planner_fire_missing_dynamic.yaml",
      make_planner_yaml("use_dynamic_fire_thresh: true\nfire_thresh: 0.003\n"));
    REQUIRE(throws_invalid_arg([&]() { auto_aim::Planner p(missing_dynamic_cfg.path.string()); }));

    TempYaml partial_cfg(
      "planner_fire_partial.yaml",
      make_planner_yaml("fire_thresh: 0.003\nfire_width_ratio: 0.55\n"));
    REQUIRE(throws_invalid_arg([&]() { auto_aim::Planner p(partial_cfg.path.string()); }));

    TempYaml power_only_cfg(
      "planner_fire_power_only.yaml",
      make_planner_yaml("fire_thresh: 0.003\nfire_dist_power: 2.0\n"));
    REQUIRE(throws_invalid_arg([&]() { auto_aim::Planner p(power_only_cfg.path.string()); }));

    TempYaml bad_power0_cfg(
      "planner_fire_bad_power0.yaml",
      make_planner_yaml(
        "fire_thresh: 0.003\nfire_width_ratio: 0.55\nfire_height_half: 0.035\n"
        "fire_thresh_max: 0.05\nfire_dist_power: 0.0\n"));
    REQUIRE(throws_invalid_arg([&]() { auto_aim::Planner p(bad_power0_cfg.path.string()); }));

    TempYaml bad_power_hi_cfg(
      "planner_fire_bad_power_hi.yaml",
      make_planner_yaml(
        "fire_thresh: 0.003\nfire_width_ratio: 0.55\nfire_height_half: 0.035\n"
        "fire_thresh_max: 0.05\nfire_dist_power: 5.0\n"));
    REQUIRE(throws_invalid_arg([&]() { auto_aim::Planner p(bad_power_hi_cfg.path.string()); }));

    TempYaml bad_max_cfg(
      "planner_fire_bad_max.yaml",
      make_planner_yaml(
        "fire_thresh: 0.02\nfire_width_ratio: 0.55\nfire_height_half: 0.035\nfire_thresh_max: 0.01\n"));
    REQUIRE(throws_invalid_arg([&]() { auto_aim::Planner p(bad_max_cfg.path.string()); }));

    TempYaml bad_ratio_cfg(
      "planner_fire_bad_ratio.yaml",
      make_planner_yaml(
        "fire_thresh: 0.003\nfire_width_ratio: 0.0\nfire_height_half: 0.035\nfire_thresh_max: 0.05\n"));
    REQUIRE(throws_invalid_arg([&]() { auto_aim::Planner p(bad_ratio_cfg.path.string()); }));

    TempYaml bad_floor_cfg(
      "planner_fire_bad_floor.yaml", make_planner_yaml("fire_thresh: 0.0\n"));
    REQUIRE(throws_invalid_arg([&]() { auto_aim::Planner p(bad_floor_cfg.path.string()); }));
  }

  // 5. End-to-end Planner::plan comparison at close range (1.5 m spinning target, w=6.0 rad/s)
  {
    auto_aim::Planner dyn_planner(dynamic_cfg.path.string());
    auto_aim::Planner leg_planner(legacy_cfg.path.string());

    auto_aim::Target dyn_target(1.5, 6.0, 0.2, 0.1);
    auto_aim::Target leg_target(1.5, 6.0, 0.2, 0.1);
    int dyn_fires = 0;
    int leg_fires = 0;

    for (int step = 0; step < 120; ++step) {
      dyn_target.predict(0.01);
      leg_target.predict(0.01);

      const auto dyn_plan = dyn_planner.plan(dyn_target, 24.0);
      const auto leg_plan = leg_planner.plan(leg_target, 24.0);

      REQUIRE(dyn_plan.control && leg_plan.control);
      REQUIRE(std::isfinite(dyn_plan.fire_dist) && dyn_plan.fire_dist > 1.0f &&
              dyn_plan.fire_dist < 2.0f);
      REQUIRE(dyn_plan.fire_yaw_thresh > leg_plan.fire_yaw_thresh);
      REQUIRE(dyn_plan.fire_pitch_thresh > leg_plan.fire_pitch_thresh);

      const auto expected =
        dyn_planner.compute_fire_thresholds(dyn_plan.fire_dist, dyn_target.armor_type);
      REQUIRE(near(dyn_plan.fire_yaw_thresh, expected.yaw, 1e-5));
      REQUIRE(near(dyn_plan.fire_pitch_thresh, expected.pitch, 1e-5));

      if (dyn_plan.fire) ++dyn_fires;
      if (leg_plan.fire) ++leg_fires;
    }

    std::cout << "[planner_fire_thresh_test] close-range (1.5m, w=6.0 rad/s, 120 steps): "
              << "dynamic_fires=" << dyn_fires << ", legacy_fixed_0.006_fires=" << leg_fires << '\n';
    REQUIRE(dyn_fires > leg_fires);
  }

  // 6. End-to-end Planner::plan comparison at far range (6.0 m spinning target, w=6.0 rad/s)
  {
    auto_aim::Planner dyn_planner(dynamic_cfg.path.string());
    auto_aim::Planner leg_planner(legacy_cfg.path.string());

    auto_aim::Target dyn_target(6.0, 6.0, 0.2, 0.1);
    auto_aim::Target leg_target(6.0, 6.0, 0.2, 0.1);
    int dyn_fires = 0;
    int leg_fires = 0;

    for (int step = 0; step < 120; ++step) {
      dyn_target.predict(0.01);
      leg_target.predict(0.01);

      const auto dyn_plan = dyn_planner.plan(dyn_target, 24.0);
      const auto leg_plan = leg_planner.plan(leg_target, 24.0);

      REQUIRE(dyn_plan.control && leg_plan.control);
      REQUIRE(std::isfinite(dyn_plan.fire_dist) && dyn_plan.fire_dist > 5.5f &&
              dyn_plan.fire_dist < 6.5f);
      REQUIRE(dyn_plan.fire_yaw_thresh <= 0.00301f);
      REQUIRE(dyn_plan.fire_pitch_thresh <= 0.00301f);

      if (dyn_plan.fire) ++dyn_fires;
      if (leg_plan.fire) ++leg_fires;
    }

    std::cout << "[planner_fire_thresh_test] far-range   (6.0m, w=6.0 rad/s, 120 steps): "
              << "dynamic_fires=" << dyn_fires << ", legacy_fixed_0.006_fires=" << leg_fires << '\n';
    REQUIRE(dyn_fires <= leg_fires);
  }

  std::cout << "[PASS] planner_fire_thresh_test all assertions passed.\n";
  return 0;
}
