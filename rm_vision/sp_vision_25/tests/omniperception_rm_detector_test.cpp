#include <opencv2/core.hpp>

#include <cassert>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "io/usbcamera/usbcamera.hpp"
#include "tasks/omniperception/decider.hpp"
#include "tasks/omniperception/perceptron.hpp"
#include "tasks/omniperception/search_holder.hpp"
#include "tasks/rm_detector/config.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"

namespace
{
const std::string kKeys =
  "{help h usage ? |                                | 输出命令行参数说明 }"
  "{@config-path   | configs/omniperception_rk3588.yaml | yaml配置文件路径 }"
  "{duration       | 0                              | 运行秒数(0表示一直运行直到Ctrl+C) }"
  "{unit-test      |                                | 运行无需相机的Decider/Perceptron单元测试 }";

auto_aim::Armor make_armor(
  auto_aim::Color color, auto_aim::ArmorName name, double x_norm, double y_norm = 0.5,
  auto_aim::ArmorPriority prio = auto_aim::ArmorPriority::fifth)
{
  auto_aim::Armor a(0, 0.95f, cv::Rect(100, 100, 40, 20), {
    cv::Point2f(100, 100), cv::Point2f(140, 100), cv::Point2f(140, 120), cv::Point2f(100, 120)});
  a.color = color;
  a.name = name;
  a.type = auto_aim::ArmorType::small;
  a.priority = prio;
  a.center_norm = cv::Point2f(static_cast<float>(x_norm), static_cast<float>(y_norm));
  return a;
}

void require(bool cond, const std::string & msg)
{
  if (!cond) {
    throw std::runtime_error("UNIT TEST FAILED: " + msg);
  }
}

void require_near(double got, double expected, double eps, const std::string & msg)
{
  if (!std::isfinite(got) || std::abs(got - expected) > eps) {
    throw std::runtime_error(
      "UNIT TEST FAILED: " + msg + " (got " + std::to_string(got) + ", expected " +
      std::to_string(expected) + ")");
  }
}

void test_four_camera_geometry_and_sort()
{
  namespace fs = std::filesystem;
  const fs::path geom_cfg = fs::temp_directory_path() / "omniperception_geom_test.yaml";
  {
    std::ofstream out(geom_cfg);
    out << "enemy_color: blue\n"
        << "image_width: 1600\n"
        << "image_height: 1300\n"
        << "fov_h: 57.7\n"
        << "fov_v: 56.7\n"
        << "new_fov_h: 27.0\n"
        << "new_fov_v: 40.9\n"
        << "mode: 1\n"
        << "usb_cameras:\n"
        << "  video0:\n"
        << "    role: front\n"
        << "    mount_yaw_deg: 0.0\n"
        << "    mount_pitch_deg: 0.0\n"
        << "    fov_h: 115.0\n"
        << "    fov_v: 90.0\n"
        << "    mirrored: false\n"
        << "  video2:\n"
        << "    role: left\n"
        << "    mount_yaw_deg: 90.0\n"
        << "    mount_pitch_deg: -5.0\n"
        << "    fov_h: 115.0\n"
        << "    fov_v: 90.0\n"
        << "    mirrored: false\n"
        << "  video4:\n"
        << "    role: back\n"
        << "    mount_yaw_deg: 180.0\n"
        << "    mount_pitch_deg: 0.0\n"
        << "    fov_h: 115.0\n"
        << "    fov_v: 90.0\n"
        << "    mirrored: true\n"
        << "  video6:\n"
        << "    role: right\n"
        << "    mount_yaw_deg: -90.0\n"
        << "    mount_pitch_deg: 0.0\n"
        << "    fov_h: 115.0\n"
        << "    fov_v: 90.0\n"
        << "    mirrored: false\n";
  }

  omniperception::Decider dec(geom_cfg.string());
  require(dec.has_camera_geometries(), "Decider loaded per-camera geometries");

  auto center = dec.delta_angle({make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.5, 0.5)}, "front");
  require_near(center[0], 0.0, 1e-4, "front center yaw");
  require_near(center[1], 0.0, 1e-4, "front center pitch");

  auto left_edge = dec.delta_angle({make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.0, 0.5)}, "front");
  require_near(left_edge[0], 57.5, 1e-4, "front left-edge yaw");

  auto right_edge = dec.delta_angle({make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 1.0, 0.5)}, "front");
  require_near(right_edge[0], -57.5, 1e-4, "front right-edge yaw");

  auto top_edge = dec.delta_angle({make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.5, 0.0)}, "left");
  require_near(top_edge[0], 90.0, 1e-4, "left yaw");
  require_near(top_edge[1], -50.0, 1e-4, "left top pitch (-5 + -45)");

  auto bot_edge = dec.delta_angle({make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.5, 1.0)}, "right");
  require_near(bot_edge[0], -90.0, 1e-4, "right yaw");
  require_near(bot_edge[1], 45.0, 1e-4, "right bottom pitch");

  auto mir = dec.delta_angle({make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.0, 0.5)}, "back");
  require_near(mir[0], 122.5, 1e-4, "mirrored left-edge yaw (180 - 57.5)");

  // Post-filter recomputation in Decider::sort(): front armor is wrong color and gets dropped;
  // winning armor is at x_norm = 0.0 on "left" (90 + 57.5 = 147.5 deg).
  omniperception::DetectionResult dr;
  dr.camera = "left";
  dr.armors.push_back(make_armor(auto_aim::Color::red, auto_aim::ArmorName::three, 0.9, 0.5));
  dr.armors.push_back(make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.0, 0.5));
  dr.delta_yaw = 0.0;
  dr.delta_pitch = 0.0;
  std::vector<omniperception::DetectionResult> batch{dr};
  dec.sort(batch);
  require(batch.size() == 1 && batch[0].armors.size() == 1, "sort keeps only valid blue armor");
  require_near(
    batch[0].delta_yaw, 147.5 * (3.14159265358979323846 / 180.0), 1e-4,
    "sort recomputed delta_yaw from winning armor");

  bool threw_unknown = false;
  try {
    (void)dec.delta_angle({make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.5)}, "top");
  } catch (const std::invalid_argument &) {
    threw_unknown = true;
  }
  require(threw_unknown, "unknown camera role throws when geometries configured");

  // Duplicate role must throw
  const fs::path dup_cfg = fs::temp_directory_path() / "omniperception_dup_role.yaml";
  {
    std::ofstream out(dup_cfg);
    out << "enemy_color: blue\nimage_width: 1600\nimage_height: 1300\n"
        << "fov_h: 57.7\nfov_v: 56.7\nnew_fov_h: 27.0\nnew_fov_v: 40.9\nmode: 1\n"
        << "usb_cameras:\n"
        << "  video4:\n    role: back\n    mount_yaw_deg: 180\n    fov_h: 115\n"
        << "  video6:\n    role: back\n    mount_yaw_deg: -90\n    fov_h: 115\n";
  }
  bool threw_dup = false;
  try {
    omniperception::Decider bad_dec(dup_cfg.string());
  } catch (const std::invalid_argument &) {
    threw_dup = true;
  }
  require(threw_dup, "duplicate usb_cameras role throws");

  // Invalid fov_h <= 0 must throw
  const fs::path bad_fov_cfg = fs::temp_directory_path() / "omniperception_bad_fov.yaml";
  {
    std::ofstream out(bad_fov_cfg);
    out << "enemy_color: blue\nimage_width: 1600\nimage_height: 1300\n"
        << "fov_h: 57.7\nfov_v: 56.7\nnew_fov_h: 27.0\nnew_fov_v: 40.9\nmode: 1\n"
        << "usb_cameras:\n"
        << "  video0:\n    role: front\n    mount_yaw_deg: 0\n    fov_h: 0\n";
  }
  bool threw_fov = false;
  try {
    omniperception::Decider bad_dec2(bad_fov_cfg.string());
  } catch (const std::invalid_argument &) {
    threw_fov = true;
  }
  require(threw_fov, "non-positive fov_h throws");

  fs::remove(geom_cfg);
  fs::remove(dup_cfg);
  fs::remove(bad_fov_cfg);

  // Verify production RK3588 configs load cleanly into Decider and compute calibrated angles
  for (const auto * prod_cfg : {"configs/rk3588_sentry.yaml", "configs/omniperception_rk3588.yaml"}) {
    if (fs::is_regular_file(prod_cfg)) {
      omniperception::Decider prod_dec(prod_cfg);
      require(prod_dec.has_camera_geometries(), std::string(prod_cfg) + " has 4-cam geometry");

      const double cx_norm = 813.57322 / 1600.0;
      const double cy_norm = 641.40202 / 1300.0;
      auto fl = prod_dec.delta_angle(
        {make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, cx_norm, cy_norm)}, "front_left");
      require_near(fl[0], 45.0, 1e-3, "front_left principal point yaw");
      require_near(fl[1], 0.0, 1e-3, "front_left principal point pitch");

      auto fr = prod_dec.delta_angle(
        {make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, cx_norm, cy_norm)}, "front_right");
      require_near(fr[0], -45.0, 1e-3, "front_right principal point yaw");
      require_near(fr[1], 0.0, 1e-3, "front_right principal point pitch");

      auto br = prod_dec.delta_angle(
        {make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, cx_norm, cy_norm)}, "back_right");
      require_near(br[0], -135.0, 1e-3, "back_right principal point yaw");
      require_near(br[1], 0.0, 1e-3, "back_right principal point pitch");

      auto bl = prod_dec.delta_angle(
        {make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, cx_norm, cy_norm)}, "back_left");
      require_near(bl[0], 135.0, 1e-3, "back_left principal point yaw");
      require_near(bl[1], 0.0, 1e-3, "back_left principal point pitch");

      // Off-center pixel u=400 uses undistortPoints + atan2 (~+29.91 deg) rather than linear (~+23.94 deg)
      auto fl_off = prod_dec.delta_angle(
        {make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 400.0 / 1600.0, cy_norm)},
        "front_left");
      require_near(fl_off[0], 74.91, 0.1, "front_left off-center calibrated yaw");
    }
  }

  // Mirrored intrinsics should flip h_offset around principal point
  const fs::path mir_k_cfg = fs::temp_directory_path() / "omniperception_mir_k.yaml";
  {
    std::ofstream out(mir_k_cfg);
    out << "enemy_color: blue\nimage_width: 1600\nimage_height: 1300\n"
        << "fov_h: 57.7\nfov_v: 56.7\nnew_fov_h: 27.0\nnew_fov_v: 40.9\nmode: 1\n"
        << "usb_cameras:\n"
        << "  video0:\n"
        << "    role: front_left\n"
        << "    mount_yaw_deg: 45.0\n"
        << "    camera_matrix: [723.26538, 0.0, 813.57322, 0.0, 725.58578, 641.40202, 0.0, 0.0, 1.0]\n"
        << "    distort_coeffs: [-0.013245, -0.013012, -0.000842, -0.000890, 0.0]\n"
        << "    mirrored: true\n";
  }
  {
    omniperception::Decider mir_dec(mir_k_cfg.string());
    auto mir_off = mir_dec.delta_angle(
      {make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 400.0 / 1600.0, 641.40202 / 1300.0)},
      "front_left");
    require_near(mir_off[0], 45.0 - 29.91, 0.1, "mirrored intrinsics flips h_offset sign");
  }
  fs::remove(mir_k_cfg);

  // Fail-Fast tests for invalid camera_matrix / distort_coeffs
  const std::vector<std::pair<std::string, std::string>> bad_intrinsics = {
    {"bad_k_size",
     "  video0:\n    role: fl\n    mount_yaw_deg: 45\n    camera_matrix: [700, 0, 800, 0, 700, 650]\n"},
    {"bad_fx",
     "  video0:\n    role: fl\n    mount_yaw_deg: 45\n    camera_matrix: [0, 0, 800, 0, 700, 650, 0, 0, 1]\n"},
    {"distort_without_k",
     "  video0:\n    role: fl\n    mount_yaw_deg: 45\n    fov_h: 95\n    distort_coeffs: [0, 0, 0, 0, 0]\n"},
    {"bad_distort_size",
     "  video0:\n    role: fl\n    mount_yaw_deg: 45\n    camera_matrix: [700, 0, 800, 0, 700, 650, 0, 0, 1]\n    distort_coeffs: [0, 0, 0]\n"},
  };
  for (const auto & item : bad_intrinsics) {
    const fs::path p = fs::temp_directory_path() / ("omniperception_" + item.first + ".yaml");
    {
      std::ofstream out(p);
      out << "enemy_color: blue\nimage_width: 1600\nimage_height: 1300\n"
          << "fov_h: 57.7\nfov_v: 56.7\nnew_fov_h: 27.0\nnew_fov_v: 40.9\nmode: 1\n"
          << "usb_cameras:\n"
          << item.second;
    }
    bool threw = false;
    try {
      omniperception::Decider d(p.string());
    } catch (const std::invalid_argument &) {
      threw = true;
    }
    fs::remove(p);
    require(threw, "invalid intrinsics config throws: " + item.first);
  }
}

void test_search_target_holder()
{
  using namespace std::chrono;
  const double deg2rad = omniperception::kSearchPi / 180.0;
  omniperception::SearchHoldConfig cfg;
  cfg.hold_time_s = 0.5;
  cfg.switch_hold_time_s = 1.5;
  cfg.max_age_s = 0.3;
  cfg.refresh_angle_rad = 35.0 * deg2rad;

  omniperception::SearchTargetHolder holder(cfg);
  const auto t0 = steady_clock::time_point(seconds(100));

  // 1. 10 Hz detection followed by empty 100 Hz ticks while gimbal turns toward target:
  //    must hold latched world yaw (0.0 + 90 deg) without dropping to control=false or accumulating.
  omniperception::DetectionResult dr_left;
  dr_left.timestamp = t0;
  dr_left.delta_yaw = 90.0 * deg2rad;
  dr_left.delta_pitch = 5.0 * deg2rad;
  dr_left.armors.push_back(
    make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.5, 0.5, auto_aim::ArmorPriority::first));

  auto cmd = holder.update_lost({dr_left}, 0.0, t0);
  require(cmd.control && !cmd.shoot, "initial aux detection engages search hold without firing");
  require_near(cmd.yaw, 90.0 * deg2rad, 1e-6, "latched yaw == +90 deg");
  require_near(cmd.pitch, 5.0 * deg2rad, 1e-6, "latched pitch == +5 deg");

  for (int i = 1; i <= 9; ++i) {
    const double gimbal_yaw = (i * 8.0) * deg2rad;  // gimbal turning toward +90 deg
    cmd = holder.update_lost({}, gimbal_yaw, t0 + milliseconds(10 * i));
    require(cmd.control && !cmd.shoot, "empty poll within hold_time maintains control");
    require_near(cmd.yaw, 90.0 * deg2rad, 1e-6, "latched yaw does not drift/accumulate");
  }

  // 2. Equal-priority candidate 180 deg away during active hold must NOT cause ping-pong.
  omniperception::DetectionResult dr_opp;
  dr_opp.timestamp = t0 + milliseconds(150);
  dr_opp.delta_yaw = -150.0 * deg2rad;
  dr_opp.delta_pitch = 0.0;
  dr_opp.armors.push_back(
    make_armor(auto_aim::Color::blue, auto_aim::ArmorName::four, 0.5, 0.5, auto_aim::ArmorPriority::first));
  cmd = holder.update_lost({dr_opp}, 60.0 * deg2rad, t0 + milliseconds(150));
  require(cmd.control, "hold remains active");
  require_near(cmd.yaw, 90.0 * deg2rad, 1e-6, "equal-priority opposite target rejected (no ping-pong)");

  // 3. Same-priority candidate near held world angle refreshes yaw and extends deadline.
  omniperception::DetectionResult dr_near;
  dr_near.timestamp = t0 + milliseconds(400);
  dr_near.delta_yaw = 15.0 * deg2rad;  // gimbal at 80 deg -> world 95 deg (within 35 deg)
  dr_near.delta_pitch = 2.0 * deg2rad;
  dr_near.armors.push_back(
    make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.5, 0.5, auto_aim::ArmorPriority::first));
  cmd = holder.update_lost({dr_near}, 80.0 * deg2rad, t0 + milliseconds(400));
  require(cmd.control, "near candidate accepted");
  require_near(cmd.yaw, 95.0 * deg2rad, 1e-6, "near candidate refreshed world yaw to 95 deg");

  // 4. Lower-priority (numerically larger) target at t0+600ms is blocked while higher-priority hold is valid.
  omniperception::DetectionResult dr_low;
  dr_low.timestamp = t0 + milliseconds(600);
  dr_low.delta_yaw = -90.0 * deg2rad;
  dr_low.armors.push_back(
    make_armor(auto_aim::Color::blue, auto_aim::ArmorName::two, 0.5, 0.5, auto_aim::ArmorPriority::forth));
  cmd = holder.update_lost({dr_low}, 90.0 * deg2rad, t0 + milliseconds(600));
  require_near(cmd.yaw, 95.0 * deg2rad, 1e-6, "lower-priority candidate does not preempt");

  // 5. After hold_time_s (0.5s after t0+400ms => > t0+900ms) expires with empty dq, drops to control=false.
  cmd = holder.update_lost({}, 90.0 * deg2rad, t0 + milliseconds(950));
  require(!cmd.control, "expired hold drops to control=false");

  // 6. Stale detection (> max_age_s) is ignored.
  omniperception::DetectionResult dr_stale;
  dr_stale.timestamp = t0 + milliseconds(500);
  dr_stale.delta_yaw = 30.0 * deg2rad;
  dr_stale.armors.push_back(
    make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.5, 0.5, auto_aim::ArmorPriority::first));
  cmd = holder.update_lost({dr_stale}, 0.0, t0 + milliseconds(1000));
  require(!cmd.control, "stale candidate older than max_age_s is ignored");

  // 7. NaN / Inf fail-safe.
  omniperception::DetectionResult dr_nan = dr_left;
  dr_nan.timestamp = t0 + milliseconds(1000);
  dr_nan.delta_yaw = std::numeric_limits<double>::quiet_NaN();
  cmd = holder.update_lost({dr_nan}, 0.0, t0 + milliseconds(1000));
  require(!cmd.control, "NaN delta_yaw fails safe");
  cmd = holder.update_lost({dr_left}, std::numeric_limits<double>::infinity(), t0);
  require(!cmd.control, "Inf gimbal_yaw fails safe");

  // 8. latch_switch holds across subsequent empty switch_target frames until clear() or timeout.
  omniperception::DetectionResult dr_sw;
  dr_sw.delta_yaw = 140.0 * deg2rad;
  dr_sw.delta_pitch = 0.0;
  dr_sw.armors.push_back(
    make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.5, 0.5, auto_aim::ArmorPriority::first));
  cmd = holder.latch_switch(dr_sw, 20.0 * deg2rad, t0 + milliseconds(1100));
  require(cmd.control && !cmd.shoot, "latch_switch engages");
  require_near(cmd.yaw, 160.0 * deg2rad, 1e-6, "switch latched world yaw");

  omniperception::DetectionResult dr_empty;
  cmd = holder.latch_switch(dr_empty, 100.0 * deg2rad, t0 + milliseconds(1400));
  require(cmd.control, "empty subsequent switch_target keeps latched world yaw");
  require_near(cmd.yaw, 160.0 * deg2rad, 1e-6, "latched switch yaw stays 160 deg");

  holder.clear();
  cmd = holder.current(t0 + milliseconds(1450));
  require(!cmd.control, "clear() immediately cancels search hold");

  // 9. Relative Big-Yaw search & switching modes output delta_yaw/delta_pitch directly (mode=3).
  omniperception::SearchHoldConfig rel_cfg;
  rel_cfg.hold_time_s = 0.5;
  rel_cfg.switch_hold_time_s = 1.5;
  rel_cfg.max_age_s = 0.3;
  rel_cfg.refresh_angle_rad = 60.0 * deg2rad;
  omniperception::SearchTargetHolder rel_holder(rel_cfg);

  const auto tr0 = steady_clock::time_point(seconds(200));
  omniperception::DetectionResult rel_left;
  rel_left.timestamp = tr0;
  rel_left.delta_yaw = 90.0 * deg2rad;
  rel_left.delta_pitch = -5.0 * deg2rad;
  rel_left.armors.push_back(
    make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.5, 0.5, auto_aim::ArmorPriority::first));

  cmd = rel_holder.update_lost_relative({rel_left}, tr0);
  require(cmd.control && !cmd.shoot, "relative lost engages control without firing (mode=3)");
  require_near(cmd.yaw, 90.0 * deg2rad, 1e-6, "relative yaw equals big-yaw delta_yaw (+90 deg)");
  require_near(cmd.pitch, -5.0 * deg2rad, 1e-6, "relative pitch equals big-yaw delta_pitch (-5 deg)");

  // Empty poll within hold_time maintains held angle under mode=3
  cmd = rel_holder.update_lost_relative({}, tr0 + milliseconds(50));
  require(cmd.control && !cmd.shoot, "relative hold active across empty poll");
  require_near(cmd.yaw, 90.0 * deg2rad, 1e-6, "relative yaw held across empty poll");

  // Next frame as Big Yaw closes gap (90 -> 60 deg, within 60 deg refresh_angle) updates relative yaw
  omniperception::DetectionResult rel_closer = rel_left;
  rel_closer.timestamp = tr0 + milliseconds(100);
  rel_closer.delta_yaw = 60.0 * deg2rad;
  cmd = rel_holder.update_lost_relative({rel_closer}, tr0 + milliseconds(100));
  require(cmd.control && !cmd.shoot, "closer aux detection keeps mode=3 active");
  require_near(cmd.yaw, 60.0 * deg2rad, 1e-6, "relative yaw updates when target moves closer");

  // Equal-priority opposite-side target (-90 deg) is rejected (anti ping-pong)
  omniperception::DetectionResult rel_opp = rel_left;
  rel_opp.timestamp = tr0 + milliseconds(150);
  rel_opp.delta_yaw = -90.0 * deg2rad;
  cmd = rel_holder.update_lost_relative({rel_opp}, tr0 + milliseconds(150));
  require(cmd.control && !cmd.shoot, "hold stays active when rejecting opposite-side");
  require_near(cmd.yaw, 60.0 * deg2rad, 1e-6, "opposite-side equal-priority rejected in relative mode");

  // Hold expiry (> 0.5s after t=100ms) drops to control=false (mode=0)
  cmd = rel_holder.update_lost_relative({}, tr0 + milliseconds(650));
  require(!cmd.control, "expired relative hold drops to mode=0");

  // Higher-priority target preempts immediately
  omniperception::DetectionResult rel_hi;
  rel_hi.timestamp = tr0 + milliseconds(760);
  rel_hi.delta_yaw = -135.0 * deg2rad;
  rel_hi.delta_pitch = 3.0 * deg2rad;
  rel_hi.armors.push_back(
    make_armor(auto_aim::Color::blue, auto_aim::ArmorName::one, 0.5, 0.5, auto_aim::ArmorPriority::first));
  rel_holder.clear();
  omniperception::DetectionResult rel_low = rel_left;
  rel_low.timestamp = tr0 + milliseconds(750);
  rel_low.delta_yaw = 45.0 * deg2rad;
  rel_low.armors.front().priority = auto_aim::ArmorPriority::third;
  cmd = rel_holder.update_lost_relative({rel_low}, tr0 + milliseconds(750));
  require(cmd.control && !cmd.shoot, "low-priority relative search engages");
  require_near(cmd.yaw, 45.0 * deg2rad, 1e-6, "low-priority relative yaw == 45 deg");
  cmd = rel_holder.update_lost_relative({rel_hi}, tr0 + milliseconds(760));
  require(cmd.control && !cmd.shoot, "higher-priority preemption keeps control");
  require_near(cmd.yaw, -135.0 * deg2rad, 1e-6, "higher-priority preempts relative search");

  // Stale & NaN fail safe
  omniperception::DetectionResult rel_nan = rel_hi;
  rel_nan.timestamp = tr0 + milliseconds(1300);
  rel_nan.delta_yaw = std::numeric_limits<double>::quiet_NaN();
  rel_holder.clear();
  cmd = rel_holder.update_lost_relative({rel_nan}, tr0 + milliseconds(1300));
  require(!cmd.control, "NaN relative delta_yaw fails safe");

  omniperception::DetectionResult rel_stale = rel_hi;
  rel_stale.timestamp = tr0 + milliseconds(700);
  cmd = rel_holder.update_lost_relative({rel_stale}, tr0 + milliseconds(1400));
  require(!cmd.control, "stale relative detection ignored");

  // latch_switch_relative outputs exact relative delta_yaw/delta_pitch across empty follow-ups, clears cleanly
  omniperception::DetectionResult rel_sw;
  rel_sw.delta_yaw = -135.0 * deg2rad;
  rel_sw.delta_pitch = 4.0 * deg2rad;
  rel_sw.armors.push_back(
    make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.5, 0.5, auto_aim::ArmorPriority::first));
  cmd = rel_holder.latch_switch_relative(rel_sw, tr0 + milliseconds(1450));
  require(cmd.control && !cmd.shoot, "latch_switch_relative engages");
  require_near(cmd.yaw, -135.0 * deg2rad, 1e-6, "latch_switch_relative outputs delta_yaw");
  require_near(cmd.pitch, 4.0 * deg2rad, 1e-6, "latch_switch_relative outputs delta_pitch");

  omniperception::DetectionResult rel_sw_empty;
  cmd = rel_holder.latch_switch_relative(rel_sw_empty, tr0 + milliseconds(1500));
  require(cmd.control && !cmd.shoot, "latch_switch_relative holds across empty follow-up");
  require_near(cmd.yaw, -135.0 * deg2rad, 1e-6, "latch_switch_relative held yaw preserved");

  rel_holder.clear();
  require(!rel_holder.current(tr0 + milliseconds(1510)).control, "relative clear() drops control");
}

void test_split_detector_configs()
{
  namespace fs = std::filesystem;

  // 1. Production rk3588_sentry.yaml loads both main_rm_detector and omni_rm_detector
  if (fs::is_regular_file("configs/rk3588_sentry.yaml")) {
    const auto main_cfg = rm_detector::load_config("configs/rk3588_sentry.yaml", "main_rm_detector");
    const auto omni_cfg = rm_detector::load_config("configs/rk3588_sentry.yaml", "omni_rm_detector");
    require(main_cfg.binary_thres > 0 && omni_cfg.binary_thres > 0, "sentry split configs load");
  }

  // 2. Separate values are preserved independently
  const fs::path split_cfg = fs::temp_directory_path() / "rm_det_split_test.yaml";
  {
    std::ofstream out(split_cfg);
    out << "enemy_color: blue\n"
        << "main_rm_detector:\n"
        << "  binary_thres: 95\n"
        << "  classifier_threshold: 0.75\n"
        << "omni_rm_detector:\n"
        << "  binary_thres: 55\n"
        << "  classifier_threshold: 0.45\n";
  }
  {
    const auto main_cfg = rm_detector::load_config(split_cfg.string(), "main_rm_detector");
    const auto omni_cfg = rm_detector::load_config(split_cfg.string(), "omni_rm_detector");
    require(main_cfg.binary_thres == 95, "main_rm_detector binary_thres == 95");
    require_near(main_cfg.classifier_threshold, 0.75, 1e-6, "main_rm_detector classifier_threshold");
    require(omni_cfg.binary_thres == 55, "omni_rm_detector binary_thres == 55");
    require_near(omni_cfg.classifier_threshold, 0.45, 1e-6, "omni_rm_detector classifier_threshold");
  }

  // 3. Legacy single rm_detector fallback works for omni_rm_detector
  const fs::path legacy_cfg = fs::temp_directory_path() / "rm_det_legacy_test.yaml";
  {
    std::ofstream out(legacy_cfg);
    out << "enemy_color: red\n"
        << "rm_detector:\n"
        << "  binary_thres: 68\n"
        << "  classifier_threshold: 0.62\n";
  }
  {
    const auto cfg = rm_detector::load_config(legacy_cfg.string(), "omni_rm_detector");
    require(cfg.binary_thres == 68, "legacy rm_detector fallback binary_thres");
    require(cfg.detect_color == rm_detector::Color::red, "legacy enemy_color fallback");
  }

  // 4. Defining both main_rm_detector and legacy rm_detector must throw
  const fs::path ambig_cfg = fs::temp_directory_path() / "rm_det_ambig_test.yaml";
  {
    std::ofstream out(ambig_cfg);
    out << "enemy_color: blue\n"
        << "main_rm_detector:\n  binary_thres: 90\n"
        << "rm_detector:\n  binary_thres: 70\n";
  }
  bool threw_ambig = false;
  try {
    (void)rm_detector::load_config(ambig_cfg.string(), "main_rm_detector");
  } catch (const std::invalid_argument &) {
    threw_ambig = true;
  }
  require(threw_ambig, "ambiguous main_rm_detector + rm_detector throws");

  // 5. Missing both omni_rm_detector and legacy rm_detector must throw
  const fs::path missing_cfg = fs::temp_directory_path() / "rm_det_missing_test.yaml";
  {
    std::ofstream out(missing_cfg);
    out << "enemy_color: blue\n"
        << "main_rm_detector:\n  binary_thres: 90\n";
  }
  bool threw_missing = false;
  try {
    (void)rm_detector::load_config(missing_cfg.string(), "omni_rm_detector");
  } catch (const std::invalid_argument &) {
    threw_missing = true;
  }
  require(threw_missing, "missing omni_rm_detector and rm_detector throws");

  fs::remove(split_cfg);
  fs::remove(legacy_cfg);
  fs::remove(ambig_cfg);
  fs::remove(missing_cfg);
}

int run_unit_tests()
{
  namespace fs = std::filesystem;
  const fs::path tmp_cfg = fs::temp_directory_path() / "omniperception_unit_test.yaml";
  {
    std::ofstream out(tmp_cfg);
    out << "enemy_color: blue\n"
        << "image_width: 1600\n"
        << "image_height: 1300\n"
        << "fov_h: 57.7\n"
        << "fov_v: 56.7\n"
        << "new_fov_h: 27.0\n"
        << "new_fov_v: 40.9\n"
        << "mode: 1\n"
        << "omniperception:\n"
        << "  opencv_num_threads: 1\n"
        << "  cpu_cores: [4, 5, 6, 7]\n"
        << "  queue_size: 10\n"
        << "  read_timeout_ms: 100\n"
        << "rm_detector:\n"
        << "  binary_thres: 80\n"
        << "  model_path: " << (fs::current_path() / "assets/rm_detector/mlp.onnx").string() << "\n"
        << "  label_path: " << (fs::current_path() / "assets/rm_detector/label.txt").string() << "\n";
  }

  // 1. Decider::sort must safely drop entries whose armors all get filtered out.
  omniperception::Decider decider(tmp_cfg.string());
  decider.get_invincible_armor({1});  // ArmorName::one

  omniperception::DetectionResult filtered_out;
  filtered_out.armors.push_back(make_armor(auto_aim::Color::red, auto_aim::ArmorName::three, 0.5));
  filtered_out.armors.push_back(make_armor(auto_aim::Color::blue, auto_aim::ArmorName::one, 0.5));
  filtered_out.delta_yaw = 0.0;
  filtered_out.delta_pitch = 0.0;

  omniperception::DetectionResult lower_prio;
  lower_prio.armors.push_back(make_armor(auto_aim::Color::blue, auto_aim::ArmorName::two, 0.5));
  auto da2 = decider.delta_angle(lower_prio.armors, "right");
  lower_prio.delta_yaw = da2[0] / 57.3;
  lower_prio.delta_pitch = da2[1] / 57.3;

  omniperception::DetectionResult higher_prio;
  higher_prio.armors.push_back(make_armor(auto_aim::Color::blue, auto_aim::ArmorName::three, 0.5));
  auto da1 = decider.delta_angle(higher_prio.armors, "left");
  higher_prio.delta_yaw = da1[0] / 57.3;
  higher_prio.delta_pitch = da1[1] / 57.3;

  std::vector<omniperception::DetectionResult> q = {filtered_out, lower_prio, higher_prio};
  decider.sort(q);
  if (q.size() != 2) {
    std::cerr << "FAIL: expected 2 valid entries after sort, got " << q.size() << "\n";
    return 1;
  }
  if (q.front().armors.front().name != auto_aim::ArmorName::three) {
    std::cerr << "FAIL: expected ArmorName::three first after sort\n";
    return 1;
  }
  const auto cmd = decider.decide(q);
  if (!cmd.control || std::abs(cmd.yaw - (62.0 / 57.3)) > 1e-4) {
    std::cerr << "FAIL: unexpected Decider::decide output\n";
    return 1;
  }

  // 2. Perceptron must fail explicitly on all-null cameras or invalid cpu_cores length.
  bool threw_null = false;
  try {
    omniperception::Perceptron p(nullptr, nullptr, nullptr, nullptr, tmp_cfg.string());
  } catch (const std::invalid_argument &) {
    threw_null = true;
  }
  if (!threw_null) {
    std::cerr << "FAIL: Perceptron accepted four null camera pointers\n";
    return 1;
  }

  const fs::path bad_cfg = fs::temp_directory_path() / "omniperception_bad_cores.yaml";
  {
    std::ofstream out(bad_cfg);
    out << "enemy_color: blue\n"
        << "image_width: 1600\n"
        << "image_height: 1300\n"
        << "fov_h: 57.7\n"
        << "fov_v: 56.7\n"
        << "new_fov_h: 27.0\n"
        << "new_fov_v: 40.9\n"
        << "mode: 1\n"
        << "omniperception:\n"
        << "  cpu_cores: [4, 5]\n";
  }
  bool threw_cores = false;
  try {
    omniperception::Perceptron p(nullptr, nullptr, nullptr, nullptr, bad_cfg.string());
  } catch (const std::invalid_argument &) {
    threw_cores = true;
  }
  fs::remove(tmp_cfg);
  fs::remove(bad_cfg);
  if (!threw_cores) {
    std::cerr << "FAIL: Perceptron accepted invalid cpu_cores length\n";
    return 1;
  }

  test_four_camera_geometry_and_sort();
  test_search_target_holder();
  test_split_detector_configs();

  std::cout << "[PASS] omniperception_rm_detector_test unit checks\n";
  return 0;
}
}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, kKeys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  if (cli.has("unit-test")) {
    return run_unit_tests();
  }

  const auto config_path = cli.get<std::string>(0);
  const int duration_sec = cli.get<int>("duration");

  tools::Exiter exiter;

  try {
    // Mirrors src/sentry_multithread.cpp ownership and wiring:
    // USBCameraGroup -> Decider + Perceptron -> get_detection_queue -> sort -> decide
    io::USBCameraGroup usb_cameras({"video0", "video2", "video4", "video6"}, config_path);
    auto & usbcam1 = usb_cameras.at(0);
    auto & usbcam2 = usb_cameras.at(1);
    auto & usbcam3 = usb_cameras.at(2);
    auto & usbcam4 = usb_cameras.at(3);

    omniperception::Decider decider(config_path);
    omniperception::Perceptron perceptron(&usbcam1, &usbcam2, &usbcam3, &usbcam4, config_path);

    const auto start = std::chrono::steady_clock::now();
    auto last_report = start;
    size_t non_empty_batches = 0;
    size_t results_seen = 0;
    size_t armors_seen = 0;
    size_t valid_commands = 0;

    while (!exiter.exit()) {
      auto detection_queue = perceptron.get_detection_queue();
      if (!detection_queue.empty()) {
        ++non_empty_batches;
        results_seen += detection_queue.size();
        for (const auto & dr : detection_queue) armors_seen += dr.armors.size();

        decider.sort(detection_queue);
        const io::Command command = decider.decide(detection_queue);
        if (command.control) {
          ++valid_commands;
        }
      }

      const auto now = std::chrono::steady_clock::now();
      if (duration_sec > 0 &&
          std::chrono::duration<double>(now - start).count() >= static_cast<double>(duration_sec)) {
        break;
      }

      if (std::chrono::duration<double>(now - last_report).count() >= 1.0) {
        tools::logger()->info(
          "omni_entry: batches={} results={} armors={} commands={} cv_threads={}",
          non_empty_batches, results_seen, armors_seen, valid_commands, cv::getNumThreads());
        last_report = now;
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    tools::logger()->info(
      "omni_entry summary: batches={} results={} armors={} commands={} cv_threads={}",
      non_empty_batches, results_seen, armors_seen, valid_commands, cv::getNumThreads());
  } catch (const std::exception & e) {
    tools::logger()->error("omniperception_rm_detector_test failed: {}", e.what());
    return 1;
  }

  return 0;
}
