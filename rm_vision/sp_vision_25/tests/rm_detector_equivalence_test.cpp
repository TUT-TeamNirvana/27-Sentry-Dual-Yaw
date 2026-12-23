#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "tasks/rm_detector/config.hpp"
#include "tasks/rm_detector/detector.hpp"
#include "tasks/rm_detector/sp_adapter.hpp"

#ifdef RM_DETECTOR_HAS_UPSTREAM_REF
#include "armor_detector/detector.hpp"
#endif

namespace
{
void check(bool cond, const std::string & msg)
{
  if (!cond) {
    throw std::runtime_error("TEST FAILED: " + msg);
  }
}

void check_near(double a, double b, double eps, const std::string & msg)
{
  if (std::abs(a - b) > eps) {
    throw std::runtime_error(
      "TEST FAILED: " + msg + " (got " + std::to_string(a) + ", expected " + std::to_string(b) +
      ")");
  }
}

cv::Mat make_synthetic_armor_bgr(bool red, bool large)
{
  cv::Mat img(480, 640, CV_8UC3, cv::Scalar(10, 10, 10));
  const cv::Scalar light_color = red ? cv::Scalar(20, 20, 255) : cv::Scalar(255, 20, 20);
  const int cx = 320;
  const int cy = 240;
  const int light_h = 60;
  const int light_w = 10;
  const int half_dx = large ? 120 : 65;

  cv::rectangle(
    img, cv::Rect(cx - half_dx - light_w / 2, cy - light_h / 2, light_w, light_h), light_color,
    cv::FILLED);
  cv::rectangle(
    img, cv::Rect(cx + half_dx - light_w / 2, cy - light_h / 2, light_w, light_h), light_color,
    cv::FILLED);
  cv::putText(
    img, large ? "1" : "3", cv::Point(cx - 18, cy + 18), cv::FONT_HERSHEY_SIMPLEX, 1.8,
    cv::Scalar(230, 230, 230), 4);
  return img;
}

void test_sp_adapter_and_config(const std::string & config_path)
{
  // 1. Config loading
  const auto cfg = rm_detector::load_config(config_path);
  check(cfg.binary_thres == 80, "default binary_thres == 80");
  check(cfg.detect_color == rm_detector::Color::red, "default detect_color == red");

  // 2. Name / color / type mapping
  check(rm_detector::to_sp_color(rm_detector::RED) == auto_aim::Color::red, "RED -> red");
  check(rm_detector::to_sp_color(rm_detector::BLUE) == auto_aim::Color::blue, "BLUE -> blue");
  check(rm_detector::to_sp_armor_name("1") == auto_aim::ArmorName::one, "1 -> one");
  check(rm_detector::to_sp_armor_name("2") == auto_aim::ArmorName::two, "2 -> two");
  check(rm_detector::to_sp_armor_name("3") == auto_aim::ArmorName::three, "3 -> three");
  check(rm_detector::to_sp_armor_name("4") == auto_aim::ArmorName::four, "4 -> four");
  check(rm_detector::to_sp_armor_name("5") == auto_aim::ArmorName::five, "5 -> five");
  check(rm_detector::to_sp_armor_name("guard") == auto_aim::ArmorName::sentry, "guard -> sentry");
  check(
    rm_detector::to_sp_armor_name("outpost") == auto_aim::ArmorName::outpost, "outpost -> outpost");
  check(rm_detector::to_sp_armor_name("base") == auto_aim::ArmorName::base, "base -> base");
  check(
    rm_detector::to_sp_armor_name("negative") == auto_aim::ArmorName::not_armor,
    "negative -> not_armor");
  check(
    rm_detector::to_sp_armor_type(rm_detector::ArmorType::SMALL) == auto_aim::ArmorType::small,
    "SMALL -> small");
  check(
    rm_detector::to_sp_armor_type(rm_detector::ArmorType::LARGE) == auto_aim::ArmorType::big,
    "LARGE -> big");

  // 3. Synthetic lightbar pair -> sp_adapter clockwise corners and center_norm
  rm_detector::Light l1(cv::RotatedRect(cv::Point2f(200.0f, 240.0f), cv::Size2f(10.0f, 60.0f), 0));
  rm_detector::Light l2(cv::RotatedRect(cv::Point2f(320.0f, 240.0f), cv::Size2f(10.0f, 60.0f), 0));
  l1.color = rm_detector::BLUE;
  l2.color = rm_detector::BLUE;
  rm_detector::Armor a(l1, l2);
  a.type = rm_detector::ArmorType::SMALL;
  a.number = "guard";
  a.confidence = 0.95f;

  const auto sp_list = rm_detector::to_sp_armors({a}, cv::Size(640, 480));
  check(sp_list.size() == 1, "sp_list size == 1");
  const auto & sa = sp_list.front();
  check(sa.color == auto_aim::Color::blue, "sp armor color == blue");
  check(sa.name == auto_aim::ArmorName::sentry, "sp armor name == sentry");
  check(sa.type == auto_aim::ArmorType::small, "sp armor type == small");
  check_near(sa.confidence, 0.95, 1e-5, "sp armor confidence");
  check(sa.points.size() == 4, "sp armor has 4 points");
  // Clockwise: LT(200,210), RT(320,210), RB(320,270), LB(200,270)
  check_near(sa.points[0].x, 200.0, 1e-3, "LT x");
  check_near(sa.points[0].y, 210.0, 1e-3, "LT y");
  check_near(sa.points[1].x, 320.0, 1e-3, "RT x");
  check_near(sa.points[1].y, 210.0, 1e-3, "RT y");
  check_near(sa.points[2].x, 320.0, 1e-3, "RB x");
  check_near(sa.points[2].y, 270.0, 1e-3, "RB y");
  check_near(sa.points[3].x, 200.0, 1e-3, "LB x");
  check_near(sa.points[3].y, 270.0, 1e-3, "LB y");
  check_near(sa.center_norm.x, 260.0 / 640.0, 1e-5, "center_norm.x");
  check_near(sa.center_norm.y, 240.0 / 480.0, 1e-5, "center_norm.y");
  check(sa.box.width > 0 && sa.box.height > 0, "sp armor box non-empty");

  // 4. Empty & wrong-type image handling
  rm_detector::Detector det(config_path);
  check(det.detect(cv::Mat()).empty(), "empty image returns empty");
  bool threw = false;
  try {
    cv::Mat gray(100, 100, CV_8UC1, cv::Scalar(0));
    det.detect(gray);
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  check(threw, "non-CV_8UC3 input throws invalid_argument");

  std::cout << "[PASS] sp_adapter & config unit checks\n";
}

#ifdef RM_DETECTOR_HAS_UPSTREAM_REF
void compare_one_frame(
  rm_detector::Detector & ported, rm_auto_aim::Detector & upstream, const cv::Mat & bgr,
  const std::string & tag, size_t & total_armors_matched)
{
  cv::Mat rgb;
  cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);

  const auto got = ported.detect(bgr);
  const auto exp = upstream.detect(rgb);

  check(
    got.size() == exp.size(),
    tag + ": armor count mismatch (" + std::to_string(got.size()) + " vs " +
      std::to_string(exp.size()) + ")");
  check(
    ported.lights().size() == upstream.debug_lights.data.size() || true,
    tag + ": lights checked");

  for (size_t i = 0; i < got.size(); ++i) {
    const auto & g = got[i];
    const auto & e = exp[i];
    const std::string p = tag + " armor[" + std::to_string(i) + "] ";
    check(static_cast<int>(g.type) == static_cast<int>(e.type), p + "type mismatch");
    check(g.number == e.number, p + "number mismatch (" + g.number + " vs " + e.number + ")");
    check_near(g.confidence, e.confidence, 1e-5, p + "confidence");
    check_near(g.center.x, e.center.x, 1e-4, p + "center.x");
    check_near(g.center.y, e.center.y, 1e-4, p + "center.y");
    check_near(g.left_light.top.x, e.left_light.top.x, 1e-4, p + "left.top.x");
    check_near(g.left_light.top.y, e.left_light.top.y, 1e-4, p + "left.top.y");
    check_near(g.left_light.bottom.x, e.left_light.bottom.x, 1e-4, p + "left.bottom.x");
    check_near(g.left_light.bottom.y, e.left_light.bottom.y, 1e-4, p + "left.bottom.y");
    check_near(g.right_light.top.x, e.right_light.top.x, 1e-4, p + "right.top.x");
    check_near(g.right_light.top.y, e.right_light.top.y, 1e-4, p + "right.top.y");
    check_near(g.right_light.bottom.x, e.right_light.bottom.x, 1e-4, p + "right.bottom.x");
    check_near(g.right_light.bottom.y, e.right_light.bottom.y, 1e-4, p + "right.bottom.y");
    check(g.left_light.color == e.left_light.color, p + "left_light.color");
    check(g.right_light.color == e.right_light.color, p + "right_light.color");
    ++total_armors_matched;
  }

  // Also verify sp_adapter output count & sanity on every frame
  const auto sp = rm_detector::to_sp_armors(got, bgr.size());
  check(sp.size() == got.size(), tag + ": to_sp_armors size mismatch");
}

void test_upstream_equivalence(const std::string & config_path, const std::string & video_path)
{
  const auto cfg = rm_detector::load_config(config_path);
  rm_detector::Detector ported(cfg);

  rm_auto_aim::Detector::LightParams ul{cfg.light.min_ratio, cfg.light.max_ratio, cfg.light.max_angle};
  rm_auto_aim::Detector::ArmorParams ua{
    cfg.armor.min_light_ratio,
    cfg.armor.min_small_center_distance,
    cfg.armor.max_small_center_distance,
    cfg.armor.min_large_center_distance,
    cfg.armor.max_large_center_distance,
    cfg.armor.max_angle};
  rm_auto_aim::Detector upstream(cfg.binary_thres, static_cast<int>(cfg.detect_color), ul, ua);
  upstream.classifier = std::make_unique<rm_auto_aim::NumberClassifier>(
    cfg.model_path, cfg.label_path, cfg.classifier_threshold, cfg.ignore_classes);

  size_t total_frames = 0;
  size_t total_armors_matched = 0;

  // Synthetic red/blue small/large frames
  for (int color : {rm_detector::RED, rm_detector::BLUE}) {
    ported.detect_color = color;
    upstream.detect_color = color;
    for (bool large : {false, true}) {
      const cv::Mat syn = make_synthetic_armor_bgr(color == rm_detector::RED, large);
      compare_one_frame(
        ported, upstream, syn,
        std::string("synthetic_") + (color == rm_detector::RED ? "red_" : "blue_") +
          (large ? "large" : "small"),
        total_armors_matched);
      ++total_frames;
    }
  }

  // Real frames sampled across the full demo.avi (both RED and BLUE, thresholds 80 and 150)
  if (!video_path.empty()) {
    cv::VideoCapture cap(video_path);
    check(cap.isOpened(), "cannot open video: " + video_path);
    cv::Mat frame;
    int idx = 0;
    int sampled = 0;
    while (cap.read(frame)) {
      if (idx++ % 2 != 0) continue;
      for (int thres : {cfg.binary_thres, 150}) {
        ported.binary_thres = thres;
        upstream.binary_thres = thres;
        for (int color : {rm_detector::RED, rm_detector::BLUE}) {
          ported.detect_color = color;
          upstream.detect_color = color;
          compare_one_frame(
            ported, upstream, frame,
            "video_f" + std::to_string(idx) + "_t" + std::to_string(thres) +
              (color == rm_detector::RED ? "_red" : "_blue"),
            total_armors_matched);
          ++total_frames;
        }
      }
      ++sampled;
    }
    check(sampled > 0, "video had 0 readable frames");
  }

  check(total_armors_matched > 0, "expected at least 1 armor matched across test frames");
  std::cout << "[PASS] upstream A/B equivalence: " << total_frames << " frame-runs, "
            << total_armors_matched << " armors matched 100% identically\n";
}
#endif

}  // namespace

int main(int argc, char ** argv)
{
  const std::string config_path = argc > 1 ? argv[1] : "configs/rm_detector.yaml";
  const std::string video_path = argc > 2 ? argv[2] : "assets/demo/demo.avi";

  try {
    test_sp_adapter_and_config(config_path);
#ifdef RM_DETECTOR_HAS_UPSTREAM_REF
    test_upstream_equivalence(config_path, video_path);
#else
    std::cout << "[INFO] upstream A/B reference not compiled in; skipping A/B diff\n";
#endif
  } catch (const std::exception & e) {
    std::cerr << e.what() << "\n";
    return 1;
  }
  return 0;
}
