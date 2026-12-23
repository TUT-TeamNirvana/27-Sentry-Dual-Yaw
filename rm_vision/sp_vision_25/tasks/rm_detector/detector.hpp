// Copyright 2022 Chen Jun
// Licensed under the MIT License.
// Adapted for sp_vision_25 (no ROS dependency, BGR input). See THIRD_PARTY.md.

#ifndef RM_DETECTOR__DETECTOR_HPP_
#define RM_DETECTOR__DETECTOR_HPP_

#include <opencv2/core.hpp>

#include <memory>
#include <string>
#include <vector>

#include "tasks/rm_detector/armor.hpp"
#include "tasks/rm_detector/number_classifier.hpp"

namespace rm_detector
{
struct DetectorConfig;

class Detector
{
public:
  struct LightParams
  {
    // width / height
    double min_ratio = 0.1;
    double max_ratio = 0.4;
    // vertical angle (degrees)
    double max_angle = 40.0;
  };

  struct ArmorParams
  {
    double min_light_ratio = 0.7;
    // light pairs distance (in unit of average light length)
    double min_small_center_distance = 0.8;
    double max_small_center_distance = 3.2;
    double min_large_center_distance = 3.2;
    double max_large_center_distance = 5.5;
    // horizontal angle (degrees)
    double max_angle = 35.0;
  };

  Detector(const int & bin_thres, const int & color, const LightParams & l, const ArmorParams & a);
  explicit Detector(const DetectorConfig & config);
  explicit Detector(const std::string & config_path);

  // Expects BGR (CV_8UC3) image. Input is read-only (safe for DMA views).
  std::vector<Armor> detect(const cv::Mat & bgr_img);

  void set_detect_color(Color color) { detect_color = static_cast<int>(color); }
  Color get_detect_color() const { return detect_color == RED ? Color::red : Color::blue; }

  cv::Mat preprocessImage(const cv::Mat & bgr_img);
  std::vector<Light> findLights(const cv::Mat & bgr_img, const cv::Mat & binary_img);
  std::vector<Armor> matchLights(const std::vector<Light> & lights);

  // For debug usage
  cv::Mat getAllNumbersImage() const;
  void drawResults(cv::Mat & bgr_img) const;
  const cv::Mat & binary() const { return binary_img; }
  const std::vector<Light> & lights() const { return lights_; }
  const std::vector<Armor> & armors() const { return armors_; }

  int binary_thres;
  int detect_color;
  LightParams l;
  ArmorParams a;

  std::unique_ptr<NumberClassifier> classifier;

  // Debug data (plain C++ structs, replacing auto_aim_interfaces ROS messages)
  cv::Mat binary_img;
  std::vector<DebugLight> debug_lights;
  std::vector<DebugArmor> debug_armors;

private:
  bool isLight(const Light & possible_light);
  bool containLight(
    const Light & light_1, const Light & light_2, const std::vector<Light> & lights) const;
  ArmorType isArmor(const Light & light_1, const Light & light_2);

  std::vector<Light> lights_;
  std::vector<Armor> armors_;
};

}  // namespace rm_detector

#endif  // RM_DETECTOR__DETECTOR_HPP_
