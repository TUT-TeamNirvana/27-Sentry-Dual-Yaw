// Copyright (c) 2022 ChenJun
// Licensed under the MIT License.
// Adapted for sp_vision_25 (no ROS dependency, BGR input). See THIRD_PARTY.md.

#include "tasks/rm_detector/detector.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "tasks/rm_detector/config.hpp"

namespace rm_detector
{
Detector::Detector(
  const int & bin_thres, const int & color, const LightParams & l, const ArmorParams & a)
: binary_thres(bin_thres), detect_color(color), l(l), a(a)
{
}

Detector::Detector(const DetectorConfig & config)
: binary_thres(config.binary_thres),
  detect_color(static_cast<int>(config.detect_color)),
  l(config.light),
  a(config.armor)
{
  classifier = std::make_unique<NumberClassifier>(
    config.model_path, config.label_path, config.classifier_threshold, config.ignore_classes,
    config.number_binary_thres);
}

Detector::Detector(const std::string & config_path) : Detector(load_config(config_path)) {}

std::vector<Armor> Detector::detect(const cv::Mat & bgr_img)
{
  if (bgr_img.empty()) {
    lights_.clear();
    armors_.clear();
    debug_lights.clear();
    debug_armors.clear();
    return {};
  }
  if (bgr_img.type() != CV_8UC3) {
    throw std::invalid_argument("rm_detector::Detector::detect expects CV_8UC3 BGR image");
  }

  binary_img = preprocessImage(bgr_img);
  lights_ = findLights(bgr_img, binary_img);
  armors_ = matchLights(lights_);

  if (!armors_.empty() && classifier) {
    classifier->extractNumbers(bgr_img, armors_);
    classifier->classify(armors_);
  }

  return armors_;
}

cv::Mat Detector::preprocessImage(const cv::Mat & bgr_img)
{
  cv::Mat gray_img;
  cv::cvtColor(bgr_img, gray_img, cv::COLOR_BGR2GRAY);

  cv::Mat binary;
  cv::threshold(gray_img, binary, binary_thres, 255, cv::THRESH_BINARY);

  return binary;
}

std::vector<Light> Detector::findLights(const cv::Mat & bgr_img, const cv::Mat & binary)
{
  using std::vector;
  vector<vector<cv::Point>> contours;
  vector<cv::Vec4i> hierarchy;
  cv::findContours(binary, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  vector<Light> lights;
  this->debug_lights.clear();
  cv::Mat contour_mask;

  for (size_t contour_idx = 0; contour_idx < contours.size(); ++contour_idx) {
    const auto & contour = contours[contour_idx];
    if (contour.size() < 5) continue;

    auto r_rect = cv::minAreaRect(contour);
    auto light = Light(r_rect);

    if (isLight(light)) {
      auto rect = light.boundingRect();
      if (  // Avoid assertion failed
        0 <= rect.x && 0 <= rect.width && rect.x + rect.width <= bgr_img.cols && 0 <= rect.y &&
        0 <= rect.height && rect.y + rect.height <= bgr_img.rows && rect.width > 0 &&
        rect.height > 0) {
        contour_mask.create(rect.size(), CV_8UC1);
        contour_mask.setTo(0);
        cv::drawContours(
          contour_mask, contours, static_cast<int>(contour_idx), cv::Scalar(255), cv::FILLED,
          cv::LINE_8, cv::noArray(), INT_MAX, -rect.tl());

        int64_t sum_r = 0, sum_b = 0;
        const auto roi = bgr_img(rect);
        // Rasterized contour mask avoids O(area * vertices) pointPolygonTest per pixel.
        for (int i = 0; i < roi.rows; i++) {
          const auto * mask_row = contour_mask.ptr<uint8_t>(i);
          const auto * bgr_row = roi.ptr<cv::Vec3b>(i);
          for (int j = 0; j < roi.cols; j++) {
            if (mask_row[j]) {
              sum_b += bgr_row[j][0];
              sum_r += bgr_row[j][2];
            }
          }
        }
        // Sum of red pixels > sum of blue pixels ?
        light.color = sum_r > sum_b ? RED : BLUE;
        lights.emplace_back(light);
      }
    }
  }

  return lights;
}

bool Detector::isLight(const Light & light)
{
  // The ratio of light (short side / long side)
  float ratio = static_cast<float>(light.width / light.length);
  bool ratio_ok = l.min_ratio < ratio && ratio < l.max_ratio;

  bool angle_ok = light.tilt_angle < l.max_angle;

  bool is_light = ratio_ok && angle_ok;

  // Fill in debug information
  DebugLight light_data;
  light_data.center_x = static_cast<int>(light.center.x);
  light_data.ratio = ratio;
  light_data.angle = light.tilt_angle;
  light_data.is_light = is_light;
  this->debug_lights.emplace_back(light_data);

  return is_light;
}

std::vector<Armor> Detector::matchLights(const std::vector<Light> & lights)
{
  std::vector<Armor> armors;
  this->debug_armors.clear();

  // Loop all the pairing of lights
  for (auto light_1 = lights.begin(); light_1 != lights.end(); light_1++) {
    for (auto light_2 = light_1 + 1; light_2 != lights.end(); light_2++) {
      if (light_1->color != detect_color || light_2->color != detect_color) continue;

      if (containLight(*light_1, *light_2, lights)) {
        continue;
      }

      auto type = isArmor(*light_1, *light_2);
      if (type != ArmorType::INVALID) {
        auto armor = Armor(*light_1, *light_2);
        armor.type = type;
        armors.emplace_back(armor);
      }
    }
  }

  return armors;
}

// Check if there is another light in the boundingRect formed by the 2 lights
bool Detector::containLight(
  const Light & light_1, const Light & light_2, const std::vector<Light> & lights) const
{
  auto points = std::vector<cv::Point2f>{light_1.top, light_1.bottom, light_2.top, light_2.bottom};
  auto bounding_rect = cv::boundingRect(points);

  for (const auto & test_light : lights) {
    if (test_light.center == light_1.center || test_light.center == light_2.center) continue;

    if (
      bounding_rect.contains(test_light.top) || bounding_rect.contains(test_light.bottom) ||
      bounding_rect.contains(test_light.center)) {
      return true;
    }
  }

  return false;
}

ArmorType Detector::isArmor(const Light & light_1, const Light & light_2)
{
  // Ratio of the length of 2 lights (short side / long side)
  float light_length_ratio = static_cast<float>(
    light_1.length < light_2.length ? light_1.length / light_2.length
                                    : light_2.length / light_1.length);
  bool light_ratio_ok = light_length_ratio > a.min_light_ratio;

  // Distance between the center of 2 lights (unit : light length)
  float avg_light_length = static_cast<float>((light_1.length + light_2.length) / 2.0);
  float center_distance = static_cast<float>(cv::norm(light_1.center - light_2.center)) / avg_light_length;
  bool center_distance_ok = (a.min_small_center_distance <= center_distance &&
                             center_distance < a.max_small_center_distance) ||
                            (a.min_large_center_distance <= center_distance &&
                             center_distance < a.max_large_center_distance);

  // Angle of light center connection
  cv::Point2f diff = light_1.center - light_2.center;
  float angle = static_cast<float>(std::abs(std::atan(diff.y / diff.x)) / CV_PI * 180.0);
  bool angle_ok = angle < a.max_angle;

  bool is_armor = light_ratio_ok && center_distance_ok && angle_ok;

  // Judge armor type
  ArmorType type;
  if (is_armor) {
    type = center_distance > a.min_large_center_distance ? ArmorType::LARGE : ArmorType::SMALL;
  } else {
    type = ArmorType::INVALID;
  }

  // Fill in debug information
  DebugArmor armor_data;
  armor_data.type = ARMOR_TYPE_STR[static_cast<int>(type)];
  armor_data.center_x = static_cast<int>((light_1.center.x + light_2.center.x) / 2.0f);
  armor_data.light_ratio = light_length_ratio;
  armor_data.center_distance = center_distance;
  armor_data.angle = angle;
  this->debug_armors.emplace_back(armor_data);

  return type;
}

cv::Mat Detector::getAllNumbersImage() const
{
  if (armors_.empty()) {
    return cv::Mat::zeros(cv::Size(20, 28), CV_8UC1);
  }
  std::vector<cv::Mat> number_imgs;
  number_imgs.reserve(armors_.size());
  for (const auto & armor : armors_) {
    number_imgs.emplace_back(armor.number_img);
  }
  cv::Mat all_num_img;
  cv::vconcat(number_imgs, all_num_img);
  return all_num_img;
}

void Detector::drawResults(cv::Mat & bgr_img) const
{
  // Draw Lights
  for (const auto & light : lights_) {
    cv::circle(bgr_img, light.top, 3, cv::Scalar(255, 255, 255), 1);
    cv::circle(bgr_img, light.bottom, 3, cv::Scalar(255, 255, 255), 1);
    auto line_color = light.color == RED ? cv::Scalar(0, 255, 255) : cv::Scalar(255, 0, 255);
    cv::line(bgr_img, light.top, light.bottom, line_color, 1);
  }

  // Draw armors
  for (const auto & armor : armors_) {
    cv::line(bgr_img, armor.left_light.top, armor.right_light.bottom, cv::Scalar(0, 255, 0), 2);
    cv::line(bgr_img, armor.left_light.bottom, armor.right_light.top, cv::Scalar(0, 255, 0), 2);
  }

  // Show numbers and confidence
  for (const auto & armor : armors_) {
    cv::putText(
      bgr_img, armor.classfication_result, armor.left_light.top, cv::FONT_HERSHEY_SIMPLEX, 0.8,
      cv::Scalar(0, 255, 255), 2);
  }
}

}  // namespace rm_detector
