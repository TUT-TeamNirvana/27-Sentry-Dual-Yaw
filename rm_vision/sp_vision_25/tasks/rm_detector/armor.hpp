// Copyright 2022 Chen Jun
// Licensed under the MIT License.
// Adapted for sp_vision_25 (no ROS dependency, BGR input). See THIRD_PARTY.md.

#ifndef RM_DETECTOR__ARMOR_HPP_
#define RM_DETECTOR__ARMOR_HPP_

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <string>

namespace rm_detector
{
constexpr int RED = 0;
constexpr int BLUE = 1;

enum class Color : int
{
  red = RED,
  blue = BLUE
};

enum class ArmorType
{
  SMALL,
  LARGE,
  INVALID
};

inline const std::string ARMOR_TYPE_STR[3] = {"small", "large", "invalid"};

struct DebugLight
{
  int center_x = 0;
  bool is_light = false;
  float ratio = 0.0f;
  float angle = 0.0f;
};

struct DebugArmor
{
  int center_x = 0;
  std::string type;
  float light_ratio = 0.0f;
  float center_distance = 0.0f;
  float angle = 0.0f;
};

struct Light : public cv::RotatedRect
{
  Light() = default;
  explicit Light(cv::RotatedRect box) : cv::RotatedRect(box)
  {
    cv::Point2f p[4];
    box.points(p);
    std::sort(p, p + 4, [](const cv::Point2f & a, const cv::Point2f & b) { return a.y < b.y; });
    top = (p[0] + p[1]) / 2;
    bottom = (p[2] + p[3]) / 2;

    length = cv::norm(top - bottom);
    width = cv::norm(p[0] - p[1]);

    tilt_angle = std::atan2(std::abs(top.x - bottom.x), std::abs(top.y - bottom.y));
    tilt_angle = static_cast<float>(tilt_angle / CV_PI * 180.0);
  }

  int color = RED;
  cv::Point2f top, bottom;
  double length = 0.0;
  double width = 0.0;
  float tilt_angle = 0.0f;
};

struct Armor
{
  Armor() = default;
  Armor(const Light & l1, const Light & l2)
  {
    if (l1.center.x < l2.center.x) {
      left_light = l1;
      right_light = l2;
    } else {
      left_light = l2;
      right_light = l1;
    }
    center = (left_light.center + right_light.center) / 2;
  }

  // Light pairs part
  Light left_light, right_light;
  cv::Point2f center;
  ArmorType type = ArmorType::INVALID;

  // Number part
  cv::Mat number_img;
  std::string number;
  float confidence = 0.0f;
  std::string classfication_result;
};

}  // namespace rm_detector

#endif  // RM_DETECTOR__ARMOR_HPP_
