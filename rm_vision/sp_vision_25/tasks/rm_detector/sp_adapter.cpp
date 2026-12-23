#include "tasks/rm_detector/sp_adapter.hpp"

#include <opencv2/imgproc.hpp>

#include <stdexcept>

namespace rm_detector
{
auto_aim::Color to_sp_color(int rm_color)
{
  return rm_color == RED ? auto_aim::Color::red : auto_aim::Color::blue;
}

auto_aim::ArmorName to_sp_armor_name(const std::string & rm_number)
{
  if (rm_number == "1") return auto_aim::ArmorName::one;
  if (rm_number == "2") return auto_aim::ArmorName::two;
  if (rm_number == "3") return auto_aim::ArmorName::three;
  if (rm_number == "4") return auto_aim::ArmorName::four;
  if (rm_number == "5") return auto_aim::ArmorName::five;
  if (rm_number == "guard") return auto_aim::ArmorName::sentry;
  if (rm_number == "outpost") return auto_aim::ArmorName::outpost;
  if (rm_number == "base") return auto_aim::ArmorName::base;
  return auto_aim::ArmorName::not_armor;
}

auto_aim::ArmorType to_sp_armor_type(ArmorType rm_type)
{
  return rm_type == ArmorType::LARGE ? auto_aim::ArmorType::big : auto_aim::ArmorType::small;
}

std::list<auto_aim::Armor> to_sp_armors(
  const std::vector<Armor> & armors, const cv::Size & image_size)
{
  if (image_size.width <= 0 || image_size.height <= 0) {
    throw std::invalid_argument("rm_detector::to_sp_armors requires positive image_size");
  }

  std::list<auto_aim::Armor> result;
  std::size_t light_id = 0;

  for (const auto & src : armors) {
    auto_aim::Lightbar left_lb(static_cast<const cv::RotatedRect &>(src.left_light), light_id++);
    auto_aim::Lightbar right_lb(static_cast<const cv::RotatedRect &>(src.right_light), light_id++);
    left_lb.color = to_sp_color(src.left_light.color);
    right_lb.color = to_sp_color(src.right_light.color);

    auto_aim::Armor dst(left_lb, right_lb);
    // Preserve exact clockwise corner coordinates from rm_detector:
    // [0] left-top, [1] right-top, [2] right-bottom, [3] left-bottom
    dst.points = {
      src.left_light.top, src.right_light.top, src.right_light.bottom, src.left_light.bottom};
    dst.center = src.center;
    dst.center_norm = cv::Point2f(
      src.center.x / static_cast<float>(image_size.width),
      src.center.y / static_cast<float>(image_size.height));
    dst.color = left_lb.color;
    dst.type = to_sp_armor_type(src.type);
    dst.name = to_sp_armor_name(src.number);
    dst.priority = auto_aim::ArmorPriority::fifth;
    dst.class_id = -1;
    dst.box = cv::boundingRect(dst.points);
    dst.pattern = src.number_img;
    dst.confidence = src.confidence;
    dst.duplicated = false;

    result.emplace_back(std::move(dst));
  }

  return result;
}

std::list<auto_aim::Armor> detect_sp(Detector & detector, const cv::Mat & bgr_img)
{
  if (bgr_img.empty()) {
    return {};
  }
  const auto armors = detector.detect(bgr_img);
  return to_sp_armors(armors, bgr_img.size());
}

}  // namespace rm_detector
