#ifndef RM_DETECTOR__SP_ADAPTER_HPP_
#define RM_DETECTOR__SP_ADAPTER_HPP_

#include <opencv2/core.hpp>

#include <list>
#include <vector>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/rm_detector/detector.hpp"

namespace rm_detector
{
auto_aim::Color to_sp_color(int rm_color);
auto_aim::ArmorName to_sp_armor_name(const std::string & rm_number);
auto_aim::ArmorType to_sp_armor_type(ArmorType rm_type);

// Converts rm_detector::Armor detections to sp_vision_25's auto_aim::Armor list
// for both main-camera (Solver/Tracker) and auxiliary-camera (Perceptron/Decider)
// downstream consumers. Corner order is clockwise: left-top, right-top,
// right-bottom, left-bottom.
std::list<auto_aim::Armor> to_sp_armors(
  const std::vector<Armor> & armors, const cv::Size & image_size);

// Convenience wrapper matching auto_aim::YOLO::detect(const cv::Mat &) signature.
std::list<auto_aim::Armor> detect_sp(Detector & detector, const cv::Mat & bgr_img);

}  // namespace rm_detector

#endif  // RM_DETECTOR__SP_ADAPTER_HPP_
