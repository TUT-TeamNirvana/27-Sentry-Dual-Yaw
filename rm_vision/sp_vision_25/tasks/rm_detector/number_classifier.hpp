// Copyright 2022 Chen Jun
// Licensed under the MIT License.
// Adapted for sp_vision_25 (no ROS dependency, BGR input). See THIRD_PARTY.md.

#ifndef RM_DETECTOR__NUMBER_CLASSIFIER_HPP_
#define RM_DETECTOR__NUMBER_CLASSIFIER_HPP_

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>

#include <string>
#include <vector>

#include "tasks/rm_detector/armor.hpp"

namespace rm_detector
{
class NumberClassifier
{
public:
  NumberClassifier(
    const std::string & model_path, const std::string & label_path, double threshold,
    const std::vector<std::string> & ignore_classes = {}, int number_binary_thres = 0);

  // Expects BGR (CV_8UC3) image.
  void extractNumbers(const cv::Mat & src_bgr, std::vector<Armor> & armors);

  void classify(std::vector<Armor> & armors);

  double threshold;
  int binary_thres = 0;  // 0: Otsu auto threshold; 1..254: fixed binary threshold

private:
  cv::dnn::Net net_;
  std::vector<std::string> class_names_;
  std::vector<std::string> ignore_classes_;
};

}  // namespace rm_detector

#endif  // RM_DETECTOR__NUMBER_CLASSIFIER_HPP_
