// Copyright 2022 Chen Jun
// Licensed under the MIT License.
// Adapted for sp_vision_25 (no ROS dependency, BGR input). See THIRD_PARTY.md.

#include "tasks/rm_detector/number_classifier.hpp"

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace rm_detector
{
NumberClassifier::NumberClassifier(
  const std::string & model_path, const std::string & label_path, const double thre,
  const std::vector<std::string> & ignore_classes, int number_binary_thres)
: threshold(thre), binary_thres(number_binary_thres), ignore_classes_(ignore_classes)
{
  std::ifstream model_check(model_path, std::ios::binary);
  if (!model_check.good()) {
    throw std::runtime_error("rm_detector: cannot open ONNX model: " + model_path);
  }
  net_ = cv::dnn::readNetFromONNX(model_path);
  if (net_.empty()) {
    throw std::runtime_error("rm_detector: failed to load ONNX model: " + model_path);
  }

  std::ifstream label_file(label_path);
  if (!label_file.good()) {
    throw std::runtime_error("rm_detector: cannot open label file: " + label_path);
  }
  std::string line;
  while (std::getline(label_file, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (!line.empty()) {
      class_names_.push_back(line);
    }
  }
  if (class_names_.empty()) {
    throw std::runtime_error("rm_detector: label file is empty: " + label_path);
  }
}

void NumberClassifier::extractNumbers(const cv::Mat & src_bgr, std::vector<Armor> & armors)
{
  // Light length in image
  const int light_length = 12;
  // Image size after warp
  const int warp_height = 28;
  const int small_armor_width = 32;
  const int large_armor_width = 54;
  // Number ROI size
  const cv::Size roi_size(20, 28);

  for (auto & armor : armors) {
    // Warp perspective transform
    cv::Point2f lights_vertices[4] = {
      armor.left_light.bottom, armor.left_light.top, armor.right_light.top,
      armor.right_light.bottom};

    const int top_light_y = (warp_height - light_length) / 2 - 1;
    const int bottom_light_y = top_light_y + light_length;
    const int warp_width = armor.type == ArmorType::SMALL ? small_armor_width : large_armor_width;
    cv::Point2f target_vertices[4] = {
      cv::Point2f(0.0f, static_cast<float>(bottom_light_y)),
      cv::Point2f(0.0f, static_cast<float>(top_light_y)),
      cv::Point2f(static_cast<float>(warp_width - 1), static_cast<float>(top_light_y)),
      cv::Point2f(static_cast<float>(warp_width - 1), static_cast<float>(bottom_light_y)),
    };
    cv::Mat number_image;
    auto rotation_matrix = cv::getPerspectiveTransform(lights_vertices, target_vertices);
    cv::warpPerspective(src_bgr, number_image, rotation_matrix, cv::Size(warp_width, warp_height));

    // Get ROI
    number_image =
      number_image(cv::Rect(cv::Point((warp_width - roi_size.width) / 2, 0), roi_size));

    // Binarize (BGR input)
    cv::cvtColor(number_image, number_image, cv::COLOR_BGR2GRAY);
    if (binary_thres > 0) {
      cv::threshold(number_image, number_image, binary_thres, 255, cv::THRESH_BINARY);
    } else {
      cv::threshold(number_image, number_image, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
    }

    armor.number_img = number_image;
  }
}

void NumberClassifier::classify(std::vector<Armor> & armors)
{
  for (auto & armor : armors) {
    cv::Mat image = armor.number_img.clone();

    // Normalize (matches upstream rm_auto_aim CV_8UC1 / 255.0 behavior)
    image = image / 255.0;

    // Create blob from image
    cv::Mat blob;
    cv::dnn::blobFromImage(image, blob);

    // Set the input blob for the neural network
    net_.setInput(blob);
    // Forward pass the image blob through the model
    cv::Mat outputs = net_.forward();

    // Do softmax
    float max_prob = *std::max_element(outputs.begin<float>(), outputs.end<float>());
    cv::Mat softmax_prob;
    cv::exp(outputs - max_prob, softmax_prob);
    float sum = static_cast<float>(cv::sum(softmax_prob)[0]);
    softmax_prob /= sum;

    double confidence = 0.0;
    cv::Point class_id_point;
    cv::minMaxLoc(softmax_prob.reshape(1, 1), nullptr, &confidence, nullptr, &class_id_point);
    int label_id = class_id_point.x;
    if (label_id < 0 || static_cast<size_t>(label_id) >= class_names_.size()) {
      throw std::runtime_error("rm_detector: model output class index out of label range");
    }

    armor.confidence = static_cast<float>(confidence);
    armor.number = class_names_[static_cast<size_t>(label_id)];

    std::stringstream result_ss;
    result_ss << armor.number << ": " << std::fixed << std::setprecision(1)
              << armor.confidence * 100.0 << "%";
    armor.classfication_result = result_ss.str();
  }

  armors.erase(
    std::remove_if(
      armors.begin(), armors.end(),
      [this](const Armor & armor) {
        if (armor.confidence < threshold) {
          return true;
        }

        for (const auto & ignore_class : ignore_classes_) {
          if (armor.number == ignore_class) {
            return true;
          }
        }

        bool mismatch_armor_type = false;
        if (armor.type == ArmorType::LARGE) {
          mismatch_armor_type =
            armor.number == "outpost" || armor.number == "2" || armor.number == "guard";
        } else if (armor.type == ArmorType::SMALL) {
          mismatch_armor_type = armor.number == "1" || armor.number == "base";
        }
        return mismatch_armor_type;
      }),
    armors.end());
}

}  // namespace rm_detector
