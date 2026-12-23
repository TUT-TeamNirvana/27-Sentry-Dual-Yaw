#ifndef RM_DETECTOR__CONFIG_HPP_
#define RM_DETECTOR__CONFIG_HPP_

#include <string>
#include <vector>

#include "tasks/rm_detector/detector.hpp"

namespace rm_detector
{
struct DetectorConfig
{
  int binary_thres = 80;
  Color detect_color = Color::red;
  Detector::LightParams light{};
  Detector::ArmorParams armor{};
  std::string model_path = "assets/rm_detector/mlp.onnx";
  std::string label_path = "assets/rm_detector/label.txt";
  double classifier_threshold = 0.8;
  int number_binary_thres = 0;  // 0: Otsu auto threshold; 1..254: manual threshold
  std::vector<std::string> ignore_classes = {"negative"};
};

// Loads rm_detector configuration from YAML. Supports either top-level keys or
// a nested `rm_detector:` mapping (for embedding inside sentry/standard YAMLs).
DetectorConfig load_config(const std::string & config_path);

// Loads a named rm_detector mapping section (e.g. `main_rm_detector` or
// `omni_rm_detector`), falling back to `rm_detector:` if the named section is
// absent while rejecting configs that define both `section_key` and `rm_detector:`.
DetectorConfig load_config(const std::string & config_path, const std::string & section_key);

}  // namespace rm_detector

#endif  // RM_DETECTOR__CONFIG_HPP_
