#include "tasks/rm_detector/config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <string>

namespace rm_detector
{
namespace
{
std::string to_lower(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return s;
}

Color parse_color(const YAML::Node & node, const std::string & key_name)
{
  const std::string raw = to_lower(node.as<std::string>());
  if (raw == "0" || raw == "red") return Color::red;
  if (raw == "1" || raw == "blue") return Color::blue;
  throw std::invalid_argument(
    "rm_detector: invalid " + key_name + " '" + raw + "' (expected red/blue or 0/1)");
}

std::string resolve_asset_path(const std::string & raw_path, const std::string & config_path)
{
  if (raw_path.empty()) {
    throw std::invalid_argument("rm_detector: model/label path must not be empty");
  }
  namespace fs = std::filesystem;
  fs::path p(raw_path);
  if (p.is_absolute() || fs::exists(p)) {
    return p.string();
  }
  const fs::path base = fs::path(config_path).parent_path();
  if (!base.empty()) {
    const fs::path rel_to_cfg = base / p;
    if (fs::exists(rel_to_cfg)) {
      return rel_to_cfg.string();
    }
    const fs::path rel_to_parent = base.parent_path() / p;
    if (fs::exists(rel_to_parent)) {
      return rel_to_parent.string();
    }
  }
  return raw_path;
}

void validate_positive(double value, const char * name)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string("rm_detector: ") + name + " must be > 0");
  }
}

void validate_config(const DetectorConfig & cfg)
{
  if (cfg.binary_thres < 0 || cfg.binary_thres > 255) {
    throw std::invalid_argument("rm_detector: binary_thres must be in [0, 255]");
  }
  validate_positive(cfg.light.min_ratio, "light.min_ratio");
  validate_positive(cfg.light.max_ratio, "light.max_ratio");
  if (cfg.light.min_ratio >= cfg.light.max_ratio) {
    throw std::invalid_argument("rm_detector: light.min_ratio must be < light.max_ratio");
  }
  validate_positive(cfg.light.max_angle, "light.max_angle");

  validate_positive(cfg.armor.min_light_ratio, "armor.min_light_ratio");
  validate_positive(cfg.armor.min_small_center_distance, "armor.min_small_center_distance");
  validate_positive(cfg.armor.max_small_center_distance, "armor.max_small_center_distance");
  validate_positive(cfg.armor.min_large_center_distance, "armor.min_large_center_distance");
  validate_positive(cfg.armor.max_large_center_distance, "armor.max_large_center_distance");
  if (cfg.armor.min_small_center_distance >= cfg.armor.max_small_center_distance) {
    throw std::invalid_argument(
      "rm_detector: armor.min_small_center_distance must be < max_small_center_distance");
  }
  if (cfg.armor.min_large_center_distance >= cfg.armor.max_large_center_distance) {
    throw std::invalid_argument(
      "rm_detector: armor.min_large_center_distance must be < max_large_center_distance");
  }
  validate_positive(cfg.armor.max_angle, "armor.max_angle");

  if (!std::isfinite(cfg.classifier_threshold) || cfg.classifier_threshold < 0.0 ||
      cfg.classifier_threshold > 1.0) {
    throw std::invalid_argument("rm_detector: classifier_threshold must be in [0, 1]");
  }
  if (cfg.number_binary_thres < 0 || cfg.number_binary_thres > 254) {
    throw std::invalid_argument("rm_detector: number_binary_thres must be in [0, 254]");
  }
}

DetectorConfig parse_config_node(
  const YAML::Node & root, const YAML::Node & node, const std::string & config_path)
{
  DetectorConfig cfg;
  if (node["binary_thres"]) cfg.binary_thres = node["binary_thres"].as<int>();

  if (node["detect_color"]) {
    cfg.detect_color = parse_color(node["detect_color"], "detect_color");
  } else if (root["enemy_color"]) {
    // Allow direct reuse of sp_vision_25's existing top-level `enemy_color` key.
    cfg.detect_color = parse_color(root["enemy_color"], "enemy_color");
  }

  if (const auto light = node["light"]) {
    if (light["min_ratio"]) cfg.light.min_ratio = light["min_ratio"].as<double>();
    if (light["max_ratio"]) cfg.light.max_ratio = light["max_ratio"].as<double>();
    if (light["max_angle"]) cfg.light.max_angle = light["max_angle"].as<double>();
  }

  if (const auto armor = node["armor"]) {
    if (armor["min_light_ratio"]) {
      cfg.armor.min_light_ratio = armor["min_light_ratio"].as<double>();
    }
    if (armor["min_small_center_distance"]) {
      cfg.armor.min_small_center_distance = armor["min_small_center_distance"].as<double>();
    }
    if (armor["max_small_center_distance"]) {
      cfg.armor.max_small_center_distance = armor["max_small_center_distance"].as<double>();
    }
    if (armor["min_large_center_distance"]) {
      cfg.armor.min_large_center_distance = armor["min_large_center_distance"].as<double>();
    }
    if (armor["max_large_center_distance"]) {
      cfg.armor.max_large_center_distance = armor["max_large_center_distance"].as<double>();
    }
    if (armor["max_angle"]) cfg.armor.max_angle = armor["max_angle"].as<double>();
  }

  if (node["model_path"]) cfg.model_path = node["model_path"].as<std::string>();
  if (node["label_path"]) cfg.label_path = node["label_path"].as<std::string>();
  if (node["classifier_threshold"]) {
    cfg.classifier_threshold = node["classifier_threshold"].as<double>();
  }
  if (node["number_binary_thres"]) {
    cfg.number_binary_thres = node["number_binary_thres"].as<int>();
  }
  if (node["ignore_classes"]) {
    cfg.ignore_classes = node["ignore_classes"].as<std::vector<std::string>>();
  }

  cfg.model_path = resolve_asset_path(cfg.model_path, config_path);
  cfg.label_path = resolve_asset_path(cfg.label_path, config_path);
  validate_config(cfg);
  return cfg;
}

}  // namespace

DetectorConfig load_config(const std::string & config_path)
{
  const YAML::Node root = YAML::LoadFile(config_path);
  const YAML::Node node = root["rm_detector"] ? root["rm_detector"] : root;
  return parse_config_node(root, node, config_path);
}

DetectorConfig load_config(const std::string & config_path, const std::string & section_key)
{
  if (section_key.empty()) {
    return load_config(config_path);
  }
  const YAML::Node root = YAML::LoadFile(config_path);
  const YAML::Node sec = root[section_key];
  const YAML::Node legacy = root["rm_detector"];

  if (section_key != "rm_detector" && sec.IsDefined() && legacy.IsDefined()) {
    throw std::invalid_argument(
      "rm_detector: ambiguous config defines both '" + section_key + "' and legacy 'rm_detector' in " +
      config_path);
  }
  if (sec.IsDefined()) {
    if (!sec.IsMap()) {
      throw std::invalid_argument(
        "rm_detector: section '" + section_key + "' must be a mapping in " + config_path);
    }
    return parse_config_node(root, sec, config_path);
  }
  if (legacy.IsDefined()) {
    if (!legacy.IsMap()) {
      throw std::invalid_argument(
        "rm_detector: section 'rm_detector' must be a mapping in " + config_path);
    }
    return parse_config_node(root, legacy, config_path);
  }
  throw std::invalid_argument(
    "rm_detector: missing required config section '" + section_key + "' (or 'rm_detector') in " +
    config_path);
}

}  // namespace rm_detector
