#include "decider.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/opencv.hpp>
#include <stdexcept>

#include "tools/logger.hpp"

#ifndef SP_OMNIPERCEPTION_RM_DETECTOR_ONLY
#include "tools/math_tools.hpp"
#endif

namespace omniperception
{
namespace
{
bool has_geometry_keys(const YAML::Node & cam_node)
{
  return cam_node["mount_yaw_deg"] || cam_node["mount_pitch_deg"] || cam_node["fov_h"] ||
         cam_node["fov_v"] || cam_node["mirrored"] || cam_node["camera_matrix"] ||
         cam_node["distort_coeffs"];
}

bool is_valid_distort_size(size_t n)
{
  return n == 4 || n == 5 || n == 8 || n == 12 || n == 14;
}
}  // namespace

Decider::Decider(const std::string & config_path) : count_(0)
{
  auto yaml = YAML::LoadFile(config_path);
  img_width_ = yaml["image_width"] ? yaml["image_width"].as<int>() : 0;
  img_height_ = yaml["image_height"] ? yaml["image_height"].as<int>() : 0;
  fov_h_ = yaml["fov_h"] ? yaml["fov_h"].as<double>() : 0.0;
  fov_v_ = yaml["fov_v"] ? yaml["fov_v"].as<double>() : 0.0;
  new_fov_h_ = yaml["new_fov_h"] ? yaml["new_fov_h"].as<double>() : 0.0;
  new_fov_v_ = yaml["new_fov_v"] ? yaml["new_fov_v"].as<double>() : 0.0;
  enemy_color_ =
    (yaml["enemy_color"].as<std::string>() == "red") ? auto_aim::Color::red : auto_aim::Color::blue;
  mode_ = yaml["mode"].as<int>();

  if (const auto usb_cams = yaml["usb_cameras"]; usb_cams && usb_cams.IsMap()) {
    for (const auto & kv : usb_cams) {
      const auto cam_key = kv.first.as<std::string>("");
      const auto & cam_node = kv.second;
      if (!cam_node || !cam_node.IsMap() || !has_geometry_keys(cam_node)) {
        continue;
      }

      const std::string role = cam_node["role"] ? cam_node["role"].as<std::string>() : "";
      if (role.empty() || role.rfind("REPLACE", 0) == 0) {
        throw std::invalid_argument(
          "Decider: usb_cameras." + cam_key + " geometry requires valid non-empty 'role'");
      }
      if (!cam_node["mount_yaw_deg"] || (!cam_node["fov_h"] && !cam_node["camera_matrix"])) {
        throw std::invalid_argument(
          "Decider: usb_cameras." + cam_key +
          " geometry requires 'mount_yaw_deg' and either 'fov_h' or 'camera_matrix'");
      }
      if (cam_node["distort_coeffs"] && !cam_node["camera_matrix"]) {
        throw std::invalid_argument(
          "Decider: usb_cameras." + cam_key + " specifies 'distort_coeffs' without 'camera_matrix'");
      }

      CameraGeometry geom;
      geom.mount_yaw_deg = cam_node["mount_yaw_deg"].as<double>();
      geom.mount_pitch_deg =
        cam_node["mount_pitch_deg"] ? cam_node["mount_pitch_deg"].as<double>() : 0.0;
      geom.fov_h = cam_node["fov_h"] ? cam_node["fov_h"].as<double>() : 0.0;
      geom.fov_v = cam_node["fov_v"] ? cam_node["fov_v"].as<double>() : 0.0;
      geom.mirrored = cam_node["mirrored"] ? cam_node["mirrored"].as<bool>() : false;

      if (!std::isfinite(geom.mount_yaw_deg) || !std::isfinite(geom.mount_pitch_deg) ||
          !std::isfinite(geom.fov_v) || geom.fov_v < 0.0 || geom.fov_v >= 180.0) {
        throw std::invalid_argument(
          "Decider: invalid camera geometry values in usb_cameras." + cam_key);
      }
      if (cam_node["fov_h"] || !cam_node["camera_matrix"]) {
        if (!std::isfinite(geom.fov_h) || geom.fov_h <= 0.0 || geom.fov_h >= 360.0) {
          throw std::invalid_argument(
            "Decider: invalid fov_h value in usb_cameras." + cam_key);
        }
      }

      if (cam_node["camera_matrix"]) {
        const auto k_vec = cam_node["camera_matrix"].as<std::vector<double>>();
        if (k_vec.size() != 9 ||
            !std::all_of(k_vec.begin(), k_vec.end(), [](double v) { return std::isfinite(v); }) ||
            k_vec[0] <= 0.0 || k_vec[4] <= 0.0 || std::abs(k_vec[8] - 1.0) > 1e-6) {
          throw std::invalid_argument(
            "Decider: invalid camera_matrix in usb_cameras." + cam_key);
        }
        geom.image_width = cam_node["width"] ? cam_node["width"].as<int>() : img_width_;
        geom.image_height = cam_node["height"] ? cam_node["height"].as<int>() : img_height_;
        if (geom.image_width <= 0 || geom.image_height <= 0) {
          throw std::invalid_argument(
            "Decider: invalid image width/height for camera_matrix in usb_cameras." + cam_key);
        }
        geom.camera_matrix = cv::Mat(3, 3, CV_64F);
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) {
            geom.camera_matrix.at<double>(r, c) = k_vec[static_cast<size_t>(r * 3 + c)];
          }
        }

        if (cam_node["distort_coeffs"]) {
          const auto d_vec = cam_node["distort_coeffs"].as<std::vector<double>>();
          if (!is_valid_distort_size(d_vec.size()) ||
              !std::all_of(d_vec.begin(), d_vec.end(), [](double v) { return std::isfinite(v); })) {
            throw std::invalid_argument(
              "Decider: invalid distort_coeffs in usb_cameras." + cam_key);
          }
          geom.distort_coeffs = cv::Mat(1, static_cast<int>(d_vec.size()), CV_64F);
          for (size_t i = 0; i < d_vec.size(); ++i) {
            geom.distort_coeffs.at<double>(0, static_cast<int>(i)) = d_vec[i];
          }
        } else {
          geom.distort_coeffs = cv::Mat::zeros(1, 5, CV_64F);
        }
        geom.has_intrinsics = true;
      }

      if (!camera_geometries_.emplace(role, geom).second) {
        throw std::invalid_argument("Decider: duplicate usb_cameras role '" + role + "'");
      }
    }
  }

  if (camera_geometries_.empty()) {
    if (img_width_ <= 0 || img_height_ <= 0 || !std::isfinite(new_fov_h_) || new_fov_h_ <= 0.0 ||
        !std::isfinite(new_fov_v_) || new_fov_v_ <= 0.0) {
      throw std::invalid_argument(
        "Decider: legacy mode without usb_cameras geometry requires positive image_width, "
        "image_height, new_fov_h, and new_fov_v");
    }
  }
}

#ifndef SP_OMNIPERCEPTION_RM_DETECTOR_ONLY
io::Command Decider::decide(
  auto_aim::YOLO & yolo, const Eigen::Vector3d & gimbal_pos, io::USBCamera & usbcam1,
  io::USBCamera & usbcam2, io::Camera & back_camera)
{
  Eigen::Vector2d delta_angle;
  io::USBCamera * cams[] = {&usbcam1, &usbcam2};

  cv::Mat usb_img;
  std::chrono::steady_clock::time_point timestamp;
  if (count_ < 0 || count_ > 2) {
    throw std::runtime_error("count_ out of valid range [0,2]");
  }
  if (count_ == 2) {
    back_camera.read(usb_img, timestamp);
  } else {
    cams[count_]->read(usb_img, timestamp);
  }
  auto armors = yolo.detect(usb_img);
  auto empty = armor_filter(armors);

  if (!empty) {
    if (count_ == 2) {
      delta_angle = this->delta_angle(armors, "back");
    } else {
      delta_angle = this->delta_angle(armors, cams[count_]->device_name);
    }

    tools::logger()->debug(
      "[{} camera] delta yaw:{:.2f},target pitch:{:.2f},armor number:{},armor name:{}",
      (count_ == 2 ? "back" : cams[count_]->device_name), delta_angle[0], delta_angle[1],
      armors.size(), auto_aim::ARMOR_NAMES[armors.front().name]);

    count_ = (count_ + 1) % 3;

    return io::Command{
      true, false, tools::limit_rad(gimbal_pos[0] + delta_angle[0] / 57.3),
      tools::limit_rad(delta_angle[1] / 57.3)};
  }

  count_ = (count_ + 1) % 3;
  // 如果没有找到目标，返回默认命令
  return io::Command{false, false, 0, 0};
}

io::Command Decider::decide(
  auto_aim::YOLO & yolo, const Eigen::Vector3d & gimbal_pos, io::Camera & back_cammera)
{
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;
  back_cammera.read(img, timestamp);
  auto armors = yolo.detect(img);
  auto empty = armor_filter(armors);

  if (!empty) {
    auto delta_angle = this->delta_angle(armors, "back");
    tools::logger()->debug(
      "[back camera] delta yaw:{:.2f},target pitch:{:.2f},armor number:{},armor name:{}",
      delta_angle[0], delta_angle[1], armors.size(), auto_aim::ARMOR_NAMES[armors.front().name]);

    return io::Command{
      true, false, tools::limit_rad(gimbal_pos[0] + delta_angle[0] / 57.3),
      tools::limit_rad(delta_angle[1] / 57.3)};
  }

  return io::Command{false, false, 0, 0};
}
#endif

io::Command Decider::decide(const std::vector<DetectionResult> & detection_queue)
{
  if (detection_queue.empty()) {
    return io::Command{false, false, 0, 0};
  }

  DetectionResult dr = detection_queue.front();
  if (dr.armors.empty()) return io::Command{false, false, 0, 0};
  tools::logger()->info(
    "omniperceptron find {},delta yaw is {:.4f}", auto_aim::ARMOR_NAMES[dr.armors.front().name],
    dr.delta_yaw * 57.3);

  return io::Command{true, false, dr.delta_yaw, dr.delta_pitch};
};

Eigen::Vector2d Decider::delta_angle(
  const std::list<auto_aim::Armor> & armors, const std::string & camera)
{
  if (armors.empty()) {
    return Eigen::Vector2d::Zero();
  }

  const auto it = camera_geometries_.find(camera);
  if (it != camera_geometries_.end()) {
    const auto & geom = it->second;
    const double cx_norm = static_cast<double>(armors.front().center_norm.x);
    const double cy_norm = static_cast<double>(armors.front().center_norm.y);
    if (!std::isfinite(cx_norm) || !std::isfinite(cy_norm)) {
      const double qnan = std::numeric_limits<double>::quiet_NaN();
      return Eigen::Vector2d(qnan, qnan);
    }

    if (geom.has_intrinsics) {
      const double u = cx_norm * geom.image_width;
      const double v = cy_norm * geom.image_height;
      const std::vector<cv::Point2d> src = {{u, v}};
      std::vector<cv::Point2d> dst;
      cv::undistortPoints(src, dst, geom.camera_matrix, geom.distort_coeffs);

      double h_offset = std::atan2(-dst[0].x, 1.0) * (180.0 / CV_PI);
      if (geom.mirrored) {
        h_offset = -h_offset;
      }
      const double v_offset =
        std::atan2(dst[0].y, std::hypot(1.0, dst[0].x)) * (180.0 / CV_PI);
      return Eigen::Vector2d(geom.mount_yaw_deg + h_offset, geom.mount_pitch_deg + v_offset);
    }

    double h_offset = (0.5 - cx_norm) * geom.fov_h;
    if (geom.mirrored) {
      h_offset = -h_offset;
    }
    const double yaw_deg = geom.mount_yaw_deg + h_offset;
    const double pitch_deg = geom.mount_pitch_deg + (cy_norm - 0.5) * geom.fov_v;
    return Eigen::Vector2d(yaw_deg, pitch_deg);
  }

  if (!camera_geometries_.empty()) {
    throw std::invalid_argument("Decider::delta_angle: unknown camera role '" + camera + "'");
  }

  Eigen::Vector2d delta_angle;
  if (camera == "left") {
    delta_angle[0] = 62 + (new_fov_h_ / 2) - armors.front().center_norm.x * new_fov_h_;
    delta_angle[1] = armors.front().center_norm.y * new_fov_v_ - new_fov_v_ / 2;
    return delta_angle;
  }

  else if (camera == "right") {
    delta_angle[0] = -62 + (new_fov_h_ / 2) - armors.front().center_norm.x * new_fov_h_;
    delta_angle[1] = armors.front().center_norm.y * new_fov_v_ - new_fov_v_ / 2;
    return delta_angle;
  }

  else {
    delta_angle[0] = 170 + (54.2 / 2) - armors.front().center_norm.x * 54.2;
    delta_angle[1] = armors.front().center_norm.y * 44.5 - 44.5 / 2;
    return delta_angle;
  }
}

bool Decider::armor_filter(std::list<auto_aim::Armor> & armors)
{
  if (armors.empty()) return true;
  // 过滤非敌方装甲板
  armors.remove_if([&](const auto_aim::Armor & a) { return a.color != enemy_color_; });

  // 25赛季没有5号装甲板
  armors.remove_if([&](const auto_aim::Armor & a) { return a.name == auto_aim::ArmorName::five; });
  // 不打工程
  // armors.remove_if([&](const auto_aim::Armor & a) { return a.name == auto_aim::ArmorName::two; });
  // 不打前哨站
  armors.remove_if(
    [&](const auto_aim::Armor & a) { return a.name == auto_aim::ArmorName::outpost; });

  // 过滤掉刚复活无敌的装甲板
  armors.remove_if([&](const auto_aim::Armor & a) {
    return std::find(invincible_armor_.begin(), invincible_armor_.end(), a.name) !=
           invincible_armor_.end();
  });

  return armors.empty();
}

void Decider::set_priority(std::list<auto_aim::Armor> & armors)
{
  if (armors.empty()) return;

  const PriorityMap & priority_map = (mode_ == MODE_ONE) ? mode1 : mode2;

  if (!armors.empty()) {
    for (auto & armor : armors) {
      armor.priority = priority_map.at(armor.name);
    }
  }
}

void Decider::sort(std::vector<DetectionResult> & detection_queue)
{
  if (detection_queue.empty()) return;

  // 对每个 DetectionResult 调用 armor_filter 和 set_priority
  for (auto & dr : detection_queue) {
    armor_filter(dr.armors);
    set_priority(dr.armors);

    // 对每个 DetectionResult 中的 armors 进行排序
    dr.armors.sort(
      [](const auto_aim::Armor & a, const auto_aim::Armor & b) { return a.priority < b.priority; });
  }

  // 移除过滤后已无有效装甲板的条目，避免 armors.front() 访问空链表
  detection_queue.erase(
    std::remove_if(
      detection_queue.begin(), detection_queue.end(),
      [](const DetectionResult & dr) { return dr.armors.empty(); }),
    detection_queue.end());

  // 过滤和排序可能改变 armors.front()，在已知相机名时重新按胜出装甲板计算相对偏角
  for (auto & dr : detection_queue) {
    if (!dr.camera.empty() && !dr.armors.empty()) {
      const auto da = delta_angle(dr.armors, dr.camera);
      dr.delta_yaw = da[0] * (CV_PI / 180.0);
      dr.delta_pitch = da[1] * (CV_PI / 180.0);
    }
  }

  // 根据优先级对 DetectionResult 进行排序
  std::sort(
    detection_queue.begin(), detection_queue.end(),
    [](const DetectionResult & a, const DetectionResult & b) {
      return a.armors.front().priority < b.armors.front().priority;
    });
}

#ifndef SP_OMNIPERCEPTION_RM_DETECTOR_ONLY
Eigen::Vector4d Decider::get_target_info(
  const std::list<auto_aim::Armor> & armors, const std::list<auto_aim::Target> & targets)
{
  if (armors.empty() || targets.empty()) return Eigen::Vector4d::Zero();

  auto target = targets.front();

  for (const auto & armor : armors) {
    if (armor.name == target.name) {
      return Eigen::Vector4d{
        armor.xyz_in_gimbal[0], armor.xyz_in_gimbal[1], 1,
        static_cast<double>(armor.name) + 1};  //避免歧义+1(详见通信协议)
    }
  }

  return Eigen::Vector4d::Zero();
}
#endif

void Decider::get_invincible_armor(const std::vector<int8_t> & invincible_enemy_ids)
{
  invincible_armor_.clear();

  if (invincible_enemy_ids.empty()) return;

  for (const auto & id : invincible_enemy_ids) {
    tools::logger()->info("invincible armor id: {}", id);
    invincible_armor_.push_back(auto_aim::ArmorName(id - 1));
  }
}

void Decider::get_auto_aim_target(
  std::list<auto_aim::Armor> & armors, const std::vector<int8_t> & auto_aim_target)
{
  if (auto_aim_target.empty()) return;

  std::vector<auto_aim::ArmorName> auto_aim_targets;

  for (const auto & target : auto_aim_target) {
    if (target <= 0 || static_cast<size_t>(target) > auto_aim::ARMOR_NAMES.size()) {
      tools::logger()->warn("Received invalid auto_aim target value: {}", int(target));
      continue;
    }
    auto_aim_targets.push_back(static_cast<auto_aim::ArmorName>(target - 1));
    tools::logger()->info("nav send auto_aim target is {}", auto_aim::ARMOR_NAMES[target - 1]);
  }

  if (auto_aim_targets.empty()) return;

  armors.remove_if([&](const auto_aim::Armor & a) {
    return std::find(auto_aim_targets.begin(), auto_aim_targets.end(), a.name) ==
           auto_aim_targets.end();
  });
}

}  // namespace omniperception
