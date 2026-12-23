// Reuses the MIT-licensed chenjunnn/rm_auto_aim Detector and NumberClassifier.
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <armor_detector/detector.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rm_vision_interfaces/msg/search_armors.hpp>
#include <std_msgs/msg/bool.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <atomic>
#include <chrono>
#include <cmath>
#include <ctime>
#include <memory>
#include <thread>
#include "rm_search/frame_gate.hpp"
#include "rm_search/latest_frame.hpp"
#include "rm_search/v4l2_mjpeg.hpp"
namespace {
double monotonic_now() {
  timespec t{}; clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec + t.tv_nsec * 1e-9;
}
}
class SearchNode : public rclcpp::Node {
 public:
  SearchNode() : Node("rm_search"), gate_(monotonic_now()) {
    input_backend_ = declare_parameter("input_backend", "v4l2");
    image_topic_ = declare_parameter("image_topic", "/aux/front/image_raw/compressed");
    if (input_backend_ != "v4l2" && input_backend_ != "usb_cam")
      throw std::invalid_argument("input_backend must be v4l2 or usb_cam");
    device_ = declare_parameter("device", "/dev/video0");
    camera_ = declare_parameter("camera", "front");
    width_ = declare_parameter("width", 640); height_ = declare_parameter("height", 480);
    fps_ = declare_parameter("fps", 30);
    fov_ = declare_parameter("horizontal_fov", 2.007128639793479);
    mount_ = declare_parameter("mount_yaw", 0.);
    mirrored_ = declare_parameter("mirrored", false);
    if (width_ <= 0 || height_ <= 0 || fps_ <= 0 || !std::isfinite(fov_) ||
        fov_ <= 0 || fov_ >= 2 * std::acos(-1.) || !std::isfinite(mount_))
      throw std::invalid_argument("invalid camera geometry");
    int threshold = declare_parameter("binary_thres", 80);
    color_ = declare_parameter("detect_color", 0);
    rm_auto_aim::Detector::LightParams light{
      declare_parameter("light.min_ratio", .1), declare_parameter("light.max_ratio", .4),
      declare_parameter("light.max_angle", 40.)};
    rm_auto_aim::Detector::ArmorParams armor{
      declare_parameter("armor.min_light_ratio", .8),
      declare_parameter("armor.min_small_center_distance", .8),
      declare_parameter("armor.max_small_center_distance", 3.2),
      declare_parameter("armor.min_large_center_distance", 3.2),
      declare_parameter("armor.max_large_center_distance", 5.5),
      declare_parameter("armor.max_angle", 35.)};
    detector_ = std::make_unique<rm_auto_aim::Detector>(threshold, color_, light, armor);
    const auto share = ament_index_cpp::get_package_share_directory("armor_detector");
    detector_->classifier = std::make_unique<rm_auto_aim::NumberClassifier>(
      share + "/model/mlp.onnx", share + "/model/label.txt",
      declare_parameter("classifier_threshold", .8),
      declare_parameter("ignore_classes", std::vector<std::string>{"negative"}));
    pub_ = create_publisher<rm_vision_interfaces::msg::SearchArmors>("/search/armors", rclcpp::SensorDataQoS());
    auto qos = rclcpp::QoS(1).transient_local();
    enable_sub_ = create_subscription<std_msgs::msg::Bool>("/search/enabled", qos,
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        const auto now = monotonic_now();
        control_time_.store(now); enabled_.store(msg->data); gate_.set_enabled(msg->data, now);
        if (!msg->data) incoming_.clear();
      });
    color_sub_ = create_subscription<std_msgs::msg::UInt8>("/vision/detect_color", qos,
      [this](std_msgs::msg::UInt8::ConstSharedPtr msg) { if (msg->data <= 1) color_ = msg->data; });
    // No automatic reconnect: a camera error terminates this node for operator inspection.
    if (input_backend_ == "v4l2") {
      capture_ = std::make_unique<rm_search::V4L2Mjpeg>(device_, width_, height_, fps_);
    } else {
      image_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
        image_topic_, rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) { receive_frame(msg); });
    }
    worker_ = std::thread([this] { run(); });
  }
  ~SearchNode() override { stop_ = true; if (worker_.joinable()) worker_.join(); }
 private:
  struct IncomingFrame {
    sensor_msgs::msg::CompressedImage::ConstSharedPtr message;
    double capture;
    uint64_t generation;
  };
  void receive_frame(sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
    // CUADC retains epoch capture timestamps. Convert age to the monotonic gate clock;
    // keep the incoming JPEG opaque until SEARCH actually needs decoding.
    const auto steady = monotonic_now();
    if (!enabled_ || steady - control_time_.load() >= .2) return;
    if (msg->format != "jpeg" || msg->data.empty()) return;
    const double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    const double epoch = std::chrono::duration<double>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    const double capture = steady - (epoch - stamp);
    const auto generation = gate_.generation();
    if (!gate_.accept(capture, steady, generation)) return;
    incoming_.put(std::make_shared<IncomingFrame>(IncomingFrame{msg, capture, generation}));
  }
  void run() {
    try {
      while (!stop_ && rclcpp::ok()) {
        const bool enabled = enabled_ && monotonic_now() - control_time_.load() < .2;
        if (!enabled) gate_.set_enabled(false, monotonic_now());
        auto generation = gate_.generation();
        rm_search::CompressedFrame frame;
        if (capture_) {
          if (!capture_->latest(frame, enabled)) continue;
        } else {
          auto latest = incoming_.take(std::chrono::milliseconds(100));
          if (!latest) continue;
          generation = latest->generation;
          frame.stamp = latest->capture;
          frame.bytes = latest->message->data;
        }
        if (frame.bytes.empty() || !gate_.accept(frame.stamp, monotonic_now(), generation)) continue;
        auto image = cv::imdecode(frame.bytes, cv::IMREAD_COLOR);
        if (image.empty()) continue;
        if (image.cols != width_ || image.rows != height_)
          throw std::runtime_error("MJPEG image size differs from configured geometry");
        cv::cvtColor(image, image, cv::COLOR_BGR2RGB);
        detector_->detect_color = color_.load();
        auto armors = detector_->detect(image);
        if (!gate_.accept(frame.stamp, monotonic_now(), generation)) continue;
        rm_vision_interfaces::msg::SearchArmors msg;
        msg.header.stamp = now() - rclcpp::Duration::from_seconds(monotonic_now() - frame.stamp);
        msg.header.frame_id = "base_link"; msg.camera = camera_;
        for (const auto & armor : armors) {
          rm_vision_interfaces::msg::SearchArmor a;
          a.id = armor.number; a.confidence = armor.confidence;
          a.center_u = armor.center.x; a.center_v = armor.center.y;
          auto offset = (.5 - armor.center.x / width_) * fov_;
          a.yaw_base = std::remainder(mount_ + (mirrored_ ? -offset : offset), 2 * std::acos(-1.));
          msg.armors.push_back(a);
        }
        pub_->publish(msg);
      }
    } catch (const std::exception & error) {
      RCLCPP_FATAL(get_logger(), "Search camera %s: %s", camera_.c_str(), error.what());
      rclcpp::shutdown();
    }
  }
  std::string device_, camera_, input_backend_, image_topic_;
  rm_search::LatestFrame<IncomingFrame> incoming_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr image_sub_;
  int width_, height_, fps_; double fov_, mount_; bool mirrored_;
  std::atomic<bool> enabled_{false}, stop_{false};
  std::atomic<int> color_{0}; std::atomic<double> control_time_{0.};
  rm_search::FrameGate gate_;
  std::unique_ptr<rm_search::V4L2Mjpeg> capture_;
  std::unique_ptr<rm_auto_aim::Detector> detector_;
  rclcpp::Publisher<rm_vision_interfaces::msg::SearchArmors>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr color_sub_;
  std::thread worker_;
};
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<SearchNode>()); }
  catch (const std::exception & error) { fprintf(stderr, "%s\n", error.what()); return 1; }
  if (rclcpp::ok()) rclcpp::shutdown();
  return 0;
}
