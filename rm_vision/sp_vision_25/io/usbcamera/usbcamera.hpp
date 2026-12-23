#ifndef IO__USBCamera_HPP
#define IO__USBCamera_HPP
#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include "frame.hpp"

namespace io {
class USBCamera {
 public:
  USBCamera(const std::string & open_name, const std::string & config_path);
  ~USBCamera();
  USBCamera(const USBCamera &) = delete;
  USBCamera & operator=(const USBCamera &) = delete;
  // Compatibility reads copy into Mat-owned storage; timeout/error yields empty.
  cv::Mat read();
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp);
  sp_camera::ReadStatus read_frame(sp_camera::Frame & frame,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(100));
  void stop();
  std::string error() const;
  std::string device_name;
 private:
  friend class USBCameraGroup;
  USBCamera(const std::string &, const std::string &, bool start_immediately);
  void start();
  void request_stop();
  void stop_producer();
  void finish_stop();
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
// Hardware resource owner only; detection, tracking and command logic are unchanged.
class USBCameraGroup {
 public:
  USBCameraGroup(const std::vector<std::string> & keys, const std::string & config);
  ~USBCameraGroup();
  USBCamera & at(size_t i) { return *cameras_.at(i); }
  void stop();
  std::string error() const;
 private:
  std::vector<std::unique_ptr<USBCamera>> cameras_;
};
}
#endif
