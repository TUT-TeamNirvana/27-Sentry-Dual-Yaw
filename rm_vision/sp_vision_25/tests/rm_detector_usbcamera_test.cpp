#include <opencv2/highgui.hpp>

#include <atomic>
#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <string>

#include "io/usbcamera/usbcamera.hpp"
#include "tasks/rm_detector/detector.hpp"
#include "tasks/rm_detector/sp_adapter.hpp"

namespace
{
std::atomic<bool> g_stop{false};
void on_signal(int) { g_stop = true; }

const std::string kKeys =
  "{help h usage ? |                          | Print help message }"
  "{name n         | video0                   | Camera key in camera config YAML }"
  "{cam-config     | configs/usb_rk3588.yaml  | USB camera YAML config path }"
  "{det-config     | configs/rm_detector.yaml | Detector YAML config path }"
  "{d display      |                          | Display detection window }";
}  // namespace

int main(int argc, char ** argv)
{
  cv::CommandLineParser cli(argc, argv, kKeys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  const auto camera_key = cli.get<std::string>("name");
  const auto cam_config = cli.get<std::string>("cam-config");
  const auto det_config = cli.get<std::string>("det-config");
  const bool display = cli.has("display");

  try {
    io::USBCamera usbcam(camera_key, cam_config);
    rm_detector::Detector detector(det_config);

    auto last_report = std::chrono::steady_clock::now();
    size_t frames = 0;
    size_t detections = 0;

    while (!g_stop) {
      sp_camera::Frame frame;
      const auto status = usbcam.read_frame(frame, std::chrono::milliseconds(100));
      if (status == sp_camera::ReadStatus::timeout) continue;
      if (status == sp_camera::ReadStatus::stopped) break;
      if (status == sp_camera::ReadStatus::error) {
        std::cerr << "Camera error: " << usbcam.error() << "\n";
        return 1;
      }

      // Hold the entire sp_camera::Frame alive across detection so DMA lease stays valid.
      const auto sp_armors = rm_detector::detect_sp(detector, frame.bgr);
      ++frames;
      detections += sp_armors.size();

      if (display) {
        cv::Mat vis = frame.bgr.clone();
        detector.drawResults(vis);
        cv::imshow("rm_detector_" + camera_key, vis);
        if (cv::waitKey(1) == 'q') break;
      }

      const auto now = std::chrono::steady_clock::now();
      const double elapsed = std::chrono::duration<double>(now - last_report).count();
      if (elapsed >= 1.0) {
        std::cout << std::fixed << std::setprecision(1) << "[" << camera_key << "] "
                  << (static_cast<double>(frames) / elapsed) << " fps | detections=" << detections
                  << "\n";
        frames = 0;
        detections = 0;
        last_report = now;
      }
    }
  } catch (const std::exception & e) {
    std::cerr << "Error: " << e.what() << "\n";
    return 1;
  }

  return 0;
}
