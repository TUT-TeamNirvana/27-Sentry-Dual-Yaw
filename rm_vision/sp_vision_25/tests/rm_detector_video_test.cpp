#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "tasks/rm_detector/detector.hpp"
#include "tasks/rm_detector/sp_adapter.hpp"

namespace
{
const std::string kKeys =
  "{help h usage ? |                          | Print help message }"
  "{@video         | assets/demo/demo.avi     | Input video or image path }"
  "{c config       | configs/rm_detector.yaml | Detector YAML config path }"
  "{color          |                          | Override detect_color (red/blue) }"
  "{max-frames     | 300                      | Max frames to process (0 = all) }"
  "{d display      |                          | Display detection window }";
}  // namespace

int main(int argc, char ** argv)
{
  cv::CommandLineParser cli(argc, argv, kKeys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const auto input_path = cli.get<std::string>(0);
  const auto config_path = cli.get<std::string>("config");
  const auto color_override = cli.get<std::string>("color");
  const int max_frames = cli.get<int>("max-frames");
  const bool display = cli.has("display");

  try {
    rm_detector::Detector detector(config_path);
    if (!color_override.empty()) {
      if (color_override == "red" || color_override == "0") {
        detector.set_detect_color(rm_detector::Color::red);
      } else if (color_override == "blue" || color_override == "1") {
        detector.set_detect_color(rm_detector::Color::blue);
      } else {
        std::cerr << "Invalid --color: " << color_override << " (use red or blue)\n";
        return 1;
      }
    }

    // Try image first if not a video
    cv::VideoCapture cap(input_path);
    std::vector<double> times_ms;
    std::map<std::string, size_t> class_counts;
    size_t frames = 0;
    size_t frames_with_armors = 0;

    auto process_frame = [&](cv::Mat & frame) {
      const auto t0 = std::chrono::steady_clock::now();
      const auto sp_armors = rm_detector::detect_sp(detector, frame);
      const auto t1 = std::chrono::steady_clock::now();
      const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
      times_ms.push_back(ms);
      ++frames;
      if (!sp_armors.empty()) {
        ++frames_with_armors;
        for (const auto & a : sp_armors) {
          class_counts[auto_aim::ARMOR_NAMES[a.name]]++;
        }
      }
      if (display) {
        detector.drawResults(frame);
        cv::imshow("rm_detector", frame);
      }
    };

    if (cap.isOpened()) {
      cv::Mat frame;
      while (cap.read(frame)) {
        process_frame(frame);
        if (display && cv::waitKey(1) == 'q') break;
        if (max_frames > 0 && static_cast<int>(frames) >= max_frames) break;
      }
    } else {
      cv::Mat img = cv::imread(input_path, cv::IMREAD_COLOR);
      if (img.empty()) {
        std::cerr << "Failed to open video or image: " << input_path << "\n";
        return 1;
      }
      process_frame(img);
      if (display) cv::waitKey(0);
    }

    if (times_ms.empty()) {
      std::cerr << "No frames processed.\n";
      return 1;
    }

    double sum_ms = 0.0;
    for (double t : times_ms) sum_ms += t;
    std::sort(times_ms.begin(), times_ms.end());
    const double avg_ms = sum_ms / static_cast<double>(times_ms.size());
    const double p95_ms = times_ms[static_cast<size_t>(0.95 * (times_ms.size() - 1))];

    std::cout << std::fixed << std::setprecision(2) << "Frames: " << frames
              << " | Frames with detections: " << frames_with_armors
              << " | Avg: " << avg_ms << " ms | P95: " << p95_ms << " ms\n";
    for (const auto & [name, count] : class_counts) {
      std::cout << "  " << name << ": " << count << "\n";
    }
  } catch (const std::exception & e) {
    std::cerr << "Error: " << e.what() << "\n";
    return 1;
  }

  return 0;
}
