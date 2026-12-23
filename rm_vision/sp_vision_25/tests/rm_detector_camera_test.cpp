#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "io/camera.hpp"
#include "tasks/rm_detector/detector.hpp"
#include "tasks/rm_detector/sp_adapter.hpp"
#include "tools/logger.hpp"

namespace
{
volatile std::sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

const std::string kKeys =
  "{help h usage ? |                          | Print help message }"
  "{cam-config     | configs/camera.yaml      | Industrial camera YAML config path }"
  "{det-config     | configs/rm_detector.yaml | Detector YAML config path }"
  "{color          |                          | Override detect_color (red/blue) }"
  "{frames         | 0                        | Max frames to capture (0 = until Ctrl+C) }"
  "{save-dir       |                          | Directory to save annotated PNG outputs }"
  "{d display      |                          | Display detection window }";

double percentile95(std::vector<double> v)
{
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  return v[static_cast<size_t>(0.95 * (v.size() - 1))];
}

double mean_of(const std::vector<double> & v)
{
  if (v.empty()) return 0.0;
  double sum = 0.0;
  for (double x : v) sum += x;
  return sum / static_cast<double>(v.size());
}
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

  const auto cam_config = cli.get<std::string>("cam-config");
  const auto det_config = cli.get<std::string>("det-config");
  const auto color_override = cli.get<std::string>("color");
  const int max_frames = cli.get<int>("frames");
  const auto save_dir = cli.get<std::string>("save-dir");
  const bool display = cli.has("display");

  try {
    io::Camera camera(cam_config);
    rm_detector::Detector detector(det_config);
    if (!color_override.empty()) {
      if (color_override == "red" || color_override == "0") {
        detector.set_detect_color(rm_detector::Color::red);
      } else if (color_override == "blue" || color_override == "1") {
        detector.set_detect_color(rm_detector::Color::blue);
      } else {
        std::cerr << "Invalid --color: " << color_override << " (expected red/blue)\n";
        return 2;
      }
    }

    const std::string active_color =
      (detector.get_detect_color() == rm_detector::Color::red) ? "red" : "blue";

    std::vector<double> read_ms_list;
    std::vector<double> det_ms_list;
    size_t total_frames = 0;
    size_t total_armors = 0;
    size_t total_lights = 0;
    int width = 0;
    int height = 0;

    cv::Mat best_vis;
    cv::Mat best_bin;
    size_t best_armor_count = 0;
    size_t best_light_count = 0;
    bool has_saved_candidate = false;

    const auto start_all = std::chrono::steady_clock::now();
    auto last_report = start_all;
    size_t window_frames = 0;

    while (!g_stop) {
      cv::Mat img;
      std::chrono::steady_clock::time_point ts;

      const auto t_read0 = std::chrono::steady_clock::now();
      camera.read(img, ts);
      const auto t_read1 = std::chrono::steady_clock::now();
      if (img.empty()) {
        throw std::runtime_error("Camera returned an empty frame");
      }
      width = img.cols;
      height = img.rows;

      const auto t_det0 = std::chrono::steady_clock::now();
      const auto sp_armors = rm_detector::detect_sp(detector, img);
      const auto t_det1 = std::chrono::steady_clock::now();

      const double r_ms = std::chrono::duration<double, std::milli>(t_read1 - t_read0).count();
      const double d_ms = std::chrono::duration<double, std::milli>(t_det1 - t_det0).count();
      read_ms_list.push_back(r_ms);
      det_ms_list.push_back(d_ms);

      ++total_frames;
      ++window_frames;
      const size_t n_armors = sp_armors.size();
      const size_t n_lights = detector.lights().size();
      total_armors += n_armors;
      total_lights += n_lights;

      cv::Mat vis;
      if (display || !save_dir.empty()) {
        vis = img.clone();
        detector.drawResults(vis);

        std::ostringstream hud;
        hud << std::fixed << std::setprecision(2)
            << width << "x" << height
            << " | color=" << active_color
            << " | thres=" << detector.binary_thres
            << " | read=" << r_ms << "ms"
            << " | det=" << d_ms << "ms"
            << " | lights=" << n_lights
            << " | armors=" << n_armors;
        cv::rectangle(vis, cv::Point(0, 0), cv::Point(vis.cols, 36), cv::Scalar(20, 20, 20), cv::FILLED);
        cv::putText(
          vis, hud.str(), cv::Point(12, 25), cv::FONT_HERSHEY_SIMPLEX, 0.65,
          cv::Scalar(0, 255, 255), 2);
      }

      if (!save_dir.empty()) {
        const bool better =
          !has_saved_candidate ||
          (n_armors > best_armor_count) ||
          (n_armors == best_armor_count && n_lights >= best_light_count);
        if (better) {
          has_saved_candidate = true;
          best_armor_count = n_armors;
          best_light_count = n_lights;
          best_vis = vis.clone();
          best_bin = detector.binary().clone();
        }
      }

      if (display) {
        cv::imshow("rm_detector_camera", vis);
        if (cv::waitKey(1) == 'q') break;
      }

      const auto now = std::chrono::steady_clock::now();
      const double win_sec = std::chrono::duration<double>(now - last_report).count();
      if (win_sec >= 1.0) {
        std::cout << std::fixed << std::setprecision(2)
                  << "[camera] " << (static_cast<double>(window_frames) / win_sec)
                  << " fps | read=" << r_ms << " ms | det=" << d_ms
                  << " ms | lights=" << n_lights << " | armors=" << n_armors << "\n";
        window_frames = 0;
        last_report = now;
      }

      if (max_frames > 0 && static_cast<int>(total_frames) >= max_frames) {
        break;
      }
    }

    const auto end_all = std::chrono::steady_clock::now();
    const double total_sec = std::chrono::duration<double>(end_all - start_all).count();
    const double avg_fps = (total_sec > 0.0) ? (static_cast<double>(total_frames) / total_sec) : 0.0;

    std::cout << std::fixed << std::setprecision(2)
              << "[summary] resolution=" << width << "x" << height
              << " frames=" << total_frames
              << " elapsed=" << total_sec << " s"
              << " fps=" << avg_fps
              << " read(mean/p95)=" << mean_of(read_ms_list) << "/" << percentile95(read_ms_list) << " ms"
              << " det(mean/p95)=" << mean_of(det_ms_list) << "/" << percentile95(det_ms_list) << " ms"
              << " total_lights=" << total_lights
              << " total_armors=" << total_armors << "\n";

    if (!save_dir.empty() && has_saved_candidate) {
      namespace fs = std::filesystem;
      fs::create_directories(save_dir);
      const fs::path out_dir(save_dir);
      const fs::path vis_path = out_dir / "mindvision_detect_result.png";
      const fs::path bin_path = out_dir / "mindvision_binary_mask.png";
      const fs::path comb_path = out_dir / "mindvision_combined_vis.png";

      cv::imwrite(vis_path.string(), best_vis);
      cv::imwrite(bin_path.string(), best_bin);

      cv::Mat bin_bgr;
      cv::cvtColor(best_bin, bin_bgr, cv::COLOR_GRAY2BGR);
      cv::putText(
        bin_bgr, "Binary Mask (thres=" + std::to_string(detector.binary_thres) + ")",
        cv::Point(12, 25), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2);
      cv::Mat combined;
      cv::hconcat(best_vis, bin_bgr, combined);
      cv::imwrite(comb_path.string(), combined);

      std::cout << "[saved] " << vis_path.string() << "\n"
                << "[saved] " << bin_path.string() << "\n"
                << "[saved] " << comb_path.string() << "\n";
    }
  } catch (const std::exception & e) {
    std::cerr << "Error: " << e.what() << "\n";
    return 1;
  }

  return 0;
}
