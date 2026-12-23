#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "tasks/rm_detector/config.hpp"
#include "tasks/rm_detector/detector.hpp"
#include "tasks/rm_detector/sp_adapter.hpp"

#ifdef RM_DETECTOR_HAS_UPSTREAM_REF
#include "armor_detector/detector.hpp"
#endif

namespace
{
namespace fs = std::filesystem;

const std::string kKeys =
  "{help h usage ? |                          | Print help message }"
  "{@dataset       |                          | Dataset root directory (B0..B5,BS,R0..R5,RS) }"
  "{c config       | configs/rm_detector.yaml | Detector YAML config path }"
  "{thres          | -1                       | Override binary_thres (0-255, -1 = use YAML) }"
  "{pad            | 24                       | Black border padding in pixels around tight crops }"
  "{min-size       | 0                        | Skip images smaller than min(w,h) < min-size }"
  "{check-ab       | true                     | Verify 100% A/B equivalence with upstream rm_auto_aim }";

struct ClassSpec
{
  std::string dir;
  rm_detector::Color color;
  std::string expected_number;  // empty for B0/R0 (negative)
  bool is_negative = false;
};

struct ClassStats
{
  size_t total = 0;
  size_t detected = 0;          // >= 1 armor detected
  size_t correct_label = 0;     // top-confidence armor matches expected_number
  size_t wrong_label = 0;       // detected but wrong number
  size_t ab_mismatches = 0;     // mismatch vs upstream rm_auto_aim
  std::map<std::string, size_t> pred_hist;
};

bool is_image_ext(const fs::path & p)
{
  std::string ext = p.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
  return ext == ".jpg" || ext == ".jpeg" || ext == ".png" || ext == ".bmp";
}

#ifdef RM_DETECTOR_HAS_UPSTREAM_REF
bool armors_match_upstream(
  const std::vector<rm_detector::Armor> & got, const std::vector<rm_auto_aim::Armor> & exp)
{
  if (got.size() != exp.size()) return false;
  for (size_t i = 0; i < got.size(); ++i) {
    const auto & g = got[i];
    const auto & e = exp[i];
    if (static_cast<int>(g.type) != static_cast<int>(e.type)) return false;
    if (g.number != e.number) return false;
    if (std::abs(g.confidence - e.confidence) > 1e-5f) return false;
    if (std::abs(g.center.x - e.center.x) > 1e-4f || std::abs(g.center.y - e.center.y) > 1e-4f) {
      return false;
    }
    if (g.left_light.color != e.left_light.color || g.right_light.color != e.right_light.color) {
      return false;
    }
  }
  return true;
}
#endif

}  // namespace

int main(int argc, char ** argv)
{
  cv::CommandLineParser cli(argc, argv, kKeys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const auto dataset_root = cli.get<std::string>(0);
  if (dataset_root.empty()) {
    std::cerr << "Usage: rm_detector_dataset_eval <dataset_dir> [--config=...] [--thres=...] [--pad=24]\n";
    return 1;
  }
  const auto config_path = cli.get<std::string>("config");
  const int thres_override = cli.get<int>("thres");
  const int pad = cli.get<int>("pad");
  const int min_size = cli.get<int>("min-size");
  const bool check_ab = cli.get<bool>("check-ab");

  const std::vector<ClassSpec> specs = {
    {"B1", rm_detector::Color::blue, "1", false},
    {"B2", rm_detector::Color::blue, "2", false},
    {"B3", rm_detector::Color::blue, "3", false},
    {"B4", rm_detector::Color::blue, "4", false},
    {"B5", rm_detector::Color::blue, "5", false},
    {"BS", rm_detector::Color::blue, "guard", false},
    {"B0", rm_detector::Color::blue, "", true},
    {"R1", rm_detector::Color::red, "1", false},
    {"R2", rm_detector::Color::red, "2", false},
    {"R3", rm_detector::Color::red, "3", false},
    {"R4", rm_detector::Color::red, "4", false},
    {"R5", rm_detector::Color::red, "5", false},
    {"RS", rm_detector::Color::red, "guard", false},
    {"R0", rm_detector::Color::red, "", true},
  };

  try {
    auto cfg = rm_detector::load_config(config_path);
    if (thres_override >= 0) cfg.binary_thres = thres_override;
    rm_detector::Detector detector(cfg);

#ifdef RM_DETECTOR_HAS_UPSTREAM_REF
    rm_auto_aim::Detector::LightParams ul{cfg.light.min_ratio, cfg.light.max_ratio, cfg.light.max_angle};
    rm_auto_aim::Detector::ArmorParams ua{
      cfg.armor.min_light_ratio,
      cfg.armor.min_small_center_distance,
      cfg.armor.max_small_center_distance,
      cfg.armor.min_large_center_distance,
      cfg.armor.max_large_center_distance,
      cfg.armor.max_angle};
    rm_auto_aim::Detector upstream(cfg.binary_thres, static_cast<int>(cfg.detect_color), ul, ua);
    upstream.classifier = std::make_unique<rm_auto_aim::NumberClassifier>(
      cfg.model_path, cfg.label_path, cfg.classifier_threshold, cfg.ignore_classes);
#endif

    size_t pos_total = 0, pos_detected = 0, pos_correct = 0;
    size_t neg_total = 0, neg_fp = 0;
    size_t total_ab_checked = 0, total_ab_mismatches = 0;
    double total_ms = 0.0;
    size_t total_imgs = 0;

    std::cout << "Dataset: " << dataset_root << " | binary_thres=" << cfg.binary_thres
              << " | pad=" << pad << " | min_size=" << min_size << "\n";
    std::cout << std::left << std::setw(6) << "Class" << std::right << std::setw(7) << "Total"
              << std::setw(10) << "Detected" << std::setw(10) << "DetRate%"
              << std::setw(10) << "Correct" << std::setw(10) << "ClsAcc%"
              << std::setw(10) << "E2EAcc%" << std::setw(8) << "AB_Err" << "\n";
    std::cout << std::string(71, '-') << "\n";

    for (const auto & spec : specs) {
      const fs::path dir = fs::path(dataset_root) / spec.dir;
      if (!fs::is_directory(dir)) continue;

      ClassStats st;
      detector.set_detect_color(spec.color);
#ifdef RM_DETECTOR_HAS_UPSTREAM_REF
      upstream.detect_color = static_cast<int>(spec.color);
#endif

      std::vector<fs::path> files;
      for (const auto & entry : fs::directory_iterator(dir)) {
        if (entry.is_regular_file() && is_image_ext(entry.path())) {
          files.push_back(entry.path());
        }
      }
      std::sort(files.begin(), files.end());

      for (const auto & file : files) {
        cv::Mat raw = cv::imread(file.string(), cv::IMREAD_COLOR);
        if (raw.empty()) continue;
        if (min_size > 0 && std::min(raw.cols, raw.rows) < min_size) continue;

        cv::Mat img = raw;
        if (pad > 0) {
          cv::copyMakeBorder(
            raw, img, pad, pad, pad, pad, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
        }

        const auto t0 = std::chrono::steady_clock::now();
        const auto armors = detector.detect(img);
        const auto sp_armors = rm_detector::to_sp_armors(armors, img.size());
        const auto t1 = std::chrono::steady_clock::now();
        total_ms += std::chrono::duration<double, std::milli>(t1 - t0).count();
        ++total_imgs;
        ++st.total;

        if (sp_armors.size() != armors.size()) {
          throw std::runtime_error("sp_adapter size mismatch on " + file.string());
        }

#ifdef RM_DETECTOR_HAS_UPSTREAM_REF
        if (check_ab) {
          cv::Mat rgb;
          cv::cvtColor(img, rgb, cv::COLOR_BGR2RGB);
          const auto exp = upstream.detect(rgb);
          ++total_ab_checked;
          if (!armors_match_upstream(armors, exp)) {
            ++st.ab_mismatches;
            ++total_ab_mismatches;
          }
        }
#endif

        if (!armors.empty()) {
          ++st.detected;
          const auto best = std::max_element(
            armors.begin(), armors.end(),
            [](const rm_detector::Armor & a, const rm_detector::Armor & b) {
              return a.confidence < b.confidence;
            });
          st.pred_hist[best->number]++;
          if (!spec.is_negative) {
            if (best->number == spec.expected_number) {
              ++st.correct_label;
            } else {
              ++st.wrong_label;
            }
          }
        }
      }

      const double det_rate = st.total ? 100.0 * st.detected / st.total : 0.0;
      const double cls_acc =
        (!spec.is_negative && st.detected) ? 100.0 * st.correct_label / st.detected : 0.0;
      const double e2e_acc =
        (!spec.is_negative && st.total) ? 100.0 * st.correct_label / st.total
        : (spec.is_negative && st.total) ? 100.0 * (st.total - st.detected) / st.total
                                         : 0.0;

      std::cout << std::left << std::setw(6) << spec.dir << std::right << std::setw(7) << st.total
                << std::setw(10) << st.detected << std::setw(9) << std::fixed << std::setprecision(1)
                << det_rate << "%" << std::setw(10)
                << (spec.is_negative ? (st.total - st.detected) : st.correct_label)
                << std::setw(9) << (spec.is_negative ? 0.0 : cls_acc) << "%"
                << std::setw(9) << e2e_acc << "%" << std::setw(8) << st.ab_mismatches << "\n";

      if (spec.is_negative) {
        neg_total += st.total;
        neg_fp += st.detected;
      } else {
        pos_total += st.total;
        pos_detected += st.detected;
        pos_correct += st.correct_label;
      }
    }

    std::cout << std::string(71, '-') << "\n";
    const double pos_det_rate = pos_total ? 100.0 * pos_detected / pos_total : 0.0;
    const double pos_cls_acc = pos_detected ? 100.0 * pos_correct / pos_detected : 0.0;
    const double pos_e2e_acc = pos_total ? 100.0 * pos_correct / pos_total : 0.0;
    const double neg_fp_rate = neg_total ? 100.0 * neg_fp / neg_total : 0.0;
    const double avg_ms = total_imgs ? total_ms / total_imgs : 0.0;

    std::cout << std::fixed << std::setprecision(2)
              << "Positive (" << pos_total << " imgs): detected=" << pos_detected << " ("
              << pos_det_rate << "%), correct=" << pos_correct << ", cls_acc=" << pos_cls_acc
              << "%, e2e_acc=" << pos_e2e_acc << "%\n"
              << "Negative (" << neg_total << " imgs, B0+R0): false_positives=" << neg_fp << " ("
              << neg_fp_rate << "%)\n"
              << "Avg time: " << avg_ms << " ms/img (" << total_imgs << " imgs)\n";
#ifdef RM_DETECTOR_HAS_UPSTREAM_REF
    if (check_ab) {
      std::cout << "Upstream A/B equivalence: " << total_ab_checked << " imgs checked, "
                << total_ab_mismatches << " mismatches\n";
      if (total_ab_mismatches > 0) return 2;
    }
#endif
  } catch (const std::exception & e) {
    std::cerr << "Error: " << e.what() << "\n";
    return 1;
  }

  return 0;
}
