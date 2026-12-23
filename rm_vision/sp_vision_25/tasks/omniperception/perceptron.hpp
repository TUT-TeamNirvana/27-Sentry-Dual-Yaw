#ifndef OMNIPERCEPTION__PERCEPTRON_HPP
#define OMNIPERCEPTION__PERCEPTRON_HPP

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "decider.hpp"
#include "detection.hpp"
#include "io/usbcamera/usbcamera.hpp"
#include "tasks/rm_detector/detector.hpp"
#include "tools/thread_safe_queue.hpp"

namespace omniperception
{

class Perceptron
{
public:
  Perceptron(
    io::USBCamera * usbcam1, io::USBCamera * usbcam2, io::USBCamera * usbcam3,
    io::USBCamera * usbcam4, const std::string & config_path);

  ~Perceptron();

  std::vector<DetectionResult> get_detection_queue();

private:
  void parallel_infer(
    io::USBCamera * cam, std::unique_ptr<rm_detector::Detector> detector, int cpu_core);

  std::vector<std::thread> threads_;
  tools::ThreadSafeQueue<DetectionResult, true> detection_queue_;

  Decider decider_;
  int opencv_num_threads_;
  int read_timeout_ms_;
  std::vector<int> cpu_cores_;
  std::atomic<bool> stop_flag_;
};

}  // namespace omniperception
#endif
