#pragma once
#include <functional>
#include "v4l2_capture.hpp"
namespace sp_camera {
struct UvcOptions {
  std::string usb_port; // physical path, e.g. fc880000.usb-1.2.1 (optional when serial is set)
  std::string serial;   // USB iSerial / device name, e.g. JR01 (port-independent when set)
  uint32_t width=1600, height=1300, fps=10, payload=512;
  size_t input_capacity=8*1024*1024;
  int exposure = -1;            // -1: preserve device control; >= 0: manual AE + absolute exposure (0.1ms)
  int gamma = -1;               // -1: preserve device control; >= 0: UVC gamma
  int gain = -1;                // -1: preserve device control; >= 0: UVC gain
  int white_balance_temp = -1;  // -1: enable AWB (auto white balance); 2800..6500: disable AWB + manual temperature (K)
};
// Linux-only adapter. It owns the interfaces until close(), independently of stop().
class UvcCapture {
 public:
  explicit UvcCapture(const UvcOptions & options);
  ~UvcCapture();
  UvcCapture(const UvcCapture &) = delete;
  UvcCapture & operator=(const UvcCapture &) = delete;
  void start();
  bool read(JpegFrame & frame);
  void stop(); // join callbacks; does not release/rebind any interfaces
  std::string close(); // only after every camera's producer has stopped
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
