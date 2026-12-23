#include "usbcamera.hpp"
#include <csignal>
#include <iostream>
#include <vector>
namespace { volatile std::sig_atomic_t quit = 0; void signal_stop(int) { quit=1; } }
int main(int argc, char ** argv) {
  if (argc < 3) { std::cerr << "usage: usb_capture_cli CONFIG CAMERA_KEY [CAMERA_KEY ...]\n"; return 2; }
  std::signal(SIGINT,signal_stop); std::signal(SIGTERM,signal_stop);
  try {
    std::vector<std::string> keys(argv+2,argv+argc);
    io::USBCameraGroup cameras(keys,argv[1]);
    while (!quit) {
      for (size_t i=0;i<keys.size();++i) {
        auto * camera=&cameras.at(i);
        sp_camera::Frame frame;
        const auto status=camera->read_frame(frame);
        if (status==sp_camera::ReadStatus::error) throw std::runtime_error(camera->error());
        if (status==sp_camera::ReadStatus::stopped) return 1;
        if (status==sp_camera::ReadStatus::frame)
          std::cout << frame.camera << " seq=" << frame.sequence << ' ' << frame.bgr.cols << 'x'
                    << frame.bgr.rows << " BGR stride=" << frame.bgr.step
                    << " timestamp=" << frame.timestamp_source << '\n';
      }
    }
    cameras.stop();
    if(!cameras.error().empty()) throw std::runtime_error(cameras.error());
    return 0;
  } catch (const std::exception & e) { std::cerr << e.what() << '\n'; return 1; }
}
