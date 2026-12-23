// Copyright 2026 rm_vision contributors. Licensed under BSD-3-Clause; see LICENSE.
#ifndef USB_CAM__RAW_FRAME_HPP_
#define USB_CAM__RAW_FRAME_HPP_
#include <cstddef>
#include <stdexcept>
#include <vector>
namespace usb_cam {
// JPEG payload length is V4L2 bytesused, never width*height*channels.
class RawFrame {
 public:
  void assign(const unsigned char * source, std::size_t bytes_used) {
    if (!source || bytes_used == 0) throw std::invalid_argument("Empty MJPEG payload");
    bytes_.assign(source, source + bytes_used);
  }
  void clear() {bytes_.clear();}
  const std::vector<unsigned char> & data() const {return bytes_;}
 private:
  std::vector<unsigned char> bytes_;
};
}
#endif
