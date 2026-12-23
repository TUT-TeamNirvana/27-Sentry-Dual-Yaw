#include "v4l2_capture.hpp"
#include <stdexcept>
namespace sp_camera {
struct V4l2Capture::Impl {};
V4l2Capture::V4l2Capture(const CaptureOptions &) { throw std::runtime_error("V4L2 requires Linux"); }
V4l2Capture::~V4l2Capture() = default;
bool V4l2Capture::read(JpegFrame &) { throw std::runtime_error("V4L2 requires Linux"); }
}
