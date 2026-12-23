#include "uvc_capture.hpp"
#include <stdexcept>
namespace sp_camera {
struct UvcCapture::Impl {};
UvcCapture::UvcCapture(const UvcOptions &) { throw std::runtime_error("libuvc backend not enabled; build on Linux with SP_CAMERA_ENABLE_LIBUVC=ON"); }
UvcCapture::~UvcCapture() = default;
void UvcCapture::start() { throw std::runtime_error("libuvc unavailable"); }
bool UvcCapture::read(JpegFrame &) { return false; }
void UvcCapture::stop() {}
std::string UvcCapture::close() { return {}; }
}
