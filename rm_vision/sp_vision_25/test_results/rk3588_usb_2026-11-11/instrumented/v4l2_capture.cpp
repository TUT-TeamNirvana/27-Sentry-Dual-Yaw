#include "bench_metrics.hpp"
#include "v4l2_capture.hpp"
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#include <time.h>
#include <cerrno>
#include <cmath>
#include <algorithm>
#include <cstring>
#include <iostream>
#include <stdexcept>

namespace sp_camera {
namespace {
int call(int fd, unsigned long request, void * arg) {
  int r; do { r = ioctl(fd, request, arg); } while (r < 0 && errno == EINTR); return r;
}
void checked(int fd, unsigned long request, void * arg, const char * what) {
  if (call(fd, request, arg) < 0) throw std::runtime_error(std::string(what) + ": " + std::strerror(errno));
}
}
struct V4l2Capture::Impl {
  struct Mapping { void * data = MAP_FAILED; size_t size = 0; };
  int fd = -1;
  bool streaming = false;
  std::vector<Mapping> maps;
  ~Impl() {
    if (streaming) { int type = V4L2_BUF_TYPE_VIDEO_CAPTURE; call(fd, VIDIOC_STREAMOFF, &type); }
    for (auto & m : maps) if (m.data != MAP_FAILED) munmap(m.data, m.size);
    if (fd >= 0) ::close(fd);
  }
  void control(uint32_t id, int value) {
    if (value < 0) return;
    v4l2_control c{}; c.id=id; c.value=value;
    // Settings in the new backend must not silently fail.
    checked(fd, VIDIOC_S_CTRL, &c, "V4L2 control");
  }
};
V4l2Capture::V4l2Capture(const CaptureOptions & o) : impl_(std::make_unique<Impl>()) {
  auto & p = *impl_;
  if (!o.width || !o.height || !std::isfinite(o.fps) || o.fps <= 0 || o.fps > 1000)
    throw std::invalid_argument("invalid V4L2 capture geometry/fps");
  p.fd = ::open(o.device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
  if (p.fd < 0) throw std::runtime_error("open " + o.device + ": " + std::strerror(errno));
  v4l2_capability caps{}; checked(p.fd, VIDIOC_QUERYCAP, &caps, "VIDIOC_QUERYCAP");
  const auto flags = (caps.capabilities & V4L2_CAP_DEVICE_CAPS) ? caps.device_caps : caps.capabilities;
  if (!(flags & V4L2_CAP_VIDEO_CAPTURE) || !(flags & V4L2_CAP_STREAMING))
    throw std::runtime_error("camera requires single-plane streaming capture");
  v4l2_format f{}; f.type=V4L2_BUF_TYPE_VIDEO_CAPTURE;
  f.fmt.pix.width=o.width; f.fmt.pix.height=o.height; f.fmt.pix.pixelformat=V4L2_PIX_FMT_MJPEG;
  f.fmt.pix.field=V4L2_FIELD_ANY;
  checked(p.fd, VIDIOC_S_FMT, &f, "VIDIOC_S_FMT");
  if (f.fmt.pix.width != o.width || f.fmt.pix.height != o.height || f.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG)
    throw std::runtime_error("camera did not negotiate requested MJPEG geometry");
  v4l2_streamparm parm{}; parm.type=V4L2_BUF_TYPE_VIDEO_CAPTURE;
  parm.parm.capture.timeperframe.numerator=1000;
  parm.parm.capture.timeperframe.denominator=static_cast<uint32_t>(std::llround(o.fps*1000));
  checked(p.fd, VIDIOC_S_PARM, &parm, "VIDIOC_S_PARM");
  const auto & rate=parm.parm.capture.timeperframe;
  if (!rate.numerator || !rate.denominator) throw std::runtime_error("camera returned invalid frame rate");
  const double actual=double(rate.denominator)/rate.numerator;
  std::clog << o.device << " negotiated MJPEG " << f.fmt.pix.width << 'x' << f.fmt.pix.height
            << " @ " << actual << " fps\n";
  if (std::abs(actual-o.fps) > std::max(0.05, o.fps*0.01))
    throw std::runtime_error("camera did not negotiate requested frame rate");
  if (o.exposure >= 0) p.control(V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_MANUAL);
  p.control(V4L2_CID_EXPOSURE_ABSOLUTE, o.exposure);
  p.control(V4L2_CID_GAMMA, o.gamma); p.control(V4L2_CID_GAIN, o.gain);
  v4l2_requestbuffers req{}; req.count=4; req.type=V4L2_BUF_TYPE_VIDEO_CAPTURE; req.memory=V4L2_MEMORY_MMAP;
  checked(p.fd, VIDIOC_REQBUFS, &req, "VIDIOC_REQBUFS");
  if (!req.count) throw std::runtime_error("camera provided no capture buffers");
  p.maps.resize(req.count);
  for (uint32_t i=0; i<req.count; ++i) {
    v4l2_buffer b{}; b.type=req.type; b.memory=req.memory; b.index=i;
    checked(p.fd, VIDIOC_QUERYBUF, &b, "VIDIOC_QUERYBUF");
    p.maps[i].size=b.length;
    p.maps[i].data=mmap(nullptr,b.length,PROT_READ|PROT_WRITE,MAP_SHARED,p.fd,b.m.offset);
    if (p.maps[i].data == MAP_FAILED) throw std::runtime_error("V4L2 mmap failed");
    checked(p.fd, VIDIOC_QBUF, &b, "VIDIOC_QBUF");
  }
  int type=V4L2_BUF_TYPE_VIDEO_CAPTURE;
  checked(p.fd, VIDIOC_STREAMON, &type, "VIDIOC_STREAMON"); p.streaming=true;
}
V4l2Capture::~V4l2Capture() = default;
bool V4l2Capture::read(JpegFrame & out) {
  auto & p=*impl_;
  pollfd wait{p.fd, POLLIN, 0};
  int r=poll(&wait,1,100);
  if (r < 0 && errno == EINTR) return false;
  if (r < 0) throw std::runtime_error("V4L2 poll failed");
  if (!r) return false;
  if (wait.revents & (POLLERR|POLLHUP|POLLNVAL)) throw std::runtime_error("V4L2 device disconnected/poll error");
  v4l2_buffer b{}; b.type=V4L2_BUF_TYPE_VIDEO_CAPTURE; b.memory=V4L2_MEMORY_MMAP;
  if (call(p.fd, VIDIOC_DQBUF, &b) < 0) {
    if (errno == EAGAIN) return false;
    throw std::runtime_error("V4L2 dequeue failed");
  }
  try {
    if (b.index >= p.maps.size() || b.bytesused > p.maps[b.index].size)
      throw std::runtime_error("invalid V4L2 buffer bounds");
    bench::capture.flags=b.flags;
    bench::capture.raw_timestamp_us=int64_t(b.timestamp.tv_sec)*1000000+b.timestamp.tv_usec;
    if (b.flags & V4L2_BUF_FLAG_ERROR) ++bench::capture.error_buffers;
    if (!b.bytesused) ++bench::capture.empty_buffers;
    if ((b.flags & V4L2_BUF_FLAG_ERROR) || !b.bytesused) {
      checked(p.fd,VIDIOC_QBUF,&b,"VIDIOC_QBUF"); return false;
    }
    JpegFrame value;
    auto * bytes=static_cast<const uint8_t *>(p.maps[b.index].data);
    value.bytes.assign(bytes,bytes+b.bytesused);
    value.sequence=b.sequence;
    const auto now=std::chrono::steady_clock::now();
    // Convert CLOCK_MONOTONIC using an observed clock offset; steady_clock's epoch
    // is deliberately not assumed by the C++ interface.
    timespec mono{};
    if ((b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC &&
        (b.timestamp.tv_sec || b.timestamp.tv_usec) && clock_gettime(CLOCK_MONOTONIC,&mono)==0) {
      const auto age=std::chrono::seconds(mono.tv_sec-b.timestamp.tv_sec) +
        std::chrono::nanoseconds(mono.tv_nsec) - std::chrono::microseconds(b.timestamp.tv_usec);
      if (age < std::chrono::nanoseconds::zero()) throw std::runtime_error("future V4L2 timestamp");
      value.timestamp=now-std::chrono::duration_cast<std::chrono::steady_clock::duration>(age);
      value.timestamp_source="v4l2_monotonic";
    } else { value.timestamp=now; value.timestamp_source="host_dequeue"; }
    checked(p.fd,VIDIOC_QBUF,&b,"VIDIOC_QBUF");
    out=std::move(value); return true;
  } catch (...) {
    call(p.fd,VIDIOC_QBUF,&b); throw;
  }
}
}
