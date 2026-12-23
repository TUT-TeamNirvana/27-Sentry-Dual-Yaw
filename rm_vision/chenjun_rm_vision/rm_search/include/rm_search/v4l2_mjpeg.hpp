#pragma once
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>
namespace rm_search {
struct CompressedFrame { std::vector<uint8_t> bytes; double stamp{0}; };
class V4L2Mjpeg {
 public:
  V4L2Mjpeg(const std::string & device, unsigned width, unsigned height, unsigned fps) {
    try {
      fd_ = open(device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
      if (fd_ < 0) fail("open");
      v4l2_capability cap{};
      call(VIDIOC_QUERYCAP, &cap);
      const auto caps = cap.capabilities & V4L2_CAP_DEVICE_CAPS ? cap.device_caps : cap.capabilities;
      if (!(caps & V4L2_CAP_VIDEO_CAPTURE) || !(caps & V4L2_CAP_STREAMING))
        throw std::runtime_error("camera requires capture + streaming");
      v4l2_format format{};
      format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      format.fmt.pix.width = width; format.fmt.pix.height = height;
      format.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
      format.fmt.pix.field = V4L2_FIELD_ANY;
      call(VIDIOC_S_FMT, &format);
      if (format.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG ||
          format.fmt.pix.width != width || format.fmt.pix.height != height)
        throw std::runtime_error("requested MJPEG resolution was not accepted");
      v4l2_streamparm stream{};
      stream.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      stream.parm.capture.timeperframe.numerator = 1;
      stream.parm.capture.timeperframe.denominator = fps;
      call(VIDIOC_S_PARM, &stream);
      v4l2_requestbuffers request{};
      request.count = 4; request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      request.memory = V4L2_MEMORY_MMAP;
      call(VIDIOC_REQBUFS, &request);
      if (request.count < 2) throw std::runtime_error("insufficient V4L2 buffers");
      for (unsigned i = 0; i < request.count; ++i) {
        v4l2_buffer b{};
        b.type = request.type; b.memory = request.memory; b.index = i;
        call(VIDIOC_QUERYBUF, &b);
        void * ptr = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, b.m.offset);
        if (ptr == MAP_FAILED) fail("mmap");
        buffers_.push_back({ptr, b.length});
        call(VIDIOC_QBUF, &b);
      }
      auto type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      call(VIDIOC_STREAMON, &type);
      streaming_ = true;
    } catch (...) { close_all(); throw; }
  }
  ~V4L2Mjpeg() { close_all(); }
  V4L2Mjpeg(const V4L2Mjpeg &) = delete;
  V4L2Mjpeg & operator=(const V4L2Mjpeg &) = delete;
  // Always dequeue/requeue, including while disabled. Bounded drain discards older buffers.
  bool latest(CompressedFrame & frame, bool keep_bytes) {
    pollfd p{fd_, POLLIN, 0};
    int result;
    do { result = poll(&p, 1, 100); } while (result < 0 && errno == EINTR);
    if (result < 0) fail("poll");
    if (result == 0) return false;
    if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) fail("camera poll status");
    bool got = false;
    for (size_t n = 0; n < buffers_.size(); ++n) {
      v4l2_buffer b{};
      b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; b.memory = V4L2_MEMORY_MMAP;
      int rc;
      do { rc = ioctl(fd_, VIDIOC_DQBUF, &b); } while (rc < 0 && errno == EINTR);
      if (rc < 0 && errno == EAGAIN) break;
      if (rc < 0) fail("dequeue");
      if (b.index >= buffers_.size() || b.bytesused > buffers_[b.index].length)
        throw std::runtime_error("invalid V4L2 buffer");
      if ((b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) != V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC)
        throw std::runtime_error("camera must expose monotonic capture timestamps");
      if (!(b.flags & V4L2_BUF_FLAG_ERROR)) {
        frame.stamp = b.timestamp.tv_sec + b.timestamp.tv_usec * 1e-6;
        frame.bytes.clear();
        if (keep_bytes) {
          auto ptr = static_cast<const uint8_t *>(buffers_[b.index].data);
          frame.bytes.assign(ptr, ptr + b.bytesused);
        }
        got = true;
      }
      call(VIDIOC_QBUF, &b);
    }
    return got;
  }
 private:
  struct Buffer { void * data; size_t length; };
  int fd_{-1}; bool streaming_{false}; std::vector<Buffer> buffers_;
  [[noreturn]] static void fail(const char * operation) {
    throw std::runtime_error(std::string(operation) + ": " + std::strerror(errno));
  }
  void call(unsigned long request, void * arg) {
    int result;
    do { result = ioctl(fd_, request, arg); } while (result < 0 && errno == EINTR);
    if (result < 0) fail("V4L2 ioctl");
  }
  void close_all() noexcept {
    if (fd_ < 0) return;
    auto type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (streaming_) ioctl(fd_, VIDIOC_STREAMOFF, &type);
    for (auto & b : buffers_) munmap(b.data, b.length);
    close(fd_); fd_ = -1;
  }
};
}
