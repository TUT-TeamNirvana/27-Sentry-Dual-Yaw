#include "daheng.hpp"

#include "tools/logger.hpp"
#include "tools/yaml.hpp"

#include <cerrno>
#include <cmath>
#include <sched.h>
#include <system_error>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <string>

namespace io
{
namespace
{
void checked(GX_STATUS status, const char * operation)
{
  if (status != GX_STATUS_SUCCESS) {
    throw std::runtime_error(
      std::string("Daheng Galaxy: ") + operation + " status=" + std::to_string(status));
  }
}

void configure_transfer(
  GX_DEV_HANDLE handle, const YAML::Node & config, const char * key, GX_FEATURE_ID_CMD id)
{
  GX_INT_RANGE range{};
  int64_t actual;
  const auto range_status = GXGetIntRange(handle, id, &range);
  if (config[key]) {
    checked(range_status, key);
    const auto value = config[key].as<int64_t>();
    if (value <= 0 || value < range.nMin || value > range.nMax ||
        (range.nInc > 0 && (value - range.nMin) % range.nInc != 0)) {
      throw std::invalid_argument(std::string("Daheng: invalid ") + key + "=" + std::to_string(value));
    }
    checked(GXSetInt(handle, id, value), key);
    checked(GXGetInt(handle, id, &actual), key);
    if (actual != value) {
      throw std::runtime_error(std::string("Daheng: readback mismatch for ") + key);
    }
  } else {
    const auto status = GXGetInt(handle, id, &actual);
    if (status != GX_STATUS_SUCCESS) {
      tools::logger()->warn("Daheng: {} unavailable status={}", key, status);
      return;
    }
  }
  if (range_status == GX_STATUS_SUCCESS) {
    tools::logger()->info("Daheng: {}={} range=[{},{}] step={}", key, actual, range.nMin, range.nMax, range.nInc);
  } else {
    tools::logger()->warn("Daheng: {}={} range status={}", key, actual, range_status);
  }
}

void log_stream_stats(GX_DEV_HANDLE handle, const char * event)
{
  int64_t delivered, lost, incomplete;
  const auto a = GXGetInt(handle, GX_DS_INT_DELIVERED_FRAME_COUNT, &delivered);
  const auto b = GXGetInt(handle, GX_DS_INT_LOST_FRAME_COUNT, &lost);
  const auto c = GXGetInt(handle, GX_DS_INT_INCOMPLETE_FRAME_COUNT, &incomplete);
  if (a != GX_STATUS_SUCCESS || b != GX_STATUS_SUCCESS || c != GX_STATUS_SUCCESS) {
    tools::logger()->warn("Daheng {} counter status delivered={} lost={} incomplete={}", event, a, b, c);
    return;
  }
  tools::logger()->info("Daheng {} delivered={} lost={} incomplete={}", event, delivered, lost, incomplete);
}

void convert_to_bgr(const GX_FRAME_BUFFER & frame, int64_t fallback_format, cv::Mat & out_bgr)
{
  const int w = frame.nWidth;
  const int h = frame.nHeight;
  if (w <= 0 || h <= 0 || frame.pImgBuf == nullptr) {
    throw std::runtime_error("Daheng Galaxy: invalid frame dimensions or null buffer");
  }

  // Reuse caller-owned BGR buffer when shape/type already match to avoid per-frame 6.9MB mmap/page-fault.
  out_bgr.create(h, w, CV_8UC3);

  const int64_t fmt = (frame.nPixelFormat != 0) ? frame.nPixelFormat : fallback_format;
  switch (fmt) {
    case GX_PIXEL_FORMAT_BAYER_GR8:
      cv::cvtColor(cv::Mat(h, w, CV_8UC1, frame.pImgBuf), out_bgr, cv::COLOR_BayerGR2RGB);
      return;
    case GX_PIXEL_FORMAT_BAYER_RG8:
      cv::cvtColor(cv::Mat(h, w, CV_8UC1, frame.pImgBuf), out_bgr, cv::COLOR_BayerRG2RGB);
      return;
    case GX_PIXEL_FORMAT_BAYER_GB8:
      cv::cvtColor(cv::Mat(h, w, CV_8UC1, frame.pImgBuf), out_bgr, cv::COLOR_BayerGB2RGB);
      return;
    case GX_PIXEL_FORMAT_BAYER_BG8:
      cv::cvtColor(cv::Mat(h, w, CV_8UC1, frame.pImgBuf), out_bgr, cv::COLOR_BayerBG2RGB);
      return;
    case GX_PIXEL_FORMAT_MONO8:
      cv::cvtColor(cv::Mat(h, w, CV_8UC1, frame.pImgBuf), out_bgr, cv::COLOR_GRAY2BGR);
      return;
    case GX_PIXEL_FORMAT_RGB8:
      cv::cvtColor(cv::Mat(h, w, CV_8UC3, frame.pImgBuf), out_bgr, cv::COLOR_RGB2BGR);
      return;
    case GX_PIXEL_FORMAT_BGR8:
      cv::Mat(h, w, CV_8UC3, frame.pImgBuf).copyTo(out_bgr);
      return;
    default:
      throw std::runtime_error(
        "Daheng Galaxy: unsupported pixel format=" + std::to_string(fmt));
  }
}
}  // namespace

Daheng::Daheng(const YAML::Node & config)
{
  const auto serial = tools::read<std::string>(config, "serial");
  const auto exposure_ms = tools::read<double>(config, "exposure_ms");
  const auto gain = tools::read<double>(config, "gain");
  timeout_ms_ = tools::read<int>(config, "grab_timeout_ms");
  const double max_fps = config["max_fps"] ? tools::read<double>(config, "max_fps") : 0.0;
  const int buffer_count = config["buffer_count"] ? tools::read<int>(config, "buffer_count") : 8;
  if (serial.empty() || !std::isfinite(exposure_ms) || exposure_ms <= 0.0 ||
      !std::isfinite(gain) || gain < 0.0 || timeout_ms_ <= 0 ||
      !std::isfinite(max_fps) || max_fps < 0.0 || buffer_count < 2 || buffer_count > 64) {
    throw std::invalid_argument("invalid Daheng Galaxy configuration");
  }

  if (config["daheng_grab_fifo_priority"]) {
    grab_fifo_priority_ = tools::read<int>(config, "daheng_grab_fifo_priority");
    if (grab_fifo_priority_ < 0 || grab_fifo_priority_ > sched_get_priority_max(SCHED_FIFO)) {
      throw std::invalid_argument("Daheng: daheng_grab_fifo_priority outside 0..SCHED_FIFO max");
    }
  }

  checked(GXInitLib(), "GXInitLib");
  lib_initialized_ = true;

  try {
    uint32_t dev_num = 0;
    checked(GXUpdateDeviceList(&dev_num, 1000), "GXUpdateDeviceList");
    if (dev_num == 0) {
      throw std::runtime_error("Daheng Galaxy: no camera detected");
    }

    GX_OPEN_PARAM open_param{};
    std::string sn_copy = serial;
    open_param.pszContent = sn_copy.data();
    open_param.openMode = GX_OPEN_SN;
    open_param.accessMode = GX_ACCESS_EXCLUSIVE;
    checked(GXOpenDevice(&open_param, &handle_), "GXOpenDevice(SN)");

    checked(GXSetEnum(handle_, GX_ENUM_TRIGGER_MODE, GX_TRIGGER_MODE_OFF), "SetTriggerMode");
    checked(GXSetEnum(handle_, GX_ENUM_EXPOSURE_AUTO, GX_EXPOSURE_AUTO_OFF), "SetExposureAuto");
    checked(GXSetFloat(handle_, GX_FLOAT_EXPOSURE_TIME, exposure_ms * 1000.0), "SetExposureTime");
    checked(GXSetEnum(handle_, GX_ENUM_GAIN_AUTO, GX_GAIN_AUTO_OFF), "SetGainAuto");
    checked(GXSetFloat(handle_, GX_FLOAT_GAIN, gain), "SetGain");
    if (max_fps > 0.0) {
      checked(
        GXSetEnum(
          handle_, GX_ENUM_ACQUISITION_FRAME_RATE_MODE, GX_ACQUISITION_FRAME_RATE_MODE_ON),
        "SetAcquisitionFrameRateMode(ON)");
      checked(
        GXSetFloat(handle_, GX_FLOAT_ACQUISITION_FRAME_RATE, max_fps),
        "SetAcquisitionFrameRate");
    } else {
      (void)GXSetEnum(
        handle_, GX_ENUM_ACQUISITION_FRAME_RATE_MODE, GX_ACQUISITION_FRAME_RATE_MODE_OFF);
    }
    const auto limit_status = GXSetEnum(
      handle_, GX_ENUM_DEVICE_LINK_THROUGHPUT_LIMIT_MODE,
      GX_DEVICE_LINK_THROUGHPUT_LIMIT_MODE_OFF);
    if (limit_status != GX_STATUS_SUCCESS) {
      tools::logger()->warn("Daheng: disable throughput limit status={}", limit_status);
    }
    int64_t mode, limit;
    const auto mode_status = GXGetEnum(handle_, GX_ENUM_DEVICE_LINK_THROUGHPUT_LIMIT_MODE, &mode);
    if (mode_status == GX_STATUS_SUCCESS) {
      tools::logger()->info("Daheng: throughput_limit_mode={}", mode);
      if (mode == GX_DEVICE_LINK_THROUGHPUT_LIMIT_MODE_ON) {
        const auto status = GXGetInt(handle_, GX_INT_DEVICE_LINK_THROUGHPUT_LIMIT, &limit);
        if (status == GX_STATUS_SUCCESS) {
          tools::logger()->info("Daheng: throughput_limit={}", limit);
        } else {
          tools::logger()->warn("Daheng: throughput_limit read status={}", status);
        }
      }
    } else {
      tools::logger()->warn("Daheng: throughput_limit_mode read status={}", mode_status);
    }

    bool has_wb = false;
    if (GXIsImplemented(handle_, GX_ENUM_BALANCE_WHITE_AUTO, &has_wb) == GX_STATUS_SUCCESS && has_wb) {
      (void)GXSetEnum(handle_, GX_ENUM_BALANCE_WHITE_AUTO, GX_BALANCE_WHITE_AUTO_CONTINUOUS);
    }

    // Zero-backlog latest-frame policy: discard stale frames when producer > consumer.
    checked(
      GXSetAcqusitionBufferNumber(handle_, static_cast<uint64_t>(buffer_count)),
      "SetAcqusitionBufferNumber");
    checked(
      GXSetEnum(
        handle_, GX_DS_ENUM_STREAM_BUFFER_HANDLING_MODE,
        GX_DS_STREAM_BUFFER_HANDLING_MODE_NEWEST_ONLY),
      "SetStreamBufferHandlingMode(NewestOnly)");

    configure_transfer(handle_, config, "daheng_transfer_size", GX_DS_INT_STREAM_TRANSFER_SIZE);
    configure_transfer(handle_, config, "daheng_urb_count", GX_DS_INT_STREAM_TRANSFER_NUMBER_URB);
    checked(GXGetInt(handle_, GX_INT_WIDTH, &width_), "GetWidth");
    checked(GXGetInt(handle_, GX_INT_HEIGHT, &height_), "GetHeight");
    checked(GXGetEnum(handle_, GX_ENUM_PIXEL_FORMAT, &pixel_format_), "GetPixelFormat");

    checked(GXStreamOn(handle_), "GXStreamOn");
    streaming_ = true;
    log_stream_stats(handle_, "start");

    double effective_exposure_us = 0.0;
    double effective_gain = 0.0;
    double allowed_fps = 0.0;
    (void)GXGetFloat(handle_, GX_FLOAT_EXPOSURE_TIME, &effective_exposure_us);
    (void)GXGetFloat(handle_, GX_FLOAT_GAIN, &effective_gain);
    (void)GXGetFloat(handle_, GX_FLOAT_CURRENT_ACQUISITION_FRAME_RATE, &allowed_fps);
    tools::logger()->info(
      "Daheng Galaxy serial={} resolution={}x{} pixel_format={} exposure_us={:.1f} gain={:.2f} "
      "max_fps={:.1f} allowed_fps={:.1f} buffer_count={} buffer_mode=NewestOnly timeout_ms={}",
      serial, width_, height_, pixel_format_, effective_exposure_us, effective_gain, max_fps,
      allowed_fps, buffer_count, timeout_ms_);
  } catch (...) {
    cleanup();
    throw;
  }
}

Daheng::~Daheng()
{
  cleanup();
}

void Daheng::cleanup() noexcept
{
  if (handle_ != nullptr) {
    if (streaming_) {
      log_stream_stats(handle_, "stop");
      const auto st = GXStreamOff(handle_);
      if (st != GX_STATUS_SUCCESS) {
        tools::logger()->error("Daheng Galaxy GXStreamOff status={}", st);
      }
      streaming_ = false;
    }
    const auto st = GXCloseDevice(handle_);
    if (st != GX_STATUS_SUCCESS) {
      tools::logger()->error("Daheng Galaxy GXCloseDevice status={}", st);
    } else {
      tools::logger()->info("Daheng Galaxy GXCloseDevice status=0");
    }
    handle_ = nullptr;
  }
  if (lib_initialized_) {
    (void)GXCloseLib();
    lib_initialized_ = false;
  }
}

void Daheng::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  struct BufGuard
  {
    GX_DEV_HANDLE h;
    PGX_FRAME_BUFFER buf;
    ~BufGuard()
    {
      if (buf != nullptr) {
        (void)GXQBuf(h, buf);
      }
    }
  };

  constexpr int kMaxConsecutiveTimeouts = 3;
  constexpr int kMaxConsecutiveIncompleteFrames = 5;
  int consecutive_timeouts = 0;
  int consecutive_incomplete = 0;
  while (true) {
    PGX_FRAME_BUFFER frame_buf = nullptr;
    // PID 0 targets only the calling thread. Restore before logging or starting OpenCV workers.
    int previous_policy = 0;
    sched_param previous_param{};
    if (grab_fifo_priority_ > 0) {
      previous_policy = sched_getscheduler(0);
      if (previous_policy < 0 || sched_getparam(0, &previous_param) != 0) {
        throw std::system_error(errno, std::generic_category(), "Daheng: read scheduling policy");
      }
      const sched_param fifo{grab_fifo_priority_};
      if (sched_setscheduler(0, SCHED_FIFO, &fifo) != 0) {
        throw std::system_error(errno, std::generic_category(), "Daheng: set SCHED_FIFO (check LimitRTPRIO)");
      }
    }
    const GX_STATUS status = GXDQBuf(handle_, &frame_buf, timeout_ms_);
    const auto dequeued = std::chrono::steady_clock::now();
    if (grab_fifo_priority_ > 0 && sched_setscheduler(0, previous_policy, &previous_param) != 0) {
      const int error = errno;
      if (status == GX_STATUS_SUCCESS && frame_buf) (void)GXQBuf(handle_, frame_buf);
      throw std::system_error(error, std::generic_category(), "Daheng: restore scheduling policy");
    }
    if (status != GX_STATUS_SUCCESS) log_stream_stats(handle_, "dequeue_error");
    if (status == GX_STATUS_TIMEOUT) {
      ++timeout_count_;
      ++consecutive_timeouts;
      tools::logger()->warn(
        "Daheng Galaxy: GXDQBuf timeout_ms={} (consecutive={}/{}, total={})", timeout_ms_,
        consecutive_timeouts, kMaxConsecutiveTimeouts, timeout_count_);
      if (consecutive_timeouts >= kMaxConsecutiveTimeouts) {
        throw std::runtime_error(
          "Daheng Galaxy: GXDQBuf status=" + std::to_string(status) + " (" +
          std::to_string(consecutive_timeouts) + " consecutive timeouts)");
      }
      continue;
    }
    checked(status, "GXDQBuf");
    consecutive_timeouts = 0;

    if (frame_buf == nullptr) {
      throw std::runtime_error("Daheng Galaxy: GXDQBuf returned null buffer");
    }

    BufGuard guard{handle_, frame_buf};

    if (frame_buf->nStatus == GX_FRAME_STATUS_SUCCESS) {
      convert_to_bgr(*frame_buf, pixel_format_, img);
      timestamp = dequeued;
      return;
    }

    log_stream_stats(handle_, "incomplete_frame");
    ++incomplete_frame_count_;
    ++consecutive_incomplete;
    tools::logger()->warn(
      "Daheng Galaxy: skipped incomplete frame status={} frame_id={} (consecutive={}/{}, total={})",
      frame_buf->nStatus, frame_buf->nFrameID, consecutive_incomplete,
      kMaxConsecutiveIncompleteFrames, incomplete_frame_count_);
    if (consecutive_incomplete >= kMaxConsecutiveIncompleteFrames) {
      throw std::runtime_error(
        "Daheng Galaxy: " + std::to_string(kMaxConsecutiveIncompleteFrames) +
        " consecutive incomplete frames (last status=" + std::to_string(frame_buf->nStatus) + ")");
    }
  }
}
}  // namespace io
