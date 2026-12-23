#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <yaml-cpp/yaml.h>

#include <arpa/inet.h>
#include <libusb-1.0/libusb.h>
#include <libuvc/libuvc.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "CameraApi.h"
#include "decoder.hpp"
#include "detail/green_gain.hpp"
#include "detail/latest_slot.hpp"
#include "detail/usb_match.hpp"
#include "detail/uvc_probe.hpp"
#include "tasks/rm_detector/config.hpp"
#include "tasks/rm_detector/detector.hpp"
#include "tools/logger.hpp"

namespace
{
volatile std::sig_atomic_t g_stop = 0;

void on_signal(int)
{
  g_stop = 1;
}

const std::string kCliKeys =
  "{help h usage ? |                               | Print help message }"
  "{config         | configs/rk3588_sentry.yaml    | Config YAML with main, usb_cameras & rm_detector params }"
  "{serial         |                               | Optional MindVision serial override }"
  "{ports          |                               | Optional comma-separated USB ports override }"
  "{opencv-threads | -1                            | OpenCV thread count (-1 uses omniperception.opencv_num_threads) }"
  "{http-host      | 0.0.0.0                       | HTTP bind address }"
  "{http-port      | 8080                          | HTTP port (0 disables HTTP server) }"
  "{jpeg-quality   | 78                            | MJPEG quality 10..100 }"
  "{save-dir       | /tmp/omni_detector_debug_snapshots | Snapshot output directory }"
  "{d display      |                               | Show local OpenCV HighGUI window }";

void mv_checked(CameraSdkStatus status, const char * op)
{
  if (status != CAMERA_STATUS_SUCCESS) {
    throw std::runtime_error(
      std::string("MindVision SDK: ") + op + " status=" + std::to_string(status));
  }
}

class DebugMindVisionCamera
{
public:
  DebugMindVisionCamera(const YAML::Node & cfg, const std::string & serial_override)
  {
    serial_ = !serial_override.empty() ? serial_override : cfg["serial"].as<std::string>("");
    const double exposure_ms = cfg["exposure_ms"].as<double>();
    const double gamma = cfg["gamma"].as<double>();
    const int speed = cfg["frame_speed"].as<int>();
    timeout_ms_ = cfg["grab_timeout_ms"].as<int>();

    if (
      serial_.empty() || !std::isfinite(exposure_ms) || exposure_ms <= 0.0 ||
      !std::isfinite(gamma) || gamma <= 0.0 || gamma > 10.0 || timeout_ms_ <= 0) {
      throw std::invalid_argument("Invalid MindVision camera parameters in YAML");
    }

    mv_checked(CameraSdkInit(1), "CameraSdkInit");
    const int count = CameraEnumerateDeviceEx();
    if (count <= 0) {
      throw std::runtime_error(
        "MindVision enumeration found no device (count=" + std::to_string(count) + ")");
    }
    std::vector<tSdkCameraDevInfo> devices(static_cast<size_t>(count));
    int capacity = count;
    mv_checked(CameraEnumerateDevice(devices.data(), &capacity), "CameraEnumerateDevice");

    const tSdkCameraDevInfo * selected = nullptr;
    for (int i = 0; i < capacity; ++i) {
      if (serial_ == devices[static_cast<size_t>(i)].acSn) {
        if (selected != nullptr) {
          throw std::runtime_error("Duplicate MindVision serial: " + serial_);
        }
        selected = &devices[static_cast<size_t>(i)];
      }
    }
    if (selected == nullptr) {
      throw std::runtime_error("MindVision serial not found: " + serial_);
    }

    CameraHandle candidate = -1;
    mv_checked(
      CameraInit(const_cast<tSdkCameraDevInfo *>(selected), -1, -1, &candidate), "CameraInit");
    handle_ = candidate;

    try {
      tSdkCameraCapbility cap{};
      mv_checked(CameraGetCapability(handle_, &cap), "CameraGetCapability");
      max_width_ = cap.sResolutionRange.iWidthMax;
      max_height_ = cap.sResolutionRange.iHeightMax;

      bool valid_speed = false;
      for (int i = 0; i < cap.iFrameSpeedDesc; ++i) {
        if (cap.pFrameSpeedDesc[i].iIndex == speed) {
          valid_speed = true;
          break;
        }
      }
      if (!valid_speed) {
        throw std::invalid_argument("Unsupported MindVision frame_speed index");
      }

      mv_checked(CameraSetAeState(handle_, FALSE), "CameraSetAeState");
      mv_checked(CameraSetExposureTime(handle_, exposure_ms * 1000.0), "CameraSetExposureTime");
      mv_checked(
        CameraSetGamma(handle_, static_cast<int>(std::lround(gamma * 100.0))), "CameraSetGamma");
      mv_checked(CameraSetTriggerMode(handle_, 0), "CameraSetTriggerMode");
      mv_checked(CameraSetFrameSpeed(handle_, speed), "CameraSetFrameSpeed");
      mv_checked(CameraPlay(handle_), "CameraPlay");
      mv_checked(CameraSetIspOutFormat(handle_, CAMERA_MEDIA_TYPE_BGR8), "CameraSetIspOutFormat");

      tSdkImageResolution resolution{};
      double effective_us = 0.0;
      int effective_speed = -1;
      mv_checked(CameraGetImageResolution(handle_, &resolution), "CameraGetImageResolution");
      mv_checked(CameraGetExposureTime(handle_, &effective_us), "CameraGetExposureTime");
      mv_checked(CameraGetFrameSpeed(handle_, &effective_speed), "CameraGetFrameSpeed");
      effective_exposure_ms_ = effective_us / 1000.0;
      effective_gamma_ = gamma;

      tools::logger()->info(
        "[omni_debug] Opened MindVision serial={} res={}x{} exposure_ms={:.3f} gamma={:.2f} speed={}",
        serial_, resolution.iWidth, resolution.iHeight, effective_exposure_ms_, effective_gamma_,
        effective_speed);
    } catch (...) {
      if (handle_ != -1) {
        CameraUnInit(handle_);
        handle_ = -1;
      }
      throw;
    }
  }

  ~DebugMindVisionCamera()
  {
    stop();
    if (handle_ != -1) {
      CameraUnInit(handle_);
      handle_ = -1;
    }
  }

  void start()
  {
    if (capture_thread_.joinable()) return;
    quit_.store(false, std::memory_order_release);
    capture_thread_ = std::thread([this]() { capture_loop(); });
  }

  void stop()
  {
    quit_.store(true, std::memory_order_release);
    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }
  }

  double set_exposure_ms(double exposure_ms)
  {
    std::lock_guard<std::mutex> lk(ctrl_mutex_);
    mv_checked(CameraSetExposureTime(handle_, exposure_ms * 1000.0), "CameraSetExposureTime");
    double effective_us = 0.0;
    mv_checked(CameraGetExposureTime(handle_, &effective_us), "CameraGetExposureTime");
    effective_exposure_ms_ = effective_us / 1000.0;
    return effective_exposure_ms_;
  }

  double set_gamma(double gamma)
  {
    std::lock_guard<std::mutex> lk(ctrl_mutex_);
    const int gamma_int = static_cast<int>(std::lround(gamma * 100.0));
    mv_checked(CameraSetGamma(handle_, gamma_int), "CameraSetGamma");
    effective_gamma_ = static_cast<double>(gamma_int) / 100.0;
    return effective_gamma_;
  }

  double effective_exposure_ms() const
  {
    std::lock_guard<std::mutex> lk(ctrl_mutex_);
    return effective_exposure_ms_;
  }

  double effective_gamma() const
  {
    std::lock_guard<std::mutex> lk(ctrl_mutex_);
    return effective_gamma_;
  }

  const std::string & serial() const { return serial_; }

  bool snapshot_latest(
    uint64_t & last_seq, cv::Mat & out_bgr, std::chrono::steady_clock::time_point & out_capture_ts,
    double & out_read_ms, double & out_fps, uint64_t & out_frame_count, std::string & out_err)
  {
    std::lock_guard<std::mutex> lk(frame_mutex_);
    out_read_ms = read_ms_;
    out_fps = fps_;
    out_frame_count = frame_count_;
    out_err = failure_;
    if (frame_seq_ == 0 || latest_bgr_.empty()) return false;
    const bool updated = (frame_seq_ != last_seq);
    last_seq = frame_seq_;
    if (updated) {
      out_bgr = latest_bgr_.clone();
      out_capture_ts = capture_ts_;
    }
    return updated;
  }

private:
  void capture_loop()
  {
    auto win_ts = std::chrono::steady_clock::now();
    size_t win_cnt = 0;
    double cur_fps = 0.0;
    while (!quit_.load(std::memory_order_acquire)) {
      try {
        const auto t0 = std::chrono::steady_clock::now();
        tSdkFrameHead head{};
        BYTE * raw = nullptr;
        mv_checked(CameraGetImageBuffer(handle_, &head, &raw, timeout_ms_), "CameraGetImageBuffer");
        const auto cap_ts = std::chrono::steady_clock::now();

        cv::Mat result;
        CameraSdkStatus processing = CAMERA_STATUS_FAILED;
        try {
          if (
            raw == nullptr || head.iWidth <= 0 || head.iHeight <= 0 || head.iWidth > max_width_ ||
            head.iHeight > max_height_) {
            throw std::runtime_error("MindVision invalid frame dimensions");
          }
          result.create(head.iHeight, head.iWidth, CV_8UC3);
          processing = CameraImageProcess(handle_, raw, result.data, &head);
        } catch (...) {
          CameraReleaseImageBuffer(handle_, raw);
          throw;
        }
        const auto rel_st = CameraReleaseImageBuffer(handle_, raw);
        mv_checked(processing, "CameraImageProcess");
        mv_checked(rel_st, "CameraReleaseImageBuffer");
        const auto t1 = std::chrono::steady_clock::now();
        const double r_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        ++win_cnt;
        const double dt = std::chrono::duration<double>(t1 - win_ts).count();
        if (dt >= 0.5) {
          cur_fps = static_cast<double>(win_cnt) / dt;
          win_cnt = 0;
          win_ts = t1;
        }

        std::lock_guard<std::mutex> lk(frame_mutex_);
        latest_bgr_ = std::move(result);
        capture_ts_ = cap_ts;
        read_ms_ = r_ms;
        fps_ = cur_fps;
        ++frame_seq_;
        ++frame_count_;
        failure_.clear();
      } catch (const std::exception & e) {
        std::lock_guard<std::mutex> lk(frame_mutex_);
        failure_ = e.what();
      }
    }
  }

  std::string serial_;
  CameraHandle handle_ = -1;
  int timeout_ms_ = 100;
  int max_width_ = 0;
  int max_height_ = 0;

  mutable std::mutex ctrl_mutex_;
  double effective_exposure_ms_ = 0.0;
  double effective_gamma_ = 1.0;

  std::atomic<bool> quit_{false};
  std::thread capture_thread_;

  std::mutex frame_mutex_;
  cv::Mat latest_bgr_;
  std::chrono::steady_clock::time_point capture_ts_{};
  double read_ms_ = 0.0;
  double fps_ = 0.0;
  uint64_t frame_seq_ = 0;
  uint64_t frame_count_ = 0;
  std::string failure_;
};

struct CameraConfig
{
  std::string key;
  std::string role;
  std::string serial;
  std::string usb_port;
  std::string decoder_backend = "mpp";
  uint32_t width = 1600;
  uint32_t height = 1300;
  uint32_t fps = 10;
  uint32_t payload = 512;
  size_t pool_size = 3;
  int decode_timeout_ms = 100;
  size_t input_capacity = 8 * 1024 * 1024;
  int init_exposure = -1;
  int init_gamma = -1;
  int init_gain = -1;
  int init_wb_temp = -1;
  double init_green_gain = 1.0;
};

struct UvcControlState
{
  bool ae_manual = false;
  int exposure = 166;
  int gamma = 300;
  int gain = 16;
  bool wb_auto = true;
  int wb_temp = 4600;
  double green_gain = 1.0;
  bool ae_supported = false;
  bool exp_supported = false;
  bool gamma_supported = false;
  bool gain_supported = false;
  bool wb_auto_supported = false;
  bool wb_temp_supported = false;
};

std::vector<std::string> split_csv(const std::string & s)
{
  std::vector<std::string> out;
  size_t pos = 0;
  while (pos <= s.size()) {
    const size_t comma = s.find(',', pos);
    std::string item =
      (comma == std::string::npos) ? s.substr(pos) : s.substr(pos, comma - pos);
    const size_t first = item.find_first_not_of(" \t");
    const size_t last = item.find_last_not_of(" \t");
    if (first != std::string::npos) {
      out.push_back(item.substr(first, last - first + 1));
    } else if (!s.empty()) {
      out.emplace_back();
    }
    if (comma == std::string::npos) break;
    pos = comma + 1;
  }
  return out;
}

void uvc_check(int rc, const char * op)
{
  if (rc < 0) {
    throw std::runtime_error(
      std::string(op) + ": " + uvc_strerror(static_cast<uvc_error_t>(rc)));
  }
}

class DebugUvcCamera
{
public:
  explicit DebugUvcCamera(CameraConfig cfg) : cfg_(std::move(cfg))
  {
    const std::string target = sp_camera::usb_target_label(cfg_.serial, cfg_.usb_port);
    if (target.empty() || !cfg_.width || !cfg_.height || !cfg_.fps || cfg_.fps > 1000 ||
        (cfg_.payload != 512 && cfg_.payload != 768 && cfg_.payload != 1024) || !cfg_.input_capacity ||
        !sp_camera::valid_green_gain(cfg_.init_green_gain)) {
      throw std::invalid_argument("Invalid camera config for " + cfg_.key);
    }

    sp_camera::DecoderOptions dec_opts;
    dec_opts.width = cfg_.width;
    dec_opts.height = cfg_.height;
    dec_opts.pool_size = cfg_.pool_size;
    dec_opts.timeout_ms = cfg_.decode_timeout_ms;
    dec_opts.input_capacity = cfg_.input_capacity;
    dec_opts.green_gain = cfg_.init_green_gain;
    decoder_ = sp_camera::make_decoder(cfg_.decoder_backend, dec_opts);
    ctrl_state_.green_gain = cfg_.init_green_gain;

    uvc_check(uvc_init(&uvc_ctx_, nullptr), "uvc_init");
    uvc_device_t ** devices = nullptr;
    uvc_check(uvc_get_device_list(uvc_ctx_, &devices), "uvc_get_device_list");
    struct ListGuard
    {
      uvc_device_t ** list;
      ~ListGuard() { uvc_free_device_list(list, 1); }
    } guard{devices};

    if (libusb_init(&usb_ctx_) < 0) {
      throw std::runtime_error("libusb_init failed for " + target);
    }
    libusb_device ** usb_devices = nullptr;
    const ssize_t count = libusb_get_device_list(usb_ctx_, &usb_devices);
    if (count < 0) {
      throw std::runtime_error("libusb enumeration failed");
    }
    struct UsbListGuard
    {
      libusb_device ** list;
      ~UsbListGuard() { libusb_free_device_list(list, 1); }
    } usb_guard{usb_devices};

    libusb_device * usb_selected = nullptr;
    for (ssize_t i = 0; i < count; ++i) {
      if (sp_camera::matches_usb_target(usb_devices[i], cfg_.serial, cfg_.usb_port)) {
        if (usb_selected) {
          throw std::runtime_error("Ambiguous USB camera selector: " + target);
        }
        usb_selected = usb_devices[i];
      }
    }
    if (!usb_selected) {
      throw std::runtime_error("USB camera not found: " + target);
    }
    if (libusb_get_device_speed(usb_selected) != LIBUSB_SPEED_HIGH) {
      throw std::runtime_error("Expected USB 2.0 high-speed link at " + target);
    }

    uvc_device_t * selected = nullptr;
    for (size_t i = 0; devices && devices[i]; ++i) {
      if (uvc_get_bus_number(devices[i]) == libusb_get_bus_number(usb_selected) &&
          uvc_get_device_address(devices[i]) == libusb_get_device_address(usb_selected)) {
        selected = devices[i];
        break;
      }
    }
    if (!selected) {
      throw std::runtime_error("No UVC device found at " + target);
    }

    const int rc = libusb_open(usb_selected, &restore_handle_);
    if (rc < 0) {
      throw std::runtime_error(
        "libusb_open(" + target + "): " + libusb_error_name(rc));
    }

    libusb_config_descriptor * config = nullptr;
    if (libusb_get_active_config_descriptor(usb_selected, &config) < 0) {
      throw std::runtime_error("Cannot read active USB config descriptor for " + target);
    }
    struct ConfigGuard
    {
      libusb_config_descriptor * cfg;
      ~ConfigGuard() { libusb_free_config_descriptor(cfg); }
    } cg{config};

    for (int i = 0; i < config->bNumInterfaces; ++i) {
      const auto & iface = config->interface[i];
      if (!iface.num_altsetting) continue;
      const auto & desc = iface.altsetting[0];
      if (desc.bInterfaceClass == 14 && (desc.bInterfaceSubClass == 1 || desc.bInterfaceSubClass == 2)) {
        const int active = libusb_kernel_driver_active(restore_handle_, desc.bInterfaceNumber);
        if (active >= 0) {
          original_drivers_.emplace_back(desc.bInterfaceNumber, active == 1);
        }
      }
    }

    uvc_check(uvc_open(selected, &handle_), "uvc_open");

    uvc_stream_ctrl_t ctrl = sp_camera::probe_mjpeg_stream_ctrl(
      handle_, target, cfg_.width, cfg_.height, cfg_.fps);
    ctrl.dwMaxPayloadTransferSize = cfg_.payload;
    stream_interface_ = ctrl.bInterfaceNumber;
    uvc_check(uvc_stream_open_ctrl(handle_, &stream_, &ctrl), "uvc_stream_open_ctrl");

    if (cfg_.init_exposure >= 0) set_exposure(cfg_.init_exposure);
    if (cfg_.init_gamma >= 0) set_gamma(cfg_.init_gamma);
    if (cfg_.init_gain >= 0) set_gain(cfg_.init_gain);
    if (cfg_.init_wb_temp >= 0) {
      set_wb_temp(cfg_.init_wb_temp);
    } else {
      apply_controls(false, false, false, 0, false, 0, false, 0, true, true, false, 0);
    }
    refresh_controls_from_hw();

    tools::logger()->info(
      "[omni_debug] Opened {} ({}) at {} {}x{}@{} payload={} ae_manual={} exp={} gamma={} gain={} wb_auto={} wb_temp={} green_gain={:.2f}",
      cfg_.key, cfg_.role, target, cfg_.width, cfg_.height, cfg_.fps, cfg_.payload,
      ctrl_state_.ae_manual, ctrl_state_.exposure, ctrl_state_.gamma, ctrl_state_.gain,
      ctrl_state_.wb_auto, ctrl_state_.wb_temp, ctrl_state_.green_gain);
  }

  ~DebugUvcCamera()
  {
    request_stop();
    stop_producer();
    finish_stop();
  }

  void start()
  {
    if (started_) return;
    accepting_.store(true, std::memory_order_release);
    const int rc = uvc_stream_start(stream_, &DebugUvcCamera::uvc_callback, this, 0);
    if (rc < 0) {
      accepting_.store(false, std::memory_order_release);
      uvc_check(rc, "uvc_stream_start");
    }
    started_ = true;
    decode_thread_ = std::thread([this]() { decode_loop(); });
  }

  void request_stop()
  {
    quit_.store(true, std::memory_order_release);
    accepting_.store(false, std::memory_order_release);
    pending_.close();
  }

  void stop_producer()
  {
    accepting_.store(false, std::memory_order_release);
    if (started_ && stream_) {
      uvc_stream_stop(stream_);
      started_ = false;
    }
  }

  void finish_stop()
  {
    if (decode_thread_.joinable()) {
      decode_thread_.join();
    }
    decoder_.reset();
    if (stream_) {
      uvc_stream_close(stream_);
      stream_ = nullptr;
    }
    if (handle_) {
      uvc_close(handle_);
      handle_ = nullptr;
    }
    if (restore_handle_) {
      for (auto [iface, original] : original_drivers_) {
        const int active = libusb_kernel_driver_active(restore_handle_, iface);
        if (active >= 0 && (active == 1) != original) {
          if (original) libusb_attach_kernel_driver(restore_handle_, iface);
          else libusb_detach_kernel_driver(restore_handle_, iface);
        }
      }
      libusb_close(restore_handle_);
      restore_handle_ = nullptr;
    }
    if (uvc_ctx_) { uvc_exit(uvc_ctx_); uvc_ctx_ = nullptr; }
    if (usb_ctx_) { libusb_exit(usb_ctx_); usb_ctx_ = nullptr; }
  }

  UvcControlState refresh_controls_from_hw()
  {
    std::lock_guard<std::mutex> lk(ctrl_mutex_);
    if (!handle_) return ctrl_state_;
    uint8_t ae = 0;
    if (uvc_get_ae_mode(handle_, &ae, UVC_GET_CUR) == UVC_SUCCESS) {
      ctrl_state_.ae_supported = true;
      ctrl_state_.ae_manual = (ae == 1);
    }
    uint32_t exp = 0;
    if (uvc_get_exposure_abs(handle_, &exp, UVC_GET_CUR) == UVC_SUCCESS) {
      ctrl_state_.exp_supported = true;
      ctrl_state_.exposure = static_cast<int>(exp);
    }
    uint16_t gam = 0;
    if (uvc_get_gamma(handle_, &gam, UVC_GET_CUR) == UVC_SUCCESS) {
      ctrl_state_.gamma_supported = true;
      ctrl_state_.gamma = static_cast<int>(gam);
    }
    uint16_t gn = 0;
    if (uvc_get_gain(handle_, &gn, UVC_GET_CUR) == UVC_SUCCESS) {
      ctrl_state_.gain_supported = true;
      ctrl_state_.gain = static_cast<int>(gn);
    }
    uint8_t wb_a = 0;
    if (uvc_get_white_balance_temperature_auto(handle_, &wb_a, UVC_GET_CUR) == UVC_SUCCESS) {
      ctrl_state_.wb_auto_supported = true;
      ctrl_state_.wb_auto = (wb_a != 0);
    }
    uint16_t wb_t = 0;
    if (uvc_get_white_balance_temperature(handle_, &wb_t, UVC_GET_CUR) == UVC_SUCCESS) {
      ctrl_state_.wb_temp_supported = true;
      ctrl_state_.wb_temp = static_cast<int>(wb_t);
    }
    return ctrl_state_;
  }

  UvcControlState apply_controls(
    bool set_ae, bool ae_manual, bool set_exp, int exposure, bool set_gam, int gamma,
    bool set_gn, int gain, bool set_wb_auto = false, bool wb_auto = false,
    bool set_wb_temp = false, int wb_temp = 4600)
  {
    std::lock_guard<std::mutex> lk(ctrl_mutex_);
    if (!handle_) throw std::runtime_error("Camera handle closed: " + cfg_.role);
    if (set_exp && (exposure < 1 || exposure > 10000)) {
      throw std::invalid_argument("exposure must be in [1, 10000]");
    }
    if (set_gam && (gamma < 100 || gamma > 500)) {
      throw std::invalid_argument("gamma must be in [100, 500]");
    }
    if (set_gn && (gain < 16 || gain > 256)) {
      throw std::invalid_argument("gain must be in [16, 256]");
    }
    if (set_wb_temp && (wb_temp < 2800 || wb_temp > 6500)) {
      throw std::invalid_argument("wb_temp must be in [2800, 6500]");
    }

    if (set_ae) {
      uvc_check(uvc_set_ae_mode(handle_, ae_manual ? 1 : 8), "uvc_set_ae_mode");
      uint8_t rb = 0;
      if (uvc_get_ae_mode(handle_, &rb, UVC_GET_CUR) == UVC_SUCCESS) {
        ctrl_state_.ae_manual = (rb == 1);
      } else {
        ctrl_state_.ae_manual = ae_manual;
      }
    }
    if (set_exp) {
      if (!ctrl_state_.ae_manual) {
        uvc_check(uvc_set_ae_mode(handle_, 1), "uvc_set_ae_mode(manual)");
        ctrl_state_.ae_manual = true;
      }
      uvc_check(
        uvc_set_exposure_abs(handle_, static_cast<uint32_t>(exposure)), "uvc_set_exposure_abs");
      uint32_t rb = 0;
      if (uvc_get_exposure_abs(handle_, &rb, UVC_GET_CUR) == UVC_SUCCESS) {
        ctrl_state_.exposure = static_cast<int>(rb);
      }
    }
    if (set_gam) {
      uvc_check(uvc_set_gamma(handle_, static_cast<uint16_t>(gamma)), "uvc_set_gamma");
      uint16_t rb = 0;
      if (uvc_get_gamma(handle_, &rb, UVC_GET_CUR) == UVC_SUCCESS) {
        ctrl_state_.gamma = static_cast<int>(rb);
      }
    }
    if (set_gn) {
      uvc_check(uvc_set_gain(handle_, static_cast<uint16_t>(gain)), "uvc_set_gain");
      uint16_t rb = 0;
      if (uvc_get_gain(handle_, &rb, UVC_GET_CUR) == UVC_SUCCESS) {
        ctrl_state_.gain = static_cast<int>(rb);
      }
    }
    if (set_wb_auto) {
      uvc_check(
        uvc_set_white_balance_temperature_auto(handle_, wb_auto ? 1 : 0),
        "uvc_set_white_balance_temperature_auto");
      uint8_t rb = 0;
      if (uvc_get_white_balance_temperature_auto(handle_, &rb, UVC_GET_CUR) == UVC_SUCCESS) {
        ctrl_state_.wb_auto = (rb != 0);
      } else {
        ctrl_state_.wb_auto = wb_auto;
      }
    }
    if (set_wb_temp) {
      if (ctrl_state_.wb_auto) {
        uvc_check(
          uvc_set_white_balance_temperature_auto(handle_, 0),
          "uvc_set_white_balance_temperature_auto(manual)");
        ctrl_state_.wb_auto = false;
      }
      uvc_check(
        uvc_set_white_balance_temperature(handle_, static_cast<uint16_t>(wb_temp)),
        "uvc_set_white_balance_temperature");
      uint16_t rb = 0;
      if (uvc_get_white_balance_temperature(handle_, &rb, UVC_GET_CUR) == UVC_SUCCESS) {
        ctrl_state_.wb_temp = static_cast<int>(rb);
      }
    }
    return ctrl_state_;
  }

  void set_exposure(int val) { apply_controls(false, false, true, val, false, 0, false, 0); }
  void set_gamma(int val) { apply_controls(false, false, false, 0, true, val, false, 0); }
  void set_gain(int val) { apply_controls(false, false, false, 0, false, 0, true, val); }
  void set_wb_temp(int val) { apply_controls(false, false, false, 0, false, 0, false, 0, false, false, true, val); }
  double set_green_gain(double gain)
  {
    std::lock_guard<std::mutex> lk(ctrl_mutex_);
    decoder_->set_green_gain(gain);
    ctrl_state_.green_gain = gain;
    return ctrl_state_.green_gain;
  }

  UvcControlState control_state() const
  {
    std::lock_guard<std::mutex> lk(ctrl_mutex_);
    return ctrl_state_;
  }

  const CameraConfig & config() const { return cfg_; }

  bool snapshot_latest(
    uint64_t & last_seq, cv::Mat & out_bgr, std::chrono::steady_clock::time_point & out_capture_ts,
    double & out_decode_ms, double & out_fps, uint64_t & out_frame_count, std::string & out_err)
  {
    std::lock_guard<std::mutex> lk(frame_mutex_);
    out_decode_ms = decode_ms_;
    out_fps = fps_;
    out_frame_count = frame_count_;
    out_err = failure_;
    if (frame_seq_ == 0 || latest_bgr_.empty()) return false;
    const bool updated = (frame_seq_ != last_seq);
    last_seq = frame_seq_;
    if (updated) {
      out_bgr = latest_bgr_.clone();
      out_capture_ts = capture_ts_;
    }
    return updated;
  }

private:
  struct JpegPacket
  {
    std::vector<uint8_t> bytes;
    std::chrono::steady_clock::time_point capture_ts;
    uint64_t seq = 0;
  };

  static void uvc_callback(uvc_frame_t * raw, void * user) noexcept
  {
    auto & self = *static_cast<DebugUvcCamera *>(user);
    if (!self.accepting_.load(std::memory_order_acquire)) return;
    try {
      const auto cap_ts = std::chrono::steady_clock::now();
      const auto * bytes = static_cast<const uint8_t *>(raw->data);
      if (!bytes || raw->data_bytes < 4 || raw->data_bytes > self.cfg_.input_capacity ||
          bytes[0] != 0xff || bytes[1] != 0xd8 || bytes[raw->data_bytes - 2] != 0xff ||
          bytes[raw->data_bytes - 1] != 0xd9) {
        return;
      }
      if (raw->width != self.cfg_.width || raw->height != self.cfg_.height) return;
      JpegPacket pkt;
      pkt.bytes.assign(bytes, bytes + raw->data_bytes);
      pkt.capture_ts = cap_ts;
      pkt.seq = raw->sequence;
      self.pending_.push(std::move(pkt));
    } catch (...) {
    }
  }

  void decode_loop()
  {
    auto win_ts = std::chrono::steady_clock::now();
    size_t win_cnt = 0;
    double cur_fps = 0.0;
    while (!quit_.load(std::memory_order_acquire)) {
      JpegPacket pkt;
      if (!pending_.pop(pkt, std::chrono::milliseconds(100))) continue;
      try {
        const auto td0 = std::chrono::steady_clock::now();
        uint32_t stride = 0;
        auto owner = decoder_->decode(pkt.bytes, cfg_.width, cfg_.height, stride);
        if (!owner) continue;
        if (stride < uint64_t(cfg_.width) * 3 || cfg_.height > owner->size() / stride) {
          throw std::runtime_error("Decoder returned invalid BGR stride/size");
        }
        cv::Mat decoded(
          static_cast<int>(cfg_.height), static_cast<int>(cfg_.width), CV_8UC3,
          const_cast<uint8_t *>(owner->data()), stride);
        cv::Mat copy = decoded.clone();
        const auto td1 = std::chrono::steady_clock::now();
        const double d_ms = std::chrono::duration<double, std::milli>(td1 - td0).count();

        ++win_cnt;
        const double dt = std::chrono::duration<double>(td1 - win_ts).count();
        if (dt >= 0.5) {
          cur_fps = static_cast<double>(win_cnt) / dt;
          win_cnt = 0;
          win_ts = td1;
        }

        std::lock_guard<std::mutex> lk(frame_mutex_);
        latest_bgr_ = std::move(copy);
        capture_ts_ = pkt.capture_ts;
        decode_ms_ = d_ms;
        fps_ = cur_fps;
        ++frame_seq_;
        ++frame_count_;
      } catch (const std::exception & e) {
        std::lock_guard<std::mutex> lk(frame_mutex_);
        failure_ = e.what();
      }
    }
  }

  CameraConfig cfg_;
  std::unique_ptr<sp_camera::Decoder> decoder_;
  uvc_context_t * uvc_ctx_ = nullptr;
  libusb_context * usb_ctx_ = nullptr;
  uvc_device_handle_t * handle_ = nullptr;
  uvc_stream_handle_t * stream_ = nullptr;
  libusb_device_handle * restore_handle_ = nullptr;
  std::vector<std::pair<int, bool>> original_drivers_;
  uint8_t stream_interface_ = 0;
  bool started_ = false;
  std::atomic<bool> accepting_{false};
  std::atomic<bool> quit_{false};

  sp_camera::LatestSlot<JpegPacket> pending_;
  std::thread decode_thread_;

  mutable std::mutex ctrl_mutex_;
  UvcControlState ctrl_state_;

  std::mutex frame_mutex_;
  cv::Mat latest_bgr_;
  std::chrono::steady_clock::time_point capture_ts_{};
  double decode_ms_ = 0.0;
  double fps_ = 0.0;
  uint64_t frame_seq_ = 0;
  uint64_t frame_count_ = 0;
  std::string failure_;
};

struct MainCamState
{
  std::string serial;
  double exposure_ms = 5.0;
  double gamma = 0.7;
  bool dirty = false;
  bool apply_exp = false;
  bool apply_gam = false;

  double fps = 0.0;
  double read_ms = 0.0;
  double det_ms = 0.0;
  double e2e_ms = 0.0;
  uint64_t frame_count = 0;
  size_t armors_count = 0;
  std::string recognized = "none";
  std::string last_error;
};

struct CamParamTarget
{
  std::string key;
  std::string role;
  std::string serial;
  std::string usb_port;
  bool ae_manual = false;
  int exposure = 166;
  int gamma = 300;
  int gain = 16;
  bool wb_auto = true;
  int wb_temp = 4600;
  double green_gain = 1.0;
  bool dirty = false;
  bool apply_ae = false;
  bool apply_exp = false;
  bool apply_gam = false;
  bool apply_gn = false;
  bool apply_wb_auto = false;
  bool apply_wb_temp = false;
  bool apply_green_gain = false;

  double fps = 0.0;
  double decode_ms = 0.0;
  double det_ms = 0.0;
  double e2e_ms = 0.0;
  uint64_t frame_count = 0;
  size_t armors_count = 0;
  std::string recognized = "none";
  std::string last_error;
};

struct DetectorTuneParams
{
  int binary_thres = 80;
  double light_min_ratio = 0.1;
  double light_max_ratio = 0.4;
  double light_max_angle = 40.0;
  double armor_min_light_ratio = 0.7;
  double armor_min_small_center_distance = 0.8;
  double armor_max_small_center_distance = 3.2;
  double armor_min_large_center_distance = 3.2;
  double armor_max_large_center_distance = 5.5;
  double armor_max_angle = 35.0;
  double classifier_threshold = 0.6;
  int number_binary_thres = 0;
  bool dirty = false;
};

struct DebugParams
{
  std::string selected_cam = "all";  // all | main | cam0..cam3
  std::string det_target = "main";   // main | omni
  std::string view_mode = "grid";    // grid | raw | binary | lights | numbers | final
  bool sync_all = true;
  bool snapshot_requested = false;

  int detect_color = rm_detector::BLUE;
  DetectorTuneParams main_det;
  DetectorTuneParams omni_det;
};

struct Telemetry
{
  double ui_fps = 0.0;
  double total_5cam_det_ms = 0.0;
  double cycle_det_ms = 0.0;
  double render_encode_ms = 0.0;
  double cycle_ms = 0.0;
  double det_ms = 0.0;
  double mean_luma = 0.0;
  double p95_luma = 0.0;
  double overexposed_pct = 0.0;
  double binary_white_pct = 0.0;
  int width = 0;
  int height = 0;
  size_t contours_count = 0;
  size_t lights_count = 0;
  size_t candidates_count = 0;
  size_t armors_count = 0;
  std::string recognized_summary = "none";
  std::string last_snapshot;
  std::string last_error;
};

struct SharedState
{
  std::mutex mutex;
  DebugParams params;
  DebugParams initial_params;
  MainCamState main_cam;
  MainCamState initial_main_cam;
  std::vector<CamParamTarget> cams;
  std::vector<CamParamTarget> initial_cams;
  Telemetry telemetry;
};

class JpegFrameHub
{
public:
  void publish(std::vector<unsigned char> && jpeg_bytes)
  {
    {
      std::lock_guard<std::mutex> lk(mutex_);
      latest_jpeg_ = std::move(jpeg_bytes);
      ++seq_;
    }
    cv_.notify_all();
  }

  void wake_all() { cv_.notify_all(); }

  bool wait_next(uint64_t & last_seq, std::vector<unsigned char> & out)
  {
    std::unique_lock<std::mutex> lk(mutex_);
    cv_.wait_for(lk, std::chrono::milliseconds(250), [&]() {
      return g_stop != 0 || seq_ != last_seq;
    });
    if (g_stop != 0) return false;
    if (seq_ == last_seq || latest_jpeg_.empty()) return true;
    out = latest_jpeg_;
    last_seq = seq_;
    return true;
  }

private:
  std::mutex mutex_;
  std::condition_variable cv_;
  std::vector<unsigned char> latest_jpeg_;
  uint64_t seq_ = 0;
};

std::string json_escape(const std::string & s)
{
  std::string out;
  out.reserve(s.size() + 8);
  for (unsigned char c : s) {
    if (c == '"') out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else if (c < 0x20) out += ' ';
    else out += static_cast<char>(c);
  }
  return out;
}

std::string url_decode(const std::string & in)
{
  std::string out;
  out.reserve(in.size());
  for (size_t i = 0; i < in.size(); ++i) {
    if (in[i] == '+') {
      out += ' ';
    } else if (
      in[i] == '%' && i + 2 < in.size() &&
      std::isxdigit(static_cast<unsigned char>(in[i + 1])) &&
      std::isxdigit(static_cast<unsigned char>(in[i + 2]))) {
      const auto hex = in.substr(i + 1, 2);
      out += static_cast<char>(std::strtol(hex.c_str(), nullptr, 16));
      i += 2;
    } else {
      out += in[i];
    }
  }
  return out;
}

std::unordered_map<std::string, std::string> parse_form_urlencoded(const std::string & body)
{
  std::unordered_map<std::string, std::string> kv;
  size_t pos = 0;
  while (pos < body.size()) {
    const size_t amp = body.find('&', pos);
    const std::string pair =
      (amp == std::string::npos) ? body.substr(pos) : body.substr(pos, amp - pos);
    const size_t eq = pair.find('=');
    if (eq != std::string::npos) {
      kv[url_decode(pair.substr(0, eq))] = url_decode(pair.substr(eq + 1));
    }
    if (amp == std::string::npos) break;
    pos = amp + 1;
  }
  return kv;
}

bool parse_double_strict(const std::string & s, double & out)
{
  try {
    size_t idx = 0;
    const double v = std::stod(s, &idx);
    if (idx != s.size() || !std::isfinite(v)) return false;
    out = v;
    return true;
  } catch (...) {
    return false;
  }
}

bool parse_int_strict(const std::string & s, int & out)
{
  try {
    size_t idx = 0;
    const int v = std::stoi(s, &idx);
    if (idx != s.size()) return false;
    out = v;
    return true;
  } catch (...) {
    return false;
  }
}

int selected_cam_index(const std::string & selected, size_t count)
{
  if (selected.rfind("cam", 0) == 0) {
    int idx = -1;
    if (parse_int_strict(selected.substr(3), idx) && idx >= 0 && static_cast<size_t>(idx) < count) {
      return idx;
    }
  }
  return 0;
}

void append_det_json(std::ostringstream & oss, const DetectorTuneParams & d)
{
  oss << "\"binary_thres\":" << d.binary_thres << ","
      << "\"light_min_ratio\":" << d.light_min_ratio << ","
      << "\"light_max_ratio\":" << d.light_max_ratio << ","
      << "\"light_max_angle\":" << d.light_max_angle << ","
      << "\"armor_min_light_ratio\":" << d.armor_min_light_ratio << ","
      << "\"armor_min_small_center_distance\":" << d.armor_min_small_center_distance << ","
      << "\"armor_max_small_center_distance\":" << d.armor_max_small_center_distance << ","
      << "\"armor_min_large_center_distance\":" << d.armor_min_large_center_distance << ","
      << "\"armor_max_large_center_distance\":" << d.armor_max_large_center_distance << ","
      << "\"armor_max_angle\":" << d.armor_max_angle << ","
      << "\"classifier_threshold\":" << d.classifier_threshold << ","
      << "\"number_binary_thres\":" << d.number_binary_thres;
}

void append_det_yaml(std::ostringstream & oss, const DetectorTuneParams & d)
{
  oss << "  binary_thres: " << d.binary_thres << "\n"
      << "  light:\n"
      << "    min_ratio: " << d.light_min_ratio << "\n"
      << "    max_ratio: " << d.light_max_ratio << "\n"
      << "    max_angle: " << d.light_max_angle << "\n"
      << "  armor:\n"
      << "    min_light_ratio: " << d.armor_min_light_ratio << "\n"
      << "    min_small_center_distance: " << d.armor_min_small_center_distance << "\n"
      << "    max_small_center_distance: " << d.armor_max_small_center_distance << "\n"
      << "    min_large_center_distance: " << d.armor_min_large_center_distance << "\n"
      << "    max_large_center_distance: " << d.armor_max_large_center_distance << "\n"
      << "    max_angle: " << d.armor_max_angle << "\n"
      << "  classifier_threshold: " << d.classifier_threshold << "\n"
      << "  number_binary_thres: " << d.number_binary_thres << "\n";
}

std::string build_state_json(SharedState & shared)
{
  DebugParams p;
  Telemetry t;
  MainCamState mc;
  std::vector<CamParamTarget> cams;
  {
    std::lock_guard<std::mutex> lk(shared.mutex);
    p = shared.params;
    t = shared.telemetry;
    mc = shared.main_cam;
    cams = shared.cams;
  }
  const int active_idx = selected_cam_index(p.selected_cam, cams.size());
  const auto & ac = cams.at(static_cast<size_t>(active_idx));
  const DetectorTuneParams & active_det = (p.det_target == "omni") ? p.omni_det : p.main_det;

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << "{"
      << "\"ok\":true,"
      << "\"selected_cam\":\"" << json_escape(p.selected_cam) << "\","
      << "\"det_target\":\"" << json_escape(p.det_target) << "\","
      << "\"active_cam_index\":" << active_idx << ","
      << "\"view_mode\":\"" << json_escape(p.view_mode) << "\","
      << "\"sync_all\":" << (p.sync_all ? "true" : "false") << ","
      << "\"mv_exposure_ms\":" << mc.exposure_ms << ","
      << "\"mv_gamma\":" << mc.gamma << ","
      << "\"ae_manual\":" << (ac.ae_manual ? 1 : 0) << ","
      << "\"exposure\":" << ac.exposure << ","
      << "\"gamma\":" << ac.gamma << ","
      << "\"gain\":" << ac.gain << ","
      << "\"wb_auto\":" << (ac.wb_auto ? 1 : 0) << ","
      << "\"wb_temp\":" << ac.wb_temp << ","
      << "\"green_gain\":" << ac.green_gain << ","
      << "\"detect_color\":\"" << (p.detect_color == rm_detector::RED ? "red" : "blue") << "\",";
  append_det_json(oss, active_det);
  oss << ",\"main_det\":{";
  append_det_json(oss, p.main_det);
  oss << "},\"omni_det\":{";
  append_det_json(oss, p.omni_det);
  oss << "},"
      << "\"ui_fps\":" << t.ui_fps << ","
      << "\"total_5cam_det_ms\":" << t.total_5cam_det_ms << ","
      << "\"cycle_det_ms\":" << t.cycle_det_ms << ","
      << "\"render_encode_ms\":" << t.render_encode_ms << ","
      << "\"cycle_ms\":" << t.cycle_ms << ","
      << "\"det_ms\":" << t.det_ms << ","
      << "\"mean_luma\":" << t.mean_luma << ","
      << "\"p95_luma\":" << t.p95_luma << ","
      << "\"overexposed_pct\":" << t.overexposed_pct << ","
      << "\"binary_white_pct\":" << t.binary_white_pct << ","
      << "\"width\":" << t.width << ","
      << "\"height\":" << t.height << ","
      << "\"contours_count\":" << t.contours_count << ","
      << "\"lights_count\":" << t.lights_count << ","
      << "\"candidates_count\":" << t.candidates_count << ","
      << "\"armors_count\":" << t.armors_count << ","
      << "\"recognized_summary\":\"" << json_escape(t.recognized_summary) << "\","
      << "\"last_snapshot\":\"" << json_escape(t.last_snapshot) << "\","
      << "\"last_error\":\"" << json_escape(t.last_error) << "\","
      << "\"main_camera\":{"
      << "\"serial\":\"" << json_escape(mc.serial) << "\","
      << "\"exposure_ms\":" << mc.exposure_ms << ","
      << "\"gamma\":" << mc.gamma << ","
      << "\"fps\":" << std::setprecision(1) << mc.fps << std::setprecision(3) << ","
      << "\"read_ms\":" << mc.read_ms << ","
      << "\"det_ms\":" << mc.det_ms << ","
      << "\"e2e_ms\":" << mc.e2e_ms << ","
      << "\"frame_count\":" << mc.frame_count << ","
      << "\"armors_count\":" << mc.armors_count << ","
      << "\"recognized\":\"" << json_escape(mc.recognized) << "\","
      << "\"error\":\"" << json_escape(mc.last_error) << "\"},"
      << "\"cameras\":[";
  for (size_t i = 0; i < cams.size(); ++i) {
    if (i > 0) oss << ",";
    const auto & c = cams[i];
    oss << "{"
        << "\"key\":\"" << json_escape(c.key) << "\","
        << "\"role\":\"" << json_escape(c.role) << "\","
        << "\"usb_port\":\"" << json_escape(c.usb_port) << "\","
        << "\"ae_manual\":" << (c.ae_manual ? 1 : 0) << ","
        << "\"exposure\":" << c.exposure << ","
        << "\"gamma\":" << c.gamma << ","
        << "\"gain\":" << c.gain << ","
        << "\"wb_auto\":" << (c.wb_auto ? 1 : 0) << ","
        << "\"wb_temp\":" << c.wb_temp << ","
        << "\"green_gain\":" << c.green_gain << ","
        << "\"fps\":" << std::setprecision(1) << c.fps << std::setprecision(3) << ","
        << "\"decode_ms\":" << c.decode_ms << ","
        << "\"det_ms\":" << c.det_ms << ","
        << "\"e2e_ms\":" << c.e2e_ms << ","
        << "\"frame_count\":" << c.frame_count << ","
        << "\"armors_count\":" << c.armors_count << ","
        << "\"recognized\":\"" << json_escape(c.recognized) << "\","
        << "\"error\":\"" << json_escape(c.last_error) << "\""
        << "}";
  }
  oss << "]}";
  return oss.str();
}

std::string build_export_yaml(SharedState & shared)
{
  DebugParams p;
  MainCamState mc;
  std::vector<CamParamTarget> cams;
  {
    std::lock_guard<std::mutex> lk(shared.mutex);
    p = shared.params;
    mc = shared.main_cam;
    cams = shared.cams;
  }
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3);
  oss << "enemy_color: \"" << (p.detect_color == rm_detector::RED ? "red" : "blue") << "\"\n"
      << "exposure_ms: " << mc.exposure_ms << "\n"
      << "gamma: " << mc.gamma << "\n\n"
      << "main_rm_detector:\n";
  append_det_yaml(oss, p.main_det);
  oss << "\nomni_rm_detector:\n";
  append_det_yaml(oss, p.omni_det);
  oss << "\nusb_cameras:\n";
  for (const auto & c : cams) {
    oss << "  " << c.key << ":\n";
    if (!c.serial.empty()) oss << "    serial: \"" << c.serial << "\"\n";
    if (!c.usb_port.empty() && c.usb_port != c.serial) oss << "    usb_port: \"" << c.usb_port << "\"\n";
    oss << "    role: \"" << c.role << "\"\n"
        << "    ae_mode: \"" << (c.ae_manual ? "manual" : "auto") << "\"\n"
        << "    exposure: " << c.exposure << "\n"
        << "    gamma: " << c.gamma << "\n"
        << "    gain: " << c.gain << "\n"
        << "    white_balance_temp: " << (c.wb_auto ? -1 : c.wb_temp) << "\n"
        << "    green_gain: " << c.green_gain << "\n";
  }
  return oss.str();
}

const char * kIndexHtml = R"HTML(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>RM 五路相机同步检测 + 可视化调参台</title>
<style>
  :root {
    --bg: #0f1419;
    --panel: #171f27;
    --border: #2a3644;
    --text: #e6edf3;
    --muted: #8b9bb0;
    --accent: #38bdf8;
    --ok: #22c55e;
    --err: #ef4444;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: var(--bg);
    color: var(--text);
    display: flex;
    flex-direction: column;
    min-height: 100vh;
  }
  header {
    padding: 10px 16px;
    background: var(--panel);
    border-bottom: 1px solid var(--border);
    display: flex;
    flex-wrap: wrap;
    gap: 12px;
    align-items: center;
    justify-content: space-between;
  }
  header h1 { margin: 0; font-size: 16px; font-weight: 600; }
  .stats { display: flex; flex-wrap: wrap; gap: 8px; font-size: 12px; color: var(--muted); }
  .stat-pill {
    background: #10171f;
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 4px 8px;
    color: var(--text);
  }
  .main {
    display: grid;
    grid-template-columns: minmax(0, 1fr) 375px;
    gap: 12px;
    padding: 12px;
    flex: 1;
  }
  @media (max-width: 1080px) { .main { grid-template-columns: 1fr; } }
  .video-card, .ctrl-card {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 10px;
  }
  .toolbar {
    display: flex;
    flex-wrap: wrap;
    gap: 6px;
    margin-bottom: 8px;
    align-items: center;
  }
  button {
    background: #212c37;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 6px 10px;
    font-size: 12px;
    cursor: pointer;
  }
  button:hover { border-color: var(--accent); }
  button.active { background: #0c4a6e; border-color: var(--accent); color: #fff; }
  button.primary { background: #0284c7; border-color: #38bdf8; color: #fff; }
  .stream-wrap {
    width: 100%;
    background: #000;
    border-radius: 8px;
    overflow: hidden;
    text-align: center;
  }
  .stream-wrap img {
    width: 100%;
    height: auto;
    max-height: 80vh;
    object-fit: contain;
    display: block;
    margin: 0 auto;
  }
  .ctrl-card { overflow-y: auto; max-height: calc(100vh - 80px); }
  .group {
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 8px 10px;
    margin-bottom: 10px;
    background: #121820;
  }
  .group h3 {
    margin: 0 0 8px 0;
    font-size: 13px;
    color: var(--accent);
    display: flex;
    justify-content: space-between;
    align-items: center;
  }
  .row {
    display: grid;
    grid-template-columns: 1fr 78px;
    gap: 6px;
    align-items: center;
    margin-bottom: 8px;
  }
  .row label {
    grid-column: 1 / span 2;
    font-size: 12px;
    color: var(--muted);
    display: flex;
    justify-content: space-between;
  }
  input[type="range"] { width: 100%; accent-color: var(--accent); }
  input[type="number"], select {
    width: 100%;
    background: #0b1016;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 5px;
    padding: 4px 6px;
    font-size: 12px;
  }
  .check-row {
    display: flex;
    align-items: center;
    gap: 6px;
    font-size: 12px;
    color: var(--text);
    margin-bottom: 8px;
  }
  .msg {
    font-size: 12px;
    padding: 6px 8px;
    border-radius: 6px;
    background: #0d131a;
    border: 1px solid var(--border);
    margin-top: 6px;
    word-break: break-all;
  }
  .err { color: var(--err); border-color: #7f1d1d; }
  .ok { color: var(--ok); }
  textarea {
    width: 100%;
    height: 230px;
    background: #0b1016;
    color: #a5f3fc;
    border: 1px solid var(--border);
    border-radius: 6px;
    font-family: monospace;
    font-size: 12px;
    padding: 8px;
    margin-top: 8px;
    display: none;
  }
</style>
</head>
<body>
<header>
  <h1>五路相机同步检测 + rm_detector 可视化调参台</h1>
  <div class="stats" id="stats">连接中...</div>
</header>
<div class="main">
  <div class="video-card">
    <div class="toolbar">
      <span style="font-size:12px;color:var(--muted)">画面来源:</span>
      <button data-cam="all" class="active" onclick="setCam('all')">五路总览 (5路)</button>
      <button data-cam="main" onclick="setCam('main')">主相机 (MindVision)</button>
      <button data-cam="cam0" onclick="setCam('cam0')">相机1</button>
      <button data-cam="cam1" onclick="setCam('cam1')">相机2</button>
      <button data-cam="cam2" onclick="setCam('cam2')">相机3</button>
      <button data-cam="cam3" onclick="setCam('cam3')">相机4</button>
    </div>
    <div class="toolbar">
      <span style="font-size:12px;color:var(--muted)">单路调试视图:</span>
      <button data-view="grid" class="active" onclick="setView('grid')">总览 (6格)</button>
      <button data-view="raw" onclick="setView('raw')">1.原图+直方图</button>
      <button data-view="binary" onclick="setView('binary')">2.灯条二值化</button>
      <button data-view="lights" onclick="setView('lights')">3.轮廓+灯条筛选</button>
      <button data-view="numbers" onclick="setView('numbers')">4.数字二值化</button>
      <button data-view="final" onclick="setView('final')">5.最终识别结果</button>
      <span style="flex:1"></span>
      <button class="primary" onclick="takeSnapshot()">保存6图快照</button>
      <button onclick="exportYaml()">导出 YAML</button>
      <button onclick="resetParams()">重置参数</button>
    </div>
    <div class="stream-wrap">
      <img id="streamImg" src="/stream" alt="MJPEG Stream" />
    </div>
    <textarea id="yamlBox" readonly></textarea>
  </div>

  <div class="ctrl-card">
    <div class="group">
      <h3><span>主工业相机 (MindVision)</span><span id="mvStatusTag" style="font-size:11px;color:var(--muted)">-</span></h3>
      <div class="row">
        <label><span>曝光 mv_exposure_ms</span><span id="effMvExp">-</span></label>
        <input id="mv_exposure_ms_r" type="range" min="0.1" max="50.0" step="0.1" />
        <input id="mv_exposure_ms" type="number" min="0.05" max="500.0" step="0.1" />
      </div>
      <div class="row">
        <label><span>Gamma (mv_gamma)</span><span id="effMvGamma">-</span></label>
        <input id="mv_gamma_r" type="range" min="0.1" max="3.0" step="0.05" />
        <input id="mv_gamma" type="number" min="0.1" max="5.0" step="0.05" />
      </div>
    </div>

    <div class="group">
      <h3><span>四路 USB 副相机 (UVC)</span><span id="activeCamTag" style="font-size:11px;color:var(--muted)">-</span></h3>
      <div class="check-row">
        <input id="sync_all" type="checkbox" checked />
        <label for="sync_all">同步应用到全部 4 路副相机</label>
      </div>
      <div class="row">
        <label><span>曝光模式 auto_exposure</span><span id="effAe">-</span></label>
        <select id="ae_manual" style="grid-column: 1 / span 2;">
          <option value="1">1: 手动曝光 (Manual)</option>
          <option value="0">0: 自动曝光 (Aperture Priority)</option>
        </select>
      </div>
      <div class="row">
        <label><span>曝光 exposure (0.1ms)</span><span id="effExp">-</span></label>
        <input id="exposure_r" type="range" min="1" max="500" step="1" />
        <input id="exposure" type="number" min="1" max="10000" step="1" />
      </div>
      <div class="row">
        <label><span>Gamma (gamma)</span><span id="effGamma">-</span></label>
        <input id="gamma_r" type="range" min="100" max="500" step="1" />
        <input id="gamma" type="number" min="100" max="500" step="1" />
      </div>
      <div class="row">
        <label><span>增益 Gain (gain)</span><span id="effGain">-</span></label>
        <input id="gain_r" type="range" min="16" max="256" step="1" />
        <input id="gain" type="number" min="16" max="256" step="1" />
      </div>
      <div class="row">
        <label><span>白平衡模式 wb_auto</span><span id="effWbAuto">-</span></label>
        <select id="wb_auto" style="grid-column: 1 / span 2;">
          <option value="0">0: 手动白平衡 (Manual)</option>
          <option value="1">1: 自动白平衡 (Auto)</option>
        </select>
      </div>
      <div class="row">
        <label><span>色温 wb_temp (K)</span><span id="effWbTemp">-</span></label>
        <input id="wb_temp_r" type="range" min="2800" max="6500" step="10" />
        <input id="wb_temp" type="number" min="2800" max="6500" step="10" />
      </div>
      <div class="row">
        <label><span>绿↔品红 green_gain (&lt;1去绿)</span><span id="effGreenGain">-</span></label>
        <input id="green_gain_r" type="range" min="0.25" max="2.00" step="0.01" />
        <input id="green_gain" type="number" min="0.25" max="2.00" step="0.01" />
      </div>
    </div>

    <div class="group">
      <h3><span>识别参数组 (rm_detector)</span><span id="detTargetTag" style="font-size:11px;color:var(--muted)">main_rm_detector</span></h3>
      <div class="toolbar" style="margin-bottom:0">
        <button data-det-target="main" class="active" onclick="setDetTarget('main')">主相机 (main_rm_detector)</button>
        <button data-det-target="omni" onclick="setDetTarget('omni')">4路副相机 (omni_rm_detector)</button>
      </div>
    </div>

    <div class="group">
      <h3>颜色与二值化</h3>
      <div class="row">
        <label><span>目标颜色 detect_color</span></label>
        <select id="detect_color" style="grid-column: 1 / span 2;">
          <option value="blue">blue (蓝)</option>
          <option value="red">red (红)</option>
        </select>
      </div>
      <div class="row">
        <label><span>二值化阈值 binary_thres</span></label>
        <input id="binary_thres_r" type="range" min="5" max="250" step="1" />
        <input id="binary_thres" type="number" min="1" max="254" step="1" />
      </div>
    </div>

    <div class="group">
      <h3>灯条筛选 (light)</h3>
      <div class="row">
        <label><span>最小宽高比 light.min_ratio</span></label>
        <input id="light_min_ratio_r" type="range" min="0.02" max="0.50" step="0.01" />
        <input id="light_min_ratio" type="number" min="0.01" max="1.0" step="0.01" />
      </div>
      <div class="row">
        <label><span>最大宽高比 light.max_ratio</span></label>
        <input id="light_max_ratio_r" type="range" min="0.10" max="1.20" step="0.01" />
        <input id="light_max_ratio" type="number" min="0.05" max="2.0" step="0.01" />
      </div>
      <div class="row">
        <label><span>最大倾角 light.max_angle (deg)</span></label>
        <input id="light_max_angle_r" type="range" min="5" max="85" step="1" />
        <input id="light_max_angle" type="number" min="1" max="89" step="0.5" />
      </div>
    </div>

    <div class="group">
      <h3>装甲板配对 (armor)</h3>
      <div class="row">
        <label><span>两灯条长度比 armor.min_light_ratio</span></label>
        <input id="armor_min_light_ratio_r" type="range" min="0.20" max="0.98" step="0.01" />
        <input id="armor_min_light_ratio" type="number" min="0.10" max="1.0" step="0.01" />
      </div>
      <div class="row">
        <label><span>小装甲最小中心距 min_small_dist</span></label>
        <input id="armor_min_small_center_distance_r" type="range" min="0.3" max="3.0" step="0.05" />
        <input id="armor_min_small_center_distance" type="number" min="0.1" max="5.0" step="0.05" />
      </div>
      <div class="row">
        <label><span>小装甲最大中心距 max_small_dist</span></label>
        <input id="armor_max_small_center_distance_r" type="range" min="1.5" max="5.0" step="0.05" />
        <input id="armor_max_small_center_distance" type="number" min="0.5" max="8.0" step="0.05" />
      </div>
      <div class="row">
        <label><span>大装甲最小中心距 min_large_dist</span></label>
        <input id="armor_min_large_center_distance_r" type="range" min="1.5" max="5.0" step="0.05" />
        <input id="armor_min_large_center_distance" type="number" min="0.5" max="8.0" step="0.05" />
      </div>
      <div class="row">
        <label><span>大装甲最大中心距 max_large_dist</span></label>
        <input id="armor_max_large_center_distance_r" type="range" min="3.0" max="8.0" step="0.05" />
        <input id="armor_max_large_center_distance" type="number" min="1.0" max="12.0" step="0.05" />
      </div>
      <div class="row">
        <label><span>连线最大倾角 armor.max_angle (deg)</span></label>
        <input id="armor_max_angle_r" type="range" min="5" max="75" step="1" />
        <input id="armor_max_angle" type="number" min="1" max="89" step="0.5" />
      </div>
    </div>

    <div class="group">
      <h3>MLP 数字分类器</h3>
      <div class="row">
        <label><span>数字二值化阈值 number_binary_thres (0=Otsu)</span></label>
        <input id="number_binary_thres_r" type="range" min="0" max="254" step="1" />
        <input id="number_binary_thres" type="number" min="0" max="254" step="1" />
      </div>
      <div class="row">
        <label><span>置信度阈值 classifier_threshold</span></label>
        <input id="classifier_threshold_r" type="range" min="0.10" max="0.99" step="0.01" />
        <input id="classifier_threshold" type="number" min="0.01" max="1.0" step="0.01" />
      </div>
    </div>

    <div id="statusMsg" class="msg">就绪</div>
  </div>
</div>

<script>
const detectorFields = new Set([
  "binary_thres",
  "light_min_ratio", "light_max_ratio", "light_max_angle",
  "armor_min_light_ratio", "armor_min_small_center_distance",
  "armor_max_small_center_distance", "armor_min_large_center_distance",
  "armor_max_large_center_distance", "armor_max_angle",
  "number_binary_thres", "classifier_threshold"
]);
const numericFields = [
  "mv_exposure_ms", "mv_gamma",
  "exposure", "gamma", "gain", "wb_temp", "green_gain", "binary_thres",
  "light_min_ratio", "light_max_ratio", "light_max_angle",
  "armor_min_light_ratio", "armor_min_small_center_distance",
  "armor_max_small_center_distance", "armor_min_large_center_distance",
  "armor_max_large_center_distance", "armor_max_angle",
  "number_binary_thres", "classifier_threshold"
];
let initialized = false;
let currentDetTarget = "main";
let timer = null;
let editingField = null;

function setStatus(txt, isErr) {
  const el = document.getElementById("statusMsg");
  el.textContent = txt;
  el.className = "msg " + (isErr ? "err" : "ok");
}

async function postParams(payload) {
  try {
    const body = new URLSearchParams(payload).toString();
    const res = await fetch("/params", {
      method: "POST",
      headers: {"Content-Type": "application/x-www-form-urlencoded"},
      body
    });
    const data = await res.json();
    if (!data.ok) {
      setStatus("参数错误: " + (data.error || "unknown"), true);
    } else {
      const grp = data.det_target === "omni" ? "辅助" : "主";
      setStatus(
        "已应用参数 (" + grp + "th=" + data.binary_thres +
        " | 主=" + data.main_det.binary_thres +
        ", 辅=" + data.omni_det.binary_thres +
        ", MV=" + data.mv_exposure_ms.toFixed(2) + "ms)",
        false);
      applyState(data, true);
    }
  } catch (err) {
    setStatus("请求失败: " + (err && err.message ? err.message : String(err)), true);
  }
}

function schedulePush(key, val) {
  if (timer) clearTimeout(timer);
  timer = setTimeout(() => {
    timer = null;
    const obj = {};
    if (detectorFields.has(key)) obj.det_target = currentDetTarget;
    obj[key] = val;
    postParams(obj);
  }, 80);
}

for (const f of numericFields) {
  const r = document.getElementById(f + "_r");
  const n = document.getElementById(f);
  r.addEventListener("input", () => {
    editingField = f;
    n.value = r.value;
    schedulePush(f, r.value);
  });
  r.addEventListener("change", async () => {
    if (timer) { clearTimeout(timer); timer = null; }
    n.value = r.value;
    const obj = {};
    if (detectorFields.has(f)) obj.det_target = currentDetTarget;
    obj[f] = r.value;
    await postParams(obj);
    if (editingField === f) editingField = null;
  });
  n.addEventListener("focus", () => { editingField = f; });
  n.addEventListener("blur", () => { editingField = null; });
  n.addEventListener("change", async () => {
    if (timer) { clearTimeout(timer); timer = null; }
    r.value = n.value;
    const obj = {};
    if (detectorFields.has(f)) obj.det_target = currentDetTarget;
    obj[f] = n.value;
    await postParams(obj);
  });
}

document.getElementById("detect_color").addEventListener("change", (e) => {
  postParams({detect_color: e.target.value});
});
document.getElementById("ae_manual").addEventListener("change", (e) => {
  postParams({ae_manual: e.target.value});
});
document.getElementById("wb_auto").addEventListener("change", (e) => {
  postParams({wb_auto: e.target.value});
});
document.getElementById("sync_all").addEventListener("change", (e) => {
  postParams({sync_all: e.target.checked ? "1" : "0"});
});

function setCam(cam) { postParams({selected_cam: cam}); }
function setView(mode) { postParams({view_mode: mode}); }
function setDetTarget(target) { postParams({det_target: target}); }

async function takeSnapshot() {
  const res = await fetch("/snapshot", {method: "POST"});
  const data = await res.json();
  if (data.ok) setStatus("已请求保存单路6图快照...", false);
}

async function exportYaml() {
  const res = await fetch("/export_yaml");
  const text = await res.text();
  const box = document.getElementById("yamlBox");
  box.value = text;
  box.style.display = "block";
  box.select();
  try { navigator.clipboard.writeText(text); } catch (e) {}
  setStatus("已生成 YAML（若浏览器允许已复制到剪贴板）", false);
}

async function resetParams() {
  if (timer) { clearTimeout(timer); timer = null; }
  editingField = null;
  try {
    const res = await fetch("/reset", {method: "POST"});
    const data = await res.json();
    if (!data.ok) setStatus("重置失败: " + (data.error || "unknown"), true);
    else { applyState(data, false); setStatus("已重置为初始参数", false); }
  } catch (err) {
    setStatus("重置请求失败: " + (err && err.message ? err.message : String(err)), true);
  }
}

function applyState(s, fromPost) {
  let pills = `<span class="stat-pill">UI: ${s.ui_fps.toFixed(1)} FPS</span>` +
              `<span class="stat-pill">5路检测合计: ${s.total_5cam_det_ms.toFixed(1)} ms</span>` +
              `<span class="stat-pill">渲染+JPEG: ${s.render_encode_ms.toFixed(1)} ms</span>`;
  if (s.selected_cam === "all") {
    const mc = s.main_camera;
    pills += `<span class="stat-pill">主(${mc.fps.toFixed(1)}fps, det=${mc.det_ms.toFixed(1)}ms, A=${mc.armors_count})</span>`;
    for (const c of s.cameras) {
      pills += `<span class="stat-pill">${c.role}(${c.fps.toFixed(1)}fps, det=${c.det_ms.toFixed(1)}ms, A=${c.armors_count})</span>`;
    }
  } else {
    pills += `<span class="stat-pill">${s.width}x${s.height}</span>` +
      `<span class="stat-pill">det: ${s.det_ms.toFixed(2)} ms</span>` +
      `<span class="stat-pill">亮度均值/P95: ${s.mean_luma.toFixed(1)} / ${s.p95_luma.toFixed(0)}</span>` +
      `<span class="stat-pill">过爆(&ge;250): ${s.overexposed_pct.toFixed(2)}%</span>` +
      `<span class="stat-pill">二值白点: ${s.binary_white_pct.toFixed(2)}%</span>` +
      `<span class="stat-pill">轮廓:${s.contours_count} 灯条:${s.lights_count} 候选:${s.candidates_count} 识别:${s.armors_count}</span>` +
      `<span class="stat-pill">结果: ${s.recognized_summary || "none"}</span>`;
  }
  document.getElementById("stats").innerHTML = pills;

  s.cameras.forEach((c, i) => {
    const btn = document.querySelector(`button[data-cam="cam${i}"]`);
    if (btn) btn.textContent = `${c.role} (${c.usb_port})`;
  });
  document.querySelectorAll("button[data-cam]").forEach(btn => {
    btn.classList.toggle("active", btn.dataset.cam === s.selected_cam);
  });
  document.querySelectorAll("button[data-view]").forEach(btn => {
    btn.classList.toggle("active", btn.dataset.view === s.view_mode);
  });

  const targetChanged = (s.det_target !== currentDetTarget);
  currentDetTarget = s.det_target || "main";
  document.querySelectorAll("button[data-det-target]").forEach(btn => {
    btn.classList.toggle("active", btn.dataset.detTarget === currentDetTarget);
  });
  document.getElementById("detTargetTag").textContent =
    currentDetTarget === "omni" ? "4路副相机 (omni_rm_detector)" : "主相机 (main_rm_detector)";

  const mc = s.main_camera;
  document.getElementById("mvStatusTag").textContent = `${mc.fps.toFixed(1)} fps | A=${mc.armors_count}`;
  document.getElementById("effMvExp").textContent = `实测 ${mc.exposure_ms.toFixed(3)} ms`;
  document.getElementById("effMvGamma").textContent = `实测 ${mc.gamma.toFixed(2)}`;

  const ac = s.cameras[s.active_cam_index] || s.cameras[0];
  document.getElementById("activeCamTag").textContent = s.sync_all ? "全部4路" : `${ac.role} (${ac.usb_port})`;
  document.getElementById("effAe").textContent = ac.ae_manual ? "手动" : "自动";
  document.getElementById("effExp").textContent = `实测 ${ac.exposure} (${(ac.exposure * 0.1).toFixed(1)} ms)`;
  document.getElementById("effGamma").textContent = `实测 ${ac.gamma}`;
  document.getElementById("effGain").textContent = `实测 ${ac.gain}`;
  document.getElementById("effWbAuto").textContent = ac.wb_auto ? "自动" : "手动";
  document.getElementById("effWbTemp").textContent = `实测 ${ac.wb_temp} K`;
  document.getElementById("effGreenGain").textContent = `实测 ${ac.green_gain.toFixed(2)}`;

  if (targetChanged) editingField = null;
  if (!initialized || !fromPost || targetChanged) {
    document.getElementById("sync_all").checked = !!s.sync_all;
    document.getElementById("ae_manual").value = String(s.ae_manual);
    document.getElementById("wb_auto").value = String(s.wb_auto);
    document.getElementById("detect_color").value = s.detect_color;
    for (const f of numericFields) {
      if (!targetChanged && fromPost) continue;
      if (editingField === f) continue;
      if (targetChanged && !detectorFields.has(f) && fromPost) continue;
      const r = document.getElementById(f + "_r");
      const n = document.getElementById(f);
      r.value = s[f];
      n.value = s[f];
    }
    initialized = true;
  }
  if (s.last_error) setStatus("错误: " + s.last_error, true);
}

async function pollState() {
  try {
    const res = await fetch("/state");
    if (res.ok) applyState(await res.json(), false);
  } catch (e) {}
}

setInterval(pollState, 500);
pollState();
</script>
</body>
</html>
)HTML";

bool send_all(int fd, const void * data, size_t len)
{
  const auto * ptr = static_cast<const char *>(data);
  size_t sent = 0;
  while (sent < len) {
    const ssize_t n = ::send(fd, ptr + sent, len - sent, MSG_NOSIGNAL);
    if (n <= 0) {
      if (n < 0 && errno == EINTR) continue;
      return false;
    }
    sent += static_cast<size_t>(n);
  }
  return true;
}

void send_http_response(
  int fd, const std::string & status, const std::string & content_type, const std::string & body)
{
  std::ostringstream hdr;
  hdr << "HTTP/1.1 " << status << "\r\n"
      << "Content-Type: " << content_type << "\r\n"
      << "Content-Length: " << body.size() << "\r\n"
      << "Cache-Control: no-store\r\n"
      << "Connection: close\r\n\r\n";
  const std::string h = hdr.str();
  (void)(send_all(fd, h.data(), h.size()) && send_all(fd, body.data(), body.size()));
}

std::string apply_params_update(
  SharedState & shared, const std::unordered_map<std::string, std::string> & kv)
{
  std::lock_guard<std::mutex> lk(shared.mutex);
  DebugParams next = shared.params;
  MainCamState next_mc = shared.main_cam;
  auto next_cams = shared.cams;

  auto reject = [](const std::string & msg) -> std::string {
    return "{\"ok\":false,\"error\":\"" + json_escape(msg) + "\"}";
  };

  if (auto it = kv.find("selected_cam"); it != kv.end()) {
    const auto & sc = it->second;
    bool valid = (sc == "all" || sc == "main");
    if (!valid && sc.rfind("cam", 0) == 0) {
      int idx = -1;
      valid = parse_int_strict(sc.substr(3), idx) && idx >= 0 &&
              static_cast<size_t>(idx) < next_cams.size();
    }
    if (!valid) return reject("invalid selected_cam");
    next.selected_cam = sc;
    if (sc == "main") next.det_target = "main";
    else if (sc.rfind("cam", 0) == 0) next.det_target = "omni";
  }

  if (auto it = kv.find("det_target"); it != kv.end()) {
    if (it->second != "main" && it->second != "omni") {
      return reject("det_target must be main or omni");
    }
    next.det_target = it->second;
  }

  if (auto it = kv.find("view_mode"); it != kv.end()) {
    const auto & m = it->second;
    if (m != "grid" && m != "raw" && m != "binary" && m != "lights" && m != "numbers" &&
        m != "final") {
      return reject("invalid view_mode");
    }
    next.view_mode = m;
    if (next.selected_cam == "all") next.selected_cam = "main";
  }

  if (auto it = kv.find("sync_all"); it != kv.end()) {
    next.sync_all = (it->second == "1" || it->second == "true");
  }

  if (auto it = kv.find("mv_exposure_ms"); it != kv.end()) {
    double v = 0.0;
    if (!parse_double_strict(it->second, v) || v < 0.05 || v > 500.0) {
      return reject("mv_exposure_ms must be in [0.05, 500.0]");
    }
    next_mc.exposure_ms = v;
    next_mc.apply_exp = true;
    next_mc.dirty = true;
  }

  if (auto it = kv.find("mv_gamma"); it != kv.end()) {
    double v = 0.0;
    if (!parse_double_strict(it->second, v) || v < 0.1 || v > 5.0) {
      return reject("mv_gamma must be in [0.1, 5.0]");
    }
    next_mc.gamma = v;
    next_mc.apply_gam = true;
    next_mc.dirty = true;
  }

  if (auto it = kv.find("detect_color"); it != kv.end()) {
    if (it->second == "red" || it->second == "0") {
      next.detect_color = rm_detector::RED;
      next.main_det.dirty = true;
      next.omni_det.dirty = true;
    } else if (it->second == "blue" || it->second == "1") {
      next.detect_color = rm_detector::BLUE;
      next.main_det.dirty = true;
      next.omni_det.dirty = true;
    } else {
      return reject("detect_color must be red or blue");
    }
  }

  DetectorTuneParams & det = (next.det_target == "omni") ? next.omni_det : next.main_det;

  auto check_double = [&](const char * key, double min_v, double max_v, double & dst) -> std::string {
    auto it = kv.find(key);
    if (it == kv.end()) return "";
    double v = 0.0;
    if (!parse_double_strict(it->second, v) || v < min_v || v > max_v) {
      return std::string(key) + " out of range";
    }
    dst = v;
    det.dirty = true;
    return "";
  };

  if (auto it = kv.find("binary_thres"); it != kv.end()) {
    int v = 0;
    if (!parse_int_strict(it->second, v) || v < 1 || v > 254) {
      return reject("binary_thres must be in [1, 254]");
    }
    det.binary_thres = v;
    det.dirty = true;
  }

  if (auto it = kv.find("number_binary_thres"); it != kv.end()) {
    int v = 0;
    if (!parse_int_strict(it->second, v) || v < 0 || v > 254) {
      return reject("number_binary_thres must be in [0, 254]");
    }
    det.number_binary_thres = v;
    det.dirty = true;
  }

  for (const auto & err : {
         check_double("light_min_ratio", 0.01, 1.0, det.light_min_ratio),
         check_double("light_max_ratio", 0.05, 2.0, det.light_max_ratio),
         check_double("light_max_angle", 1.0, 89.0, det.light_max_angle),
         check_double("armor_min_light_ratio", 0.1, 1.0, det.armor_min_light_ratio),
         check_double("armor_min_small_center_distance", 0.1, 5.0, det.armor_min_small_center_distance),
         check_double("armor_max_small_center_distance", 0.5, 8.0, det.armor_max_small_center_distance),
         check_double("armor_min_large_center_distance", 0.5, 8.0, det.armor_min_large_center_distance),
         check_double("armor_max_large_center_distance", 1.0, 12.0, det.armor_max_large_center_distance),
         check_double("armor_max_angle", 1.0, 89.0, det.armor_max_angle),
         check_double("classifier_threshold", 0.01, 1.0, det.classifier_threshold),
       }) {
    if (!err.empty()) return reject(err);
  }

  if (det.light_min_ratio >= det.light_max_ratio) {
    return reject("light_min_ratio must be < light_max_ratio");
  }
  if (det.armor_min_small_center_distance >= det.armor_max_small_center_distance) {
    return reject("armor_min_small_center_distance must be < max_small");
  }
  if (det.armor_min_large_center_distance >= det.armor_max_large_center_distance) {
    return reject("armor_min_large_center_distance must be < max_large");
  }

  bool set_ae = false, ae_manual = false;
  bool set_exp = false; int exp_val = 0;
  bool set_gam = false; int gam_val = 0;
  bool set_gn = false; int gn_val = 0;
  bool set_wb_auto = false, wb_auto = false;
  bool set_wb_temp = false; int wb_temp_val = 4600;
  bool set_green_gain = false; double green_gain_val = 1.0;

  if (auto it = kv.find("ae_manual"); it != kv.end()) {
    int v = 0;
    if (!parse_int_strict(it->second, v) || (v != 0 && v != 1)) {
      return reject("ae_manual must be 0 or 1");
    }
    set_ae = true;
    ae_manual = (v == 1);
  }
  if (auto it = kv.find("exposure"); it != kv.end()) {
    if (!parse_int_strict(it->second, exp_val) || exp_val < 1 || exp_val > 10000) {
      return reject("exposure must be in [1, 10000]");
    }
    set_exp = true;
  }
  if (auto it = kv.find("gamma"); it != kv.end()) {
    if (!parse_int_strict(it->second, gam_val) || gam_val < 100 || gam_val > 500) {
      return reject("gamma must be in [100, 500]");
    }
    set_gam = true;
  }
  if (auto it = kv.find("gain"); it != kv.end()) {
    if (!parse_int_strict(it->second, gn_val) || gn_val < 16 || gn_val > 256) {
      return reject("gain must be in [16, 256]");
    }
    set_gn = true;
  }
  if (auto it = kv.find("wb_auto"); it != kv.end()) {
    int v = 0;
    if (!parse_int_strict(it->second, v) || (v != 0 && v != 1)) {
      return reject("wb_auto must be 0 or 1");
    }
    set_wb_auto = true;
    wb_auto = (v == 1);
  }
  if (auto it = kv.find("wb_temp"); it != kv.end()) {
    if (!parse_int_strict(it->second, wb_temp_val) || wb_temp_val < 2800 || wb_temp_val > 6500) {
      return reject("wb_temp must be in [2800, 6500]");
    }
    set_wb_temp = true;
  }
  if (auto it = kv.find("green_gain"); it != kv.end()) {
    if (!parse_double_strict(it->second, green_gain_val) || !sp_camera::valid_green_gain(green_gain_val)) {
      return reject("green_gain must be in [0.25, 2.0]");
    }
    set_green_gain = true;
  }

  if (set_ae || set_exp || set_gam || set_gn || set_wb_auto || set_wb_temp || set_green_gain) {
    const int target_idx = selected_cam_index(next.selected_cam, next_cams.size());
    for (size_t i = 0; i < next_cams.size(); ++i) {
      if (!next.sync_all && static_cast<int>(i) != target_idx) continue;
      auto & c = next_cams[i];
      if (set_ae) { c.ae_manual = ae_manual; c.apply_ae = true; }
      if (set_exp) { c.exposure = exp_val; c.ae_manual = true; c.apply_exp = true; }
      if (set_gam) { c.gamma = gam_val; c.apply_gam = true; }
      if (set_gn) { c.gain = gn_val; c.apply_gn = true; }
      if (set_wb_auto) { c.wb_auto = wb_auto; c.apply_wb_auto = true; }
      if (set_wb_temp) { c.wb_temp = wb_temp_val; c.wb_auto = false; c.apply_wb_temp = true; }
      if (set_green_gain) { c.green_gain = green_gain_val; c.apply_green_gain = true; }
      c.dirty = true;
    }
  }

  shared.params = next;
  shared.main_cam = next_mc;
  shared.cams = std::move(next_cams);
  return "";
}

void handle_client(int client_fd, SharedState & shared, JpegFrameHub & hub)
{
  struct timeval tv{};
  tv.tv_sec = 5;
  ::setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  ::setsockopt(client_fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

  std::string req;
  char buf[4096];
  size_t hdr_end = std::string::npos;
  while (req.size() < 65536) {
    const ssize_t n = ::recv(client_fd, buf, sizeof(buf), 0);
    if (n <= 0) { ::close(client_fd); return; }
    req.append(buf, static_cast<size_t>(n));
    hdr_end = req.find("\r\n\r\n");
    if (hdr_end != std::string::npos) break;
  }
  if (hdr_end == std::string::npos) { ::close(client_fd); return; }

  const size_t first_crlf = req.find("\r\n");
  std::istringstream rls(req.substr(0, first_crlf));
  std::string method, target;
  rls >> method >> target;
  const size_t qpos = target.find('?');
  const std::string path = (qpos == std::string::npos) ? target : target.substr(0, qpos);

  size_t content_length = 0;
  {
    std::istringstream hs(req.substr(0, hdr_end));
    std::string line;
    while (std::getline(hs, line)) {
      std::string low = line;
      for (char & c : low) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
      const std::string prefix = "content-length:";
      if (low.rfind(prefix, 0) == 0) {
        content_length = static_cast<size_t>(std::strtoull(low.c_str() + prefix.size(), nullptr, 10));
      }
    }
  }

  std::string body = req.substr(hdr_end + 4);
  if (content_length > 65536) {
    send_http_response(client_fd, "413 Payload Too Large", "text/plain", "Payload too large");
    ::close(client_fd);
    return;
  }
  while (body.size() < content_length) {
    const ssize_t n = ::recv(client_fd, buf, sizeof(buf), 0);
    if (n <= 0) break;
    body.append(buf, static_cast<size_t>(n));
  }
  if (body.size() > content_length) body.resize(content_length);

  if (method == "GET" && (path == "/" || path == "/index.html")) {
    send_http_response(client_fd, "200 OK", "text/html; charset=utf-8", kIndexHtml);
  } else if (method == "GET" && path == "/state") {
    send_http_response(client_fd, "200 OK", "application/json", build_state_json(shared));
  } else if (method == "GET" && path == "/export_yaml") {
    send_http_response(client_fd, "200 OK", "text/plain; charset=utf-8", build_export_yaml(shared));
  } else if (method == "POST" && path == "/snapshot") {
    {
      std::lock_guard<std::mutex> lk(shared.mutex);
      shared.params.snapshot_requested = true;
    }
    send_http_response(client_fd, "200 OK", "application/json", "{\"ok\":true}");
  } else if (method == "POST" && path == "/reset") {
    {
      std::lock_guard<std::mutex> lk(shared.mutex);
      const std::string cur_cam = shared.params.selected_cam;
      const std::string cur_det = shared.params.det_target;
      const std::string cur_view = shared.params.view_mode;
      const bool cur_sync = shared.params.sync_all;
      shared.params = shared.initial_params;
      shared.params.selected_cam = cur_cam;
      shared.params.det_target = cur_det;
      shared.params.view_mode = cur_view;
      shared.params.sync_all = cur_sync;
      shared.params.main_det.dirty = true;
      shared.params.omni_det.dirty = true;

      shared.main_cam.exposure_ms = shared.initial_main_cam.exposure_ms;
      shared.main_cam.gamma = shared.initial_main_cam.gamma;
      shared.main_cam.apply_exp = true;
      shared.main_cam.apply_gam = true;
      shared.main_cam.dirty = true;

      for (size_t i = 0; i < shared.cams.size(); ++i) {
        shared.cams[i].ae_manual = shared.initial_cams[i].ae_manual;
        shared.cams[i].exposure = shared.initial_cams[i].exposure;
        shared.cams[i].gamma = shared.initial_cams[i].gamma;
        shared.cams[i].gain = shared.initial_cams[i].gain;
        shared.cams[i].wb_auto = shared.initial_cams[i].wb_auto;
        shared.cams[i].wb_temp = shared.initial_cams[i].wb_temp;
        shared.cams[i].green_gain = shared.initial_cams[i].green_gain;
        shared.cams[i].apply_ae = true;
        shared.cams[i].apply_exp = shared.cams[i].ae_manual;
        shared.cams[i].apply_gam = true;
        shared.cams[i].apply_gn = true;
        shared.cams[i].apply_wb_auto = true;
        shared.cams[i].apply_wb_temp = !shared.cams[i].wb_auto;
        shared.cams[i].apply_green_gain = true;
        shared.cams[i].dirty = true;
      }
    }
    send_http_response(client_fd, "200 OK", "application/json", build_state_json(shared));
  } else if (method == "POST" && path == "/params") {
    const auto kv = parse_form_urlencoded(body);
    const std::string err_json = apply_params_update(shared, kv);
    if (!err_json.empty()) {
      send_http_response(client_fd, "400 Bad Request", "application/json", err_json);
    } else {
      send_http_response(client_fd, "200 OK", "application/json", build_state_json(shared));
    }
  } else if (method == "GET" && path == "/stream") {
    const std::string hdr =
      "HTTP/1.1 200 OK\r\n"
      "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
      "Cache-Control: no-store, no-cache, must-revalidate\r\n"
      "Connection: close\r\n\r\n";
    if (!send_all(client_fd, hdr.data(), hdr.size())) { ::close(client_fd); return; }
    uint64_t seq = 0;
    std::vector<unsigned char> jpeg;
    while (g_stop == 0) {
      if (!hub.wait_next(seq, jpeg)) break;
      if (jpeg.empty()) continue;
      std::ostringstream part;
      part << "--frame\r\n"
           << "Content-Type: image/jpeg\r\n"
           << "Content-Length: " << jpeg.size() << "\r\n\r\n";
      const std::string part_hdr = part.str();
      if (!send_all(client_fd, part_hdr.data(), part_hdr.size())) break;
      if (!send_all(client_fd, jpeg.data(), jpeg.size())) break;
      if (!send_all(client_fd, "\r\n", 2)) break;
    }
  } else {
    send_http_response(client_fd, "404 Not Found", "text/plain", "Not Found");
  }
  ::close(client_fd);
}

class HttpServer
{
public:
  HttpServer(const std::string & host, int port, SharedState & shared, JpegFrameHub & hub)
  : shared_(shared), hub_(hub)
  {
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) throw std::runtime_error("socket() failed: " + std::string(std::strerror(errno)));
    int opt = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (::inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
      ::close(listen_fd_);
      listen_fd_ = -1;
      throw std::invalid_argument("Invalid --http-host IPv4 address: " + host);
    }
    if (::bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
      const int err = errno;
      ::close(listen_fd_);
      listen_fd_ = -1;
      throw std::runtime_error("bind(" + host + ":" + std::to_string(port) + ") failed: " + std::strerror(err));
    }
    if (::listen(listen_fd_, 16) != 0) {
      const int err = errno;
      ::close(listen_fd_);
      listen_fd_ = -1;
      throw std::runtime_error("listen() failed: " + std::string(std::strerror(err)));
    }
    accept_thread_ = std::thread([this]() { accept_loop(); });
  }

  ~HttpServer() { stop(); }

  void stop()
  {
    if (listen_fd_ >= 0) {
      ::shutdown(listen_fd_, SHUT_RDWR);
      ::close(listen_fd_);
      listen_fd_ = -1;
    }
    hub_.wake_all();
    if (accept_thread_.joinable()) accept_thread_.join();
    std::vector<Worker> to_join;
    {
      std::lock_guard<std::mutex> lk(workers_mutex_);
      to_join.swap(workers_);
    }
    for (auto & w : to_join) {
      if (w.thread.joinable()) w.thread.join();
    }
  }

private:
  struct Worker
  {
    std::shared_ptr<std::atomic<bool>> done;
    std::thread thread;
  };

  void reap_finished_workers_locked()
  {
    for (size_t i = 0; i < workers_.size();) {
      if (workers_[i].done->load(std::memory_order_acquire)) {
        if (workers_[i].thread.joinable()) workers_[i].thread.join();
        workers_[i] = std::move(workers_.back());
        workers_.pop_back();
      } else {
        ++i;
      }
    }
  }

  void accept_loop()
  {
    while (g_stop == 0 && listen_fd_ >= 0) {
      pollfd pfd{};
      pfd.fd = listen_fd_;
      pfd.events = POLLIN;
      if (::poll(&pfd, 1, 200) <= 0) continue;
      sockaddr_in cli{};
      socklen_t cli_len = sizeof(cli);
      const int cfd = ::accept(listen_fd_, reinterpret_cast<sockaddr *>(&cli), &cli_len);
      if (cfd < 0) continue;

      std::lock_guard<std::mutex> lk(workers_mutex_);
      reap_finished_workers_locked();
      if (workers_.size() >= 32) { ::close(cfd); continue; }
      auto done = std::make_shared<std::atomic<bool>>(false);
      std::thread th([this, cfd, done]() {
        struct DoneGuard
        {
          std::shared_ptr<std::atomic<bool>> flag;
          ~DoneGuard() { flag->store(true, std::memory_order_release); }
        } guard{done};
        handle_client(cfd, shared_, hub_);
      });
      workers_.push_back(Worker{std::move(done), std::move(th)});
    }
  }

  SharedState & shared_;
  JpegFrameHub & hub_;
  int listen_fd_ = -1;
  std::thread accept_thread_;
  std::mutex workers_mutex_;
  std::vector<Worker> workers_;
};

void compute_luma_stats(
  const cv::Mat & bgr, std::array<int, 64> & hist_bins, double & mean_luma, double & p95_luma,
  double & overexposed_pct)
{
  cv::Mat gray;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  std::array<int, 256> hist{};
  for (int r = 0; r < gray.rows; ++r) {
    const unsigned char * row = gray.ptr<unsigned char>(r);
    for (int c = 0; c < gray.cols; ++c) hist[row[c]]++;
  }
  const size_t total = static_cast<size_t>(gray.rows) * static_cast<size_t>(gray.cols);
  double sum = 0.0;
  size_t overexposed = 0, cumulative = 0;
  const size_t p95_target = static_cast<size_t>(0.95 * static_cast<double>(total));
  bool found_p95 = false;
  p95_luma = 0.0;
  hist_bins.fill(0);
  for (int v = 0; v < 256; ++v) {
    const int cnt = hist[static_cast<size_t>(v)];
    sum += static_cast<double>(v) * static_cast<double>(cnt);
    if (v >= 250) overexposed += static_cast<size_t>(cnt);
    cumulative += static_cast<size_t>(cnt);
    if (!found_p95 && cumulative >= p95_target) {
      p95_luma = static_cast<double>(v);
      found_p95 = true;
    }
    hist_bins[static_cast<size_t>(v / 4)] += cnt;
  }
  mean_luma = (total > 0) ? (sum / static_cast<double>(total)) : 0.0;
  overexposed_pct =
    (total > 0) ? (100.0 * static_cast<double>(overexposed) / static_cast<double>(total)) : 0.0;
}

void draw_banner(cv::Mat & img, const std::string & text, cv::Scalar color = cv::Scalar(0, 255, 255))
{
  const int bar_h = std::min(34, std::max(26, img.rows / 18));
  cv::rectangle(img, cv::Point(0, 0), cv::Point(img.cols, bar_h), cv::Scalar(16, 20, 26), cv::FILLED);
  cv::putText(
    img, text, cv::Point(8, bar_h - 8), cv::FONT_HERSHEY_SIMPLEX, 0.48, color, 1, cv::LINE_AA);
}

void draw_detected_armors(cv::Mat & out, const std::vector<rm_detector::Armor> & armors)
{
  for (const auto & armor : armors) {
    const std::vector<cv::Point> poly = {
      armor.left_light.top, armor.right_light.top, armor.right_light.bottom,
      armor.left_light.bottom};
    cv::polylines(out, poly, true, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    const std::string tag =
      armor.classfication_result + " [" +
      rm_detector::ARMOR_TYPE_STR[static_cast<int>(armor.type)] + "]";
    int baseline = 0;
    const cv::Size tsz = cv::getTextSize(tag, cv::FONT_HERSHEY_SIMPLEX, 0.65, 2, &baseline);
    const int tx = std::clamp(static_cast<int>(armor.left_light.top.x), 4, std::max(4, out.cols - tsz.width - 10));
    const int ty = std::clamp(static_cast<int>(armor.left_light.top.y) - 8, tsz.height + 40, out.rows - 6);
    cv::rectangle(
      out, cv::Point(tx - 3, ty - tsz.height - 4),
      cv::Point(tx + tsz.width + 4, ty + baseline), cv::Scalar(12, 24, 16), cv::FILLED);
    cv::putText(
      out, tag, cv::Point(tx, ty), cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(0, 255, 160), 2,
      cv::LINE_AA);
  }
}

std::string summarize_armors(const std::vector<rm_detector::Armor> & armors)
{
  if (armors.empty()) return "none";
  std::ostringstream rs;
  for (size_t k = 0; k < armors.size(); ++k) {
    if (k > 0) rs << ", ";
    rs << armors[k].classfication_result;
  }
  return rs.str();
}

cv::Mat render_stage1_raw(
  const cv::Mat & raw, const std::array<int, 64> & hist_bins, const std::string & title_info,
  double mean_luma, double p95_luma, double overexposed_pct)
{
  cv::Mat out = raw.clone();
  const int box_w = std::min(320, out.cols / 3);
  const int box_h = std::min(120, out.rows / 4);
  const int x0 = 12, y0 = out.rows - box_h - 12;
  if (x0 >= 0 && y0 >= 0 && x0 + box_w <= out.cols && y0 + box_h <= out.rows) {
    cv::Mat roi = out(cv::Rect(x0, y0, box_w, box_h));
    roi *= 0.4;
    cv::rectangle(out, cv::Rect(x0, y0, box_w, box_h), cv::Scalar(90, 110, 130), 1);
    int max_bin = 1;
    for (int cnt : hist_bins) max_bin = std::max(max_bin, cnt);
    const double bin_w = static_cast<double>(box_w - 8) / 64.0;
    for (int i = 0; i < 64; ++i) {
      const int h = static_cast<int>(
        static_cast<double>(hist_bins[static_cast<size_t>(i)]) / static_cast<double>(max_bin) *
        static_cast<double>(box_h - 18));
      const int bx = x0 + 4 + static_cast<int>(i * bin_w);
      const int bw = std::max(1, static_cast<int>(bin_w) - 1);
      const cv::Scalar col = (i >= 62) ? cv::Scalar(0, 0, 255) : cv::Scalar(220, 200, 100);
      cv::rectangle(
        out, cv::Point(bx, y0 + box_h - 4 - h), cv::Point(bx + bw, y0 + box_h - 4), col,
        cv::FILLED);
    }
    cv::putText(
      out, "Luma Hist [0..255] (Red>=248)", cv::Point(x0 + 6, y0 + 14),
      cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(220, 220, 220), 1, cv::LINE_AA);
  }
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(1)
      << "[1.RAW " << title_info << "] mean=" << mean_luma
      << " p95=" << static_cast<int>(p95_luma) << " sat=" << overexposed_pct << "%";
  draw_banner(out, oss.str(), cv::Scalar(255, 220, 100));
  return out;
}

cv::Mat render_stage2_binary(const cv::Mat & binary_img, int thres, double & white_pct)
{
  const int nz = cv::countNonZero(binary_img);
  const size_t total = static_cast<size_t>(binary_img.rows) * static_cast<size_t>(binary_img.cols);
  white_pct = (total > 0) ? (100.0 * static_cast<double>(nz) / static_cast<double>(total)) : 0.0;
  cv::Mat out;
  cv::cvtColor(binary_img, out, cv::COLOR_GRAY2BGR);
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2)
      << "[2.BINARY] thres=" << thres << " white=" << white_pct << "%";
  draw_banner(out, oss.str(), cv::Scalar(255, 255, 255));
  return out;
}

cv::Mat render_stage3_lights(
  const cv::Mat & raw, const cv::Mat & binary_img, const rm_detector::Detector & detector,
  size_t & contours_count)
{
  cv::Mat out = raw.clone();
  out *= 0.35;
  std::vector<std::vector<cv::Point>> contours;
  std::vector<cv::Vec4i> hierarchy;
  cv::Mat bin_copy = binary_img.clone();
  cv::findContours(bin_copy, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  contours_count = contours.size();
  cv::drawContours(out, contours, -1, cv::Scalar(110, 110, 110), 1);

  for (const auto & light : detector.lights()) {
    cv::Point2f pts[4];
    light.points(pts);
    const cv::Scalar box_col =
      (light.color == rm_detector::RED) ? cv::Scalar(0, 90, 255) : cv::Scalar(255, 200, 0);
    for (int k = 0; k < 4; ++k) cv::line(out, pts[k], pts[(k + 1) % 4], box_col, 2);
  }
  std::ostringstream hdr;
  hdr << "[3.LIGHTS+PAIR] contours=" << contours_count
      << " cand=" << detector.debug_lights.size()
      << " ok=" << detector.lights().size()
      << " pairs=" << detector.debug_armors.size();
  draw_banner(out, hdr.str(), cv::Scalar(120, 255, 120));
  return out;
}

const rm_detector::Armor * find_matching_final_armor(
  const rm_detector::Armor & cand, const std::vector<rm_detector::Armor> & final_armors)
{
  for (const auto & fin : final_armors) {
    if (cand.type == fin.type && cv::norm(cand.center - fin.center) < 1.0f) return &fin;
  }
  return nullptr;
}

cv::Mat render_stage4_numbers(
  const cv::Size & canvas_size, int num_bin_thres, const std::vector<rm_detector::Armor> & cand_armors,
  const std::vector<rm_detector::Armor> & final_armors)
{
  cv::Mat out(canvas_size, CV_8UC3, cv::Scalar(18, 22, 28));
  if (cand_armors.empty()) {
    cv::putText(
      out, "No matched armor candidates", cv::Point(40, out.rows / 2),
      cv::FONT_HERSHEY_SIMPLEX, 0.9, cv::Scalar(180, 190, 210), 2, cv::LINE_AA);
  } else {
    const int top_pad = 54, margin = 16, gap_x = 18, gap_y = 20, label_h = 46, cols = 4;
    const int n_show = std::min<int>(static_cast<int>(cand_armors.size()), 8);
    const int rows = (n_show + cols - 1) / cols;
    const int avail_w = std::max(100, (out.cols - margin * 2 - gap_x * (cols - 1)) / cols);
    const int avail_h =
      std::max(100, (out.rows - top_pad - margin - gap_y * std::max(0, rows - 1)) / std::max(1, rows));
    const int tile_w = std::min(avail_w, std::max(80, (avail_h - label_h) * 20 / 28));
    const int tile_h = tile_w * 28 / 20;
    for (int i = 0; i < n_show; ++i) {
      const auto & cand = cand_armors[static_cast<size_t>(i)];
      const auto * fin = find_matching_final_armor(cand, final_armors);
      const bool passed = (fin != nullptr);
      const cv::Scalar border_col = passed ? cv::Scalar(60, 230, 80) : cv::Scalar(60, 110, 255);
      const int x0 = margin + (i % cols) * (avail_w + gap_x);
      const int y0 = top_pad + (i / cols) * (tile_h + label_h + gap_y);
      if (x0 + tile_w >= out.cols || y0 + tile_h + label_h >= out.rows) continue;
      if (!cand.number_img.empty()) {
        cv::Mat roi_bgr, scaled;
        cv::cvtColor(cand.number_img, roi_bgr, cv::COLOR_GRAY2BGR);
        cv::resize(roi_bgr, scaled, cv::Size(tile_w, tile_h), 0, 0, cv::INTER_NEAREST);
        scaled.copyTo(out(cv::Rect(x0, y0, tile_w, tile_h)));
      }
      cv::rectangle(out, cv::Rect(x0 - 1, y0 - 1, tile_w + 2, tile_h + 2), border_col, 2);
      const std::string l2 = passed ? ("PASS: " + fin->classfication_result) : "REJECTED";
      cv::putText(
        out, l2, cv::Point(x0, y0 + tile_h + 24), cv::FONT_HERSHEY_SIMPLEX, 0.5, border_col, 1,
        cv::LINE_AA);
    }
  }
  std::ostringstream hdr;
  hdr << "[4.NUMBER BINARY "
      << (num_bin_thres > 0 ? ("thres=" + std::to_string(num_bin_thres)) : std::string("Otsu"))
      << "] cand=" << cand_armors.size() << " pass=" << final_armors.size();
  draw_banner(out, hdr.str(), cv::Scalar(165, 243, 252));
  return out;
}

cv::Mat render_stage5_final(
  const cv::Mat & raw, const rm_detector::Detector & detector, const std::string & title_info,
  double fps, double det_ms)
{
  cv::Mat out = raw.clone();
  detector.drawResults(out);
  draw_detected_armors(out, detector.armors());
  std::ostringstream hdr;
  hdr << std::fixed << std::setprecision(1)
      << "[5.FINAL " << title_info << "] fps=" << fps
      << " det=" << det_ms << "ms armors=" << detector.armors().size();
  draw_banner(out, hdr.str(), cv::Scalar(0, 255, 255));
  return out;
}

cv::Mat render_single_summary(
  const cv::Size & size, const DebugParams & p, bool is_main, const std::string & title,
  const std::string & line0, size_t cand_count, const std::vector<rm_detector::Armor> & final_armors)
{
  const DetectorTuneParams & dp = is_main ? p.main_det : p.omni_det;
  const std::string grp_name = is_main ? "main_rm_detector" : "omni_rm_detector";
  cv::Mat card(size, CV_8UC3, cv::Scalar(16, 21, 28));
  draw_banner(card, "[6.SUMMARY] " + title, cv::Scalar(220, 230, 245));
  std::vector<std::string> lines = {
    line0,
    grp_name + " (" + (p.detect_color == rm_detector::RED ? "red" : "blue") + ")",
    "binary_thres=" + std::to_string(dp.binary_thres) +
      "  num_thres=" + std::to_string(dp.number_binary_thres) +
      "  cls=" + cv::format("%.2f", dp.classifier_threshold),
    "cand/pass=" + std::to_string(cand_count) + "/" + std::to_string(final_armors.size()),
  };
  int y = 90;
  for (const auto & l : lines) {
    cv::putText(card, l, cv::Point(18, y), cv::FONT_HERSHEY_SIMPLEX, 0.72, cv::Scalar(200, 215, 235), 2, cv::LINE_AA);
    y += 46;
  }
  return card;
}

cv::Mat compose_grid6(
  const cv::Mat & s1, const cv::Mat & s2, const cv::Mat & s3, const cv::Mat & s4,
  const cv::Mat & s5, const cv::Mat & s6)
{
  const int tile_w = 480, tile_h = 390;
  auto fit = [&](const cv::Mat & src) {
    cv::Mat r;
    cv::resize(src, r, cv::Size(tile_w, tile_h), 0, 0, cv::INTER_AREA);
    return r;
  };
  cv::Mat top, bot, grid;
  cv::hconcat(std::vector<cv::Mat>{fit(s1), fit(s2), fit(s3)}, top);
  cv::hconcat(std::vector<cv::Mat>{fit(s4), fit(s5), fit(s6)}, bot);
  cv::vconcat(top, bot, grid);
  return grid;
}

cv::Mat render_5cam_tile(
  const cv::Mat & raw, const rm_detector::Detector & detector, const std::string & banner)
{
  const int tw = 480, th = 390;
  cv::Mat annotated = raw.clone();
  draw_detected_armors(annotated, detector.armors());
  cv::Mat tile;
  cv::resize(annotated, tile, cv::Size(tw, th), 0, 0, cv::INTER_AREA);
  draw_banner(
    tile, banner,
    detector.armors().empty() ? cv::Scalar(200, 220, 240) : cv::Scalar(80, 255, 140));
  return tile;
}

cv::Mat render_5cam_summary_tile(
  const DebugParams & p, const MainCamState & mc, const std::vector<CamParamTarget> & cams,
  const Telemetry & tel)
{
  cv::Mat card(390, 480, CV_8UC3, cv::Scalar(16, 21, 28));
  draw_banner(card, "[5-CAM SUMMARY & LATENCY]", cv::Scalar(0, 255, 255));
  std::ostringstream s0, s1, s2;
  s0 << std::fixed << std::setprecision(1)
     << "UI: " << tel.ui_fps << "fps | 5CamDetSum: " << tel.total_5cam_det_ms << "ms";
  s1 << std::fixed << std::setprecision(1)
     << "CycleDet: " << tel.cycle_det_ms << "ms | Render+JPG: " << tel.render_encode_ms << "ms";
  s2 << std::fixed << std::setprecision(2)
     << (p.detect_color == rm_detector::RED ? "RED" : "BLUE")
     << " M:" << p.main_det.binary_thres << "/" << p.main_det.classifier_threshold
     << " O:" << p.omni_det.binary_thres << "/" << p.omni_det.classifier_threshold;

  std::vector<std::string> lines = {s0.str(), s1.str(), s2.str()};
  {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(1)
       << "MAIN(" << mc.serial << "): " << mc.fps << "fps rd=" << mc.read_ms
       << "ms det=" << mc.det_ms << "ms A=" << mc.armors_count;
    lines.push_back(ss.str());
  }
  for (size_t i = 0; i < cams.size(); ++i) {
    const auto & c = cams[i];
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(1)
       << "#" << (i + 1) << " " << c.role << ": " << c.fps << "fps dec=" << c.decode_ms
       << "ms det=" << c.det_ms << "ms A=" << c.armors_count;
    lines.push_back(ss.str());
  }

  int y = 58;
  for (const auto & line : lines) {
    cv::putText(card, line, cv::Point(10, y), cv::FONT_HERSHEY_SIMPLEX, 0.44, cv::Scalar(210, 225, 240), 1, cv::LINE_AA);
    y += 38;
  }
  return card;
}

DetectorTuneParams extract_det_tune_params(const rm_detector::Detector & det)
{
  DetectorTuneParams dp;
  dp.binary_thres = det.binary_thres;
  dp.light_min_ratio = det.l.min_ratio;
  dp.light_max_ratio = det.l.max_ratio;
  dp.light_max_angle = det.l.max_angle;
  dp.armor_min_light_ratio = det.a.min_light_ratio;
  dp.armor_min_small_center_distance = det.a.min_small_center_distance;
  dp.armor_max_small_center_distance = det.a.max_small_center_distance;
  dp.armor_min_large_center_distance = det.a.min_large_center_distance;
  dp.armor_max_large_center_distance = det.a.max_large_center_distance;
  dp.armor_max_angle = det.a.max_angle;
  dp.classifier_threshold = det.classifier ? det.classifier->threshold : 0.6;
  dp.number_binary_thres = det.classifier ? det.classifier->binary_thres : 0;
  dp.dirty = false;
  return dp;
}

void apply_det_tune_params(
  int detect_color, const DetectorTuneParams & dp, rm_detector::Detector & det)
{
  det.detect_color = detect_color;
  det.binary_thres = dp.binary_thres;
  det.l.min_ratio = dp.light_min_ratio;
  det.l.max_ratio = dp.light_max_ratio;
  det.l.max_angle = dp.light_max_angle;
  det.a.min_light_ratio = dp.armor_min_light_ratio;
  det.a.min_small_center_distance = dp.armor_min_small_center_distance;
  det.a.max_small_center_distance = dp.armor_max_small_center_distance;
  det.a.min_large_center_distance = dp.armor_min_large_center_distance;
  det.a.max_large_center_distance = dp.armor_max_large_center_distance;
  det.a.max_angle = dp.armor_max_angle;
  if (det.classifier) {
    det.classifier->threshold = dp.classifier_threshold;
    det.classifier->binary_thres = dp.number_binary_thres;
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  std::signal(SIGPIPE, SIG_IGN);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  cv::CommandLineParser cli(argc, argv, kCliKeys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const std::string config_path = cli.get<std::string>("config");
  const std::string serial_override = cli.get<std::string>("serial");
  const std::string ports_override_raw = cli.get<std::string>("ports");
  const int cv_threads_cli = cli.get<int>("opencv-threads");
  const std::string http_host = cli.get<std::string>("http-host");
  const int http_port = cli.get<int>("http-port");
  const int jpeg_quality = std::clamp(cli.get<int>("jpeg-quality"), 10, 100);
  const std::string save_dir = cli.get<std::string>("save-dir");
  const bool display = cli.has("display");

  try {
    if (!std::filesystem::is_regular_file(config_path)) {
      throw std::runtime_error("Config file does not exist: " + config_path);
    }
    const YAML::Node yaml = YAML::LoadFile(config_path);
    if (!yaml["omniperception"] || !yaml["omniperception"]["camera_keys"] || !yaml["usb_cameras"]) {
      throw std::invalid_argument("Missing omniperception.camera_keys or usb_cameras in " + config_path);
    }

    const int yaml_cv_threads =
      yaml["omniperception"]["opencv_num_threads"] ? yaml["omniperception"]["opencv_num_threads"].as<int>() : -1;
    const int cv_threads = (cv_threads_cli > 0) ? cv_threads_cli : yaml_cv_threads;
    if (cv_threads > 0) {
      cv::setNumThreads(cv_threads);
      tools::logger()->info("[omni_debug] cv::setNumThreads({})", cv_threads);
    }

    const auto cam_keys = yaml["omniperception"]["camera_keys"].as<std::vector<std::string>>();
    if (cam_keys.empty()) throw std::invalid_argument("omniperception.camera_keys is empty");

    std::vector<std::string> port_overrides;
    if (!ports_override_raw.empty()) {
      port_overrides = split_csv(ports_override_raw);
      if (port_overrides.size() != cam_keys.size()) {
        throw std::invalid_argument("--ports count must match camera_keys count");
      }
    }

    SharedState shared;
    std::unique_ptr<DebugMindVisionCamera> mv_cam;
    const std::string main_cam_name = yaml["camera_name"] ? yaml["camera_name"].as<std::string>() : "";
    if (main_cam_name == "mindvision") {
      mv_cam = std::make_unique<DebugMindVisionCamera>(yaml, serial_override);
      shared.main_cam.serial = mv_cam->serial();
      shared.main_cam.exposure_ms = mv_cam->effective_exposure_ms();
      shared.main_cam.gamma = mv_cam->effective_gamma();
    } else {
      shared.main_cam.serial = main_cam_name + " (use main_camera_detector_debug)";
      shared.main_cam.exposure_ms = yaml["exposure_ms"] ? yaml["exposure_ms"].as<double>() : 5.0;
      shared.main_cam.gamma = 1.0;
    }
    shared.initial_main_cam = shared.main_cam;

    std::vector<std::unique_ptr<DebugUvcCamera>> cameras;
    for (size_t i = 0; i < cam_keys.size(); ++i) {
      const std::string & key = cam_keys[i];
      const YAML::Node cn = yaml["usb_cameras"][key];
      if (!cn || !cn.IsMap()) throw std::invalid_argument("Missing usb_cameras." + key);

      CameraConfig cfg;
      cfg.key = key;
      cfg.role = cn["role"].as<std::string>(key);
      if (!port_overrides.empty()) {
        cfg.usb_port = port_overrides[i];
      } else {
        cfg.serial = cn["serial"].as<std::string>("");
        cfg.usb_port = cn["usb_port"].as<std::string>("");
      }
      cfg.decoder_backend = cn["decoder_backend"].as<std::string>("mpp");
      cfg.width = cn["width"].as<uint32_t>(1600);
      cfg.height = cn["height"].as<uint32_t>(1300);
      cfg.fps = cn["fps"].as<uint32_t>(10);
      cfg.payload = cn["payload"].as<uint32_t>(512);
      cfg.pool_size = cn["pool_size"].as<size_t>(3);
      cfg.decode_timeout_ms = cn["decode_timeout_ms"].as<int>(100);
      cfg.input_capacity = cn["input_capacity"].as<size_t>(8 * 1024 * 1024);
      cfg.init_exposure = cn["exposure"] ? cn["exposure"].as<int>() : -1;
      cfg.init_gamma = cn["gamma"] ? cn["gamma"].as<int>() : -1;
      cfg.init_gain = cn["gain"] ? cn["gain"].as<int>() : -1;
      cfg.init_wb_temp = cn["white_balance_temp"] ? cn["white_balance_temp"].as<int>() : -1;
      cfg.init_green_gain = cn["green_gain"] ? cn["green_gain"].as<double>() : 1.0;

      auto cam = std::make_unique<DebugUvcCamera>(std::move(cfg));
      const auto ctrl = cam->control_state();
      CamParamTarget target;
      target.key = cam->config().key;
      target.role = cam->config().role;
      target.serial = cam->config().serial;
      target.usb_port = sp_camera::usb_target_label(cam->config().serial, cam->config().usb_port);
      target.ae_manual = ctrl.ae_manual;
      target.exposure = ctrl.exposure;
      target.gamma = ctrl.gamma;
      target.gain = ctrl.gain;
      target.wb_auto = ctrl.wb_auto;
      target.wb_temp = ctrl.wb_temp;
      target.green_gain = ctrl.green_gain;
      shared.cams.push_back(target);
      shared.initial_cams.push_back(target);
      cameras.push_back(std::move(cam));
    }

    if (mv_cam) mv_cam->start();
    for (auto & cam : cameras) cam->start();

    rm_detector::Detector main_detector(rm_detector::load_config(config_path, "main_rm_detector"));
    rm_detector::Detector omni_detector(rm_detector::load_config(config_path, "omni_rm_detector"));
    {
      std::lock_guard<std::mutex> lk(shared.mutex);
      shared.params.detect_color = main_detector.detect_color;
      shared.params.main_det = extract_det_tune_params(main_detector);
      shared.params.omni_det = extract_det_tune_params(omni_detector);
      shared.initial_params = shared.params;
    }

    JpegFrameHub hub;
    std::unique_ptr<HttpServer> server;
    if (http_port > 0) {
      server = std::make_unique<HttpServer>(http_host, http_port, shared, hub);
      tools::logger()->info(
        "[omni_camera_detector_debug] 5-Camera HTTP UI listening on http://{}:{}/",
        http_host, http_port);
    }

    const size_t n_aux = cameras.size();
    uint64_t main_last_seq = 0;
    cv::Mat main_last_raw;
    std::chrono::steady_clock::time_point main_cap_ts{};
    cv::Mat main_cached_tile(390, 480, CV_8UC3, cv::Scalar(20, 24, 30));
    draw_banner(main_cached_tile, "MAIN waiting...", cv::Scalar(160, 175, 195));

    std::vector<uint64_t> aux_last_seqs(n_aux, 0);
    std::vector<cv::Mat> aux_last_raws(n_aux);
    std::vector<std::chrono::steady_clock::time_point> aux_cap_ts(n_aux);
    std::vector<cv::Mat> aux_cached_tiles(n_aux);
    for (size_t i = 0; i < n_aux; ++i) {
      aux_cached_tiles[i] = cv::Mat(390, 480, CV_8UC3, cv::Scalar(20, 24, 30));
      draw_banner(
        aux_cached_tiles[i],
        cameras[i]->config().role + "(" +
          sp_camera::usb_target_label(cameras[i]->config().serial, cameras[i]->config().usb_port) +
          ") waiting...",
        cv::Scalar(160, 175, 195));
    }

    const std::vector<int> encode_params = {cv::IMWRITE_JPEG_QUALITY, jpeg_quality};
    auto last_fps_ts = std::chrono::steady_clock::now();
    size_t ui_win_frames = 0;
    double ui_fps = 0.0;

    while (g_stop == 0) {
      DebugParams p;
      MainCamState mc_req;
      std::vector<CamParamTarget> aux_reqs;
      bool apply_main_det = false;
      bool apply_omni_det = false;
      bool want_snapshot = false;
      {
        std::lock_guard<std::mutex> lk(shared.mutex);
        p = shared.params;
        mc_req = shared.main_cam;
        aux_reqs = shared.cams;
        apply_main_det = shared.params.main_det.dirty;
        apply_omni_det = shared.params.omni_det.dirty;
        want_snapshot = shared.params.snapshot_requested;
        shared.params.main_det.dirty = false;
        shared.params.omni_det.dirty = false;
        shared.params.snapshot_requested = false;
        shared.main_cam.dirty = false;
        shared.main_cam.apply_exp = false;
        shared.main_cam.apply_gam = false;
        for (auto & c : shared.cams) {
          c.dirty = false; c.apply_ae = false; c.apply_exp = false;
          c.apply_gam = false; c.apply_gn = false;
          c.apply_wb_auto = false; c.apply_wb_temp = false;
          c.apply_green_gain = false;
        }
      }

      std::string cycle_error;
      if (mc_req.dirty && mv_cam) {
        try {
          double eff_e = mc_req.exposure_ms, eff_g = mc_req.gamma;
          if (mc_req.apply_exp) eff_e = mv_cam->set_exposure_ms(mc_req.exposure_ms);
          else eff_e = mv_cam->effective_exposure_ms();
          if (mc_req.apply_gam) eff_g = mv_cam->set_gamma(mc_req.gamma);
          else eff_g = mv_cam->effective_gamma();
          std::lock_guard<std::mutex> lk(shared.mutex);
          shared.main_cam.exposure_ms = eff_e;
          shared.main_cam.gamma = eff_g;
        } catch (const std::exception & e) {
          cycle_error = std::string("MindVision: ") + e.what();
          tools::logger()->warn("[omni_camera_detector_debug] {}", cycle_error);
        }
      }

      for (size_t i = 0; i < n_aux; ++i) {
        if (!aux_reqs[i].dirty) continue;
        try {
          const bool need_uvc = aux_reqs[i].apply_ae || aux_reqs[i].apply_exp ||
            aux_reqs[i].apply_gam || aux_reqs[i].apply_gn ||
            aux_reqs[i].apply_wb_auto || aux_reqs[i].apply_wb_temp;
          UvcControlState actual = cameras[i]->control_state();
          if (need_uvc) {
            actual = cameras[i]->apply_controls(
              aux_reqs[i].apply_ae, aux_reqs[i].ae_manual,
              aux_reqs[i].apply_exp, aux_reqs[i].exposure,
              aux_reqs[i].apply_gam, aux_reqs[i].gamma,
              aux_reqs[i].apply_gn, aux_reqs[i].gain,
              aux_reqs[i].apply_wb_auto, aux_reqs[i].wb_auto,
              aux_reqs[i].apply_wb_temp, aux_reqs[i].wb_temp);
          }
          double eff_green_gain = actual.green_gain;
          if (aux_reqs[i].apply_green_gain) {
            eff_green_gain = cameras[i]->set_green_gain(aux_reqs[i].green_gain);
          }
          std::lock_guard<std::mutex> lk(shared.mutex);
          shared.cams[i].ae_manual = actual.ae_manual;
          shared.cams[i].exposure = actual.exposure;
          shared.cams[i].gamma = actual.gamma;
          shared.cams[i].gain = actual.gain;
          shared.cams[i].wb_auto = actual.wb_auto;
          shared.cams[i].wb_temp = actual.wb_temp;
          shared.cams[i].green_gain = eff_green_gain;
        } catch (const std::exception & e) {
          cycle_error = aux_reqs[i].role + ": " + e.what();
          tools::logger()->warn("[omni_camera_detector_debug] UVC tune failed: {}", cycle_error);
        }
      }

      if (apply_main_det) apply_det_tune_params(p.detect_color, p.main_det, main_detector);
      if (apply_omni_det) apply_det_tune_params(p.detect_color, p.omni_det, omni_detector);

      bool main_updated = false;
      {
        double r_ms = 0.0, mfps = 0.0;
        uint64_t mcnt = 0;
        std::string merr;
        cv::Mat new_img;
        std::chrono::steady_clock::time_point cts{};
        if (mv_cam) {
          main_updated = mv_cam->snapshot_latest(main_last_seq, new_img, cts, r_ms, mfps, mcnt, merr);
        }
        if (main_updated) {
          main_last_raw = std::move(new_img);
          main_cap_ts = cts;
        }
        std::lock_guard<std::mutex> lk(shared.mutex);
        shared.main_cam.read_ms = r_ms;
        shared.main_cam.fps = mfps;
        shared.main_cam.frame_count = mcnt;
        shared.main_cam.last_error = merr;
      }

      std::vector<bool> aux_updated(n_aux, false);
      bool any_aux_new = false;
      for (size_t i = 0; i < n_aux; ++i) {
        double d_ms = 0.0, cfps = 0.0;
        uint64_t fcnt = 0;
        std::string cerr;
        cv::Mat new_img;
        std::chrono::steady_clock::time_point cts{};
        aux_updated[i] = cameras[i]->snapshot_latest(
          aux_last_seqs[i], new_img, cts, d_ms, cfps, fcnt, cerr);
        if (aux_updated[i]) {
          aux_last_raws[i] = std::move(new_img);
          aux_cap_ts[i] = cts;
          any_aux_new = true;
        }
        std::lock_guard<std::mutex> lk(shared.mutex);
        shared.cams[i].decode_ms = d_ms;
        shared.cams[i].fps = cfps;
        shared.cams[i].frame_count = fcnt;
        shared.cams[i].last_error = cerr;
      }

      if (!main_updated && !any_aux_new && !apply_main_det && !apply_omni_det && !want_snapshot) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        continue;
      }

      const auto t_cycle0 = std::chrono::steady_clock::now();
      double cycle_det_ms = 0.0;

      Telemetry tel_next;
      {
        std::lock_guard<std::mutex> lk(shared.mutex);
        tel_next.last_snapshot = shared.telemetry.last_snapshot;
      }

      cv::Mat output_view;
      auto t_render0 = t_cycle0;

      if (p.selected_cam == "all") {
        // Detect main camera if updated or main_rm_detector params changed.
        if (!main_last_raw.empty() && (main_updated || apply_main_det)) {
          const auto td0 = std::chrono::steady_clock::now();
          const auto armors = main_detector.detect(main_last_raw);
          const auto td1 = std::chrono::steady_clock::now();
          const double dms = std::chrono::duration<double, std::milli>(td1 - td0).count();
          const double e2e = std::chrono::duration<double, std::milli>(td1 - main_cap_ts).count();
          cycle_det_ms += dms;

          MainCamState mc_snap;
          {
            std::lock_guard<std::mutex> lk(shared.mutex);
            shared.main_cam.det_ms = dms;
            shared.main_cam.e2e_ms = e2e;
            shared.main_cam.armors_count = armors.size();
            shared.main_cam.recognized = summarize_armors(armors);
            mc_snap = shared.main_cam;
          }
          std::ostringstream hb;
          hb << std::fixed << std::setprecision(1)
             << "MAIN " << mc_snap.fps << "fps exp=" << mc_snap.exposure_ms
             << "ms det=" << dms << "ms A=" << armors.size();
          main_cached_tile = render_5cam_tile(main_last_raw, main_detector, hb.str());
        }

        // Detect each updated auxiliary camera (or all if omni_rm_detector params changed).
        for (size_t i = 0; i < n_aux; ++i) {
          if (aux_last_raws[i].empty() || (!aux_updated[i] && !apply_omni_det)) continue;
          const auto td0 = std::chrono::steady_clock::now();
          const auto armors = omni_detector.detect(aux_last_raws[i]);
          const auto td1 = std::chrono::steady_clock::now();
          const double dms = std::chrono::duration<double, std::milli>(td1 - td0).count();
          const double e2e = std::chrono::duration<double, std::milli>(td1 - aux_cap_ts[i]).count();
          cycle_det_ms += dms;

          CamParamTarget cam_snap;
          {
            std::lock_guard<std::mutex> lk(shared.mutex);
            shared.cams[i].det_ms = dms;
            shared.cams[i].e2e_ms = e2e;
            shared.cams[i].armors_count = armors.size();
            shared.cams[i].recognized = summarize_armors(armors);
            cam_snap = shared.cams[i];
          }
          std::ostringstream hb;
          hb << std::fixed << std::setprecision(1)
             << "#" << (i + 1) << " " << cam_snap.role << " " << cam_snap.fps
             << "fps det=" << dms << "ms A=" << armors.size();
          aux_cached_tiles[i] = render_5cam_tile(aux_last_raws[i], omni_detector, hb.str());
        }

        t_render0 = std::chrono::steady_clock::now();
        MainCamState mc_snap;
        std::vector<CamParamTarget> cams_snap;
        {
          std::lock_guard<std::mutex> lk(shared.mutex);
          mc_snap = shared.main_cam;
          cams_snap = shared.cams;
        }
        double sum_5det = mc_snap.det_ms;
        for (const auto & c : cams_snap) sum_5det += c.det_ms;
        tel_next.total_5cam_det_ms = sum_5det;
        tel_next.cycle_det_ms = cycle_det_ms;
        tel_next.ui_fps = ui_fps;
        tel_next.render_encode_ms = shared.telemetry.render_encode_ms;

        cv::Mat sum_tile = render_5cam_summary_tile(p, mc_snap, cams_snap, tel_next);
        if (n_aux >= 4) {
          cv::Mat row0, row1;
          cv::hconcat(std::vector<cv::Mat>{main_cached_tile, aux_cached_tiles[0], aux_cached_tiles[1]}, row0);
          cv::hconcat(std::vector<cv::Mat>{sum_tile, aux_cached_tiles[3], aux_cached_tiles[2]}, row1);
          cv::vconcat(row0, row1, output_view);
        } else {
          std::vector<cv::Mat> row = {main_cached_tile};
          row.insert(row.end(), aux_cached_tiles.begin(), aux_cached_tiles.end());
          row.push_back(sum_tile);
          cv::hconcat(row, output_view);
        }
      } else {
        const bool is_main = (p.selected_cam == "main");
        const size_t idx = is_main ? 0 : static_cast<size_t>(selected_cam_index(p.selected_cam, n_aux));
        const cv::Mat & raw = is_main ? main_last_raw : aux_last_raws[idx];
        const auto cap_ts = is_main ? main_cap_ts : aux_cap_ts[idx];
        rm_detector::Detector & active_detector = is_main ? main_detector : omni_detector;
        const DetectorTuneParams & active_det_params = is_main ? p.main_det : p.omni_det;

        if (!raw.empty()) {
          const auto td0 = std::chrono::steady_clock::now();
          const auto armors = active_detector.detect(raw);
          const auto td1 = std::chrono::steady_clock::now();
          const double det_ms = std::chrono::duration<double, std::milli>(td1 - td0).count();
          const double e2e_ms = std::chrono::duration<double, std::milli>(td1 - cap_ts).count();
          cycle_det_ms = det_ms;

          std::vector<rm_detector::Armor> cand_armors =
            active_detector.matchLights(active_detector.lights());
          if (!cand_armors.empty() && active_detector.classifier) {
            active_detector.classifier->extractNumbers(raw, cand_armors);
          }
          t_render0 = std::chrono::steady_clock::now();

          std::array<int, 64> hist_bins{};
          double mean_luma = 0.0, p95_luma = 0.0, overexposed_pct = 0.0;
          compute_luma_stats(raw, hist_bins, mean_luma, p95_luma, overexposed_pct);

          std::string title_info, line0, rec = summarize_armors(armors);
          double single_fps = 0.0;
          double sum_5det = 0.0;
          {
            std::lock_guard<std::mutex> lk(shared.mutex);
            if (is_main) {
              shared.main_cam.det_ms = det_ms;
              shared.main_cam.e2e_ms = e2e_ms;
              shared.main_cam.armors_count = armors.size();
              shared.main_cam.recognized = rec;
              single_fps = shared.main_cam.fps;
              title_info = "MAIN " + shared.main_cam.serial;
              std::ostringstream l0;
              l0 << std::fixed << std::setprecision(2)
                 << "mv_exp=" << shared.main_cam.exposure_ms << "ms  mv_gam=" << shared.main_cam.gamma;
              line0 = l0.str();
            } else {
              shared.cams[idx].det_ms = det_ms;
              shared.cams[idx].e2e_ms = e2e_ms;
              shared.cams[idx].armors_count = armors.size();
              shared.cams[idx].recognized = rec;
              single_fps = shared.cams[idx].fps;
              title_info = shared.cams[idx].role + "(" + shared.cams[idx].usb_port + ")";
              std::ostringstream l0;
              l0 << "ae=" << (shared.cams[idx].ae_manual ? "manual" : "auto")
                 << "  exp=" << shared.cams[idx].exposure
                 << "  gam=" << shared.cams[idx].gamma
                 << "  gain=" << shared.cams[idx].gain;
              line0 = l0.str();
            }
            sum_5det = shared.main_cam.det_ms;
            for (const auto & c : shared.cams) sum_5det += c.det_ms;
          }

          double white_pct = 0.0;
          size_t contours_count = 0;
          cv::Mat s1 = render_stage1_raw(raw, hist_bins, title_info, mean_luma, p95_luma, overexposed_pct);
          cv::Mat s2 = render_stage2_binary(
            active_detector.binary(), active_detector.binary_thres, white_pct);
          cv::Mat s3 = render_stage3_lights(
            raw, active_detector.binary(), active_detector, contours_count);
          const int num_bin_thres = active_detector.classifier
            ? active_detector.classifier->binary_thres
            : active_det_params.number_binary_thres;
          cv::Mat s4 = render_stage4_numbers(raw.size(), num_bin_thres, cand_armors, armors);
          cv::Mat s5 = render_stage5_final(raw, active_detector, title_info, single_fps, det_ms);
          cv::Mat s6 = render_single_summary(
            raw.size(), p, is_main, title_info, line0, cand_armors.size(), armors);

          if (p.view_mode == "raw") output_view = s1;
          else if (p.view_mode == "binary") output_view = s2;
          else if (p.view_mode == "lights") output_view = s3;
          else if (p.view_mode == "numbers") output_view = s4;
          else if (p.view_mode == "final") output_view = s5;
          else output_view = compose_grid6(s1, s2, s3, s4, s5, s6);

          if (want_snapshot) {
            namespace fs = std::filesystem;
            fs::create_directories(save_dir);
            const fs::path out_dir(save_dir);
            cv::Mat grid = (p.view_mode == "grid") ? output_view : compose_grid6(s1, s2, s3, s4, s5, s6);
            cv::imwrite((out_dir / "stage1_raw.png").string(), s1);
            cv::imwrite((out_dir / "stage2_binary.png").string(), s2);
            cv::imwrite((out_dir / "stage3_lights.png").string(), s3);
            cv::imwrite((out_dir / "stage4_numbers.png").string(), s4);
            cv::imwrite((out_dir / "stage5_final.png").string(), s5);
            cv::imwrite((out_dir / "stage_grid.png").string(), grid);
            tel_next.last_snapshot = (out_dir / "stage_grid.png").string();
          }

          tel_next.total_5cam_det_ms = sum_5det;
          tel_next.cycle_det_ms = cycle_det_ms;
          tel_next.det_ms = det_ms;
          tel_next.mean_luma = mean_luma;
          tel_next.p95_luma = p95_luma;
          tel_next.overexposed_pct = overexposed_pct;
          tel_next.binary_white_pct = white_pct;
          tel_next.width = raw.cols;
          tel_next.height = raw.rows;
          tel_next.contours_count = contours_count;
          tel_next.lights_count = active_detector.lights().size();
          tel_next.candidates_count = cand_armors.size();
          tel_next.armors_count = armors.size();
          tel_next.recognized_summary = rec;
        }
      }

      if (server && !output_view.empty()) {
        std::vector<unsigned char> jpeg_buf;
        if (cv::imencode(".jpg", output_view, jpeg_buf, encode_params)) {
          hub.publish(std::move(jpeg_buf));
        }
      }

      if (display && !output_view.empty()) {
        cv::imshow("omni_camera_detector_debug", output_view);
        if (cv::waitKey(1) == 'q') g_stop = 1;
      }

      const auto t_end = std::chrono::steady_clock::now();
      const double render_enc_ms =
        std::chrono::duration<double, std::milli>(t_end - t_render0).count();
      const double cycle_ms =
        std::chrono::duration<double, std::milli>(t_end - t_cycle0).count();

      ++ui_win_frames;
      const double win_sec = std::chrono::duration<double>(t_end - last_fps_ts).count();
      if (win_sec >= 0.5) {
        ui_fps = static_cast<double>(ui_win_frames) / win_sec;
        ui_win_frames = 0;
        last_fps_ts = t_end;
      }

      tel_next.ui_fps = ui_fps;
      tel_next.render_encode_ms = render_enc_ms;
      tel_next.cycle_ms = cycle_ms;
      tel_next.last_error = cycle_error;

      {
        std::lock_guard<std::mutex> lk(shared.mutex);
        shared.telemetry = std::move(tel_next);
      }
    }

    if (server) server->stop();
    if (mv_cam) mv_cam->stop();
    for (auto & cam : cameras) cam->request_stop();
    for (auto & cam : cameras) cam->stop_producer();
    for (auto & cam : cameras) cam->finish_stop();
    tools::logger()->info("[omni_camera_detector_debug] Exited cleanly.");
  } catch (const std::exception & e) {
    std::cerr << "[omni_camera_detector_debug] Fatal: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
