#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <yaml-cpp/yaml.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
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
#include "GxIAPI.h"
#include "io/camera.hpp"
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
  "{help h usage ? |                              | Print help message }"
  "{config         | configs/rk3588_sentry.yaml   | Config YAML with camera & rm_detector params }"
  "{serial         |                              | Optional camera serial override }"
  "{http-host      | 0.0.0.0                      | HTTP bind address }"
  "{http-port      | 8080                         | HTTP port (0 disables HTTP server) }"
  "{jpeg-quality   | 80                           | MJPEG quality 10..100 }"
  "{save-dir       | /tmp/rm_detector_debug_snapshots | Snapshot output directory }"
  "{d display      |                              | Show local OpenCV HighGUI window }";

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
    const std::string serial =
      !serial_override.empty() ? serial_override : cfg["serial"].as<std::string>("");
    const double exposure_ms = cfg["exposure_ms"].as<double>();
    const double gamma = cfg["gamma"].as<double>();
    const int speed = cfg["frame_speed"].as<int>();
    timeout_ms_ = cfg["grab_timeout_ms"].as<int>();

    if (
      serial.empty() || !std::isfinite(exposure_ms) || exposure_ms <= 0.0 ||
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
      if (serial == devices[static_cast<size_t>(i)].acSn) {
        if (selected != nullptr) {
          throw std::runtime_error("Duplicate MindVision serial: " + serial);
        }
        selected = &devices[static_cast<size_t>(i)];
      }
    }
    if (selected == nullptr) {
      throw std::runtime_error("MindVision serial not found: " + serial);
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
        "[debug_mv] Opened serial={} res={}x{} exposure_ms={:.3f} gamma={:.2f} speed={}",
        serial, resolution.iWidth, resolution.iHeight, effective_exposure_ms_, effective_gamma_,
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
    if (handle_ != -1) {
      const auto st = CameraUnInit(handle_);
      tools::logger()->info("[debug_mv] CameraUnInit status={}", st);
      handle_ = -1;
    }
  }

  DebugMindVisionCamera(const DebugMindVisionCamera &) = delete;
  DebugMindVisionCamera & operator=(const DebugMindVisionCamera &) = delete;

  double set_exposure_ms(double exposure_ms)
  {
    mv_checked(CameraSetExposureTime(handle_, exposure_ms * 1000.0), "CameraSetExposureTime");
    double effective_us = 0.0;
    mv_checked(CameraGetExposureTime(handle_, &effective_us), "CameraGetExposureTime");
    effective_exposure_ms_ = effective_us / 1000.0;
    return effective_exposure_ms_;
  }

  double set_gamma(double gamma)
  {
    const int gamma_int = static_cast<int>(std::lround(gamma * 100.0));
    mv_checked(CameraSetGamma(handle_, gamma_int), "CameraSetGamma");
    effective_gamma_ = static_cast<double>(gamma_int) / 100.0;
    return effective_gamma_;
  }

  double effective_exposure_ms() const { return effective_exposure_ms_; }
  double effective_gamma() const { return effective_gamma_; }

  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
  {
    tSdkFrameHead head{};
    BYTE * raw = nullptr;
    mv_checked(CameraGetImageBuffer(handle_, &head, &raw, timeout_ms_), "CameraGetImageBuffer");
    const auto ts = std::chrono::steady_clock::now();

    cv::Mat result;
    CameraSdkStatus processing = CAMERA_STATUS_FAILED;
    try {
      if (
        raw == nullptr || head.iWidth <= 0 || head.iHeight <= 0 || head.iWidth > max_width_ ||
        head.iHeight > max_height_) {
        throw std::runtime_error("MindVision SDK returned invalid frame dimensions");
      }
      result.create(head.iHeight, head.iWidth, CV_8UC3);
      processing = CameraImageProcess(handle_, raw, result.data, &head);
    } catch (...) {
      CameraReleaseImageBuffer(handle_, raw);
      throw;
    }
    const auto release_st = CameraReleaseImageBuffer(handle_, raw);
    mv_checked(processing, "CameraImageProcess");
    mv_checked(release_st, "CameraReleaseImageBuffer");
    if (
      head.uiMediaType != CAMERA_MEDIA_TYPE_BGR8 || head.iWidth != result.cols ||
      head.iHeight != result.rows) {
      throw std::runtime_error("MindVision SDK unexpected processed BGR8 layout");
    }
    img = std::move(result);
    timestamp = ts;
  }

private:
  CameraHandle handle_ = -1;
  int timeout_ms_ = 100;
  int max_width_ = 0;
  int max_height_ = 0;
  double effective_exposure_ms_ = 0.0;
  double effective_gamma_ = 1.0;
};

void gx_checked(GX_STATUS status, const char * op)
{
  if (status != GX_STATUS_SUCCESS) {
    throw std::runtime_error(
      std::string("Daheng Galaxy SDK: ") + op + " status=" + std::to_string(status));
  }
}

class DebugDahengCamera
{
public:
  DebugDahengCamera(const YAML::Node & cfg, const std::string & serial_override)
  {
    const std::string serial =
      !serial_override.empty() ? serial_override : cfg["serial"].as<std::string>("");
    const double exposure_ms = cfg["exposure_ms"].as<double>();
    const double gain = cfg["gain"] ? cfg["gain"].as<double>() : 10.0;
    timeout_ms_ = cfg["grab_timeout_ms"] ? cfg["grab_timeout_ms"].as<int>() : 200;

    if (
      serial.empty() || !std::isfinite(exposure_ms) || exposure_ms <= 0.0 ||
      !std::isfinite(gain) || gain < 0.0 || timeout_ms_ <= 0) {
      throw std::invalid_argument("Invalid Daheng camera parameters in YAML");
    }

    gx_checked(GXInitLib(), "GXInitLib");
    lib_init_ = true;
    try {
      uint32_t dev_num = 0;
      gx_checked(GXUpdateDeviceList(&dev_num, 1000), "GXUpdateDeviceList");
      if (dev_num == 0) {
        throw std::runtime_error("Daheng Galaxy: no camera detected");
      }
      GX_OPEN_PARAM open_param{};
      std::string sn_copy = serial;
      open_param.pszContent = sn_copy.data();
      open_param.openMode = GX_OPEN_SN;
      open_param.accessMode = GX_ACCESS_EXCLUSIVE;
      gx_checked(GXOpenDevice(&open_param, &handle_), "GXOpenDevice(SN)");

      gx_checked(GXSetEnum(handle_, GX_ENUM_TRIGGER_MODE, GX_TRIGGER_MODE_OFF), "SetTriggerMode");
      gx_checked(GXSetEnum(handle_, GX_ENUM_EXPOSURE_AUTO, GX_EXPOSURE_AUTO_OFF), "SetExposureAuto");
      gx_checked(
        GXSetFloat(handle_, GX_FLOAT_EXPOSURE_TIME, exposure_ms * 1000.0), "SetExposureTime");
      gx_checked(GXSetEnum(handle_, GX_ENUM_GAIN_AUTO, GX_GAIN_AUTO_OFF), "SetGainAuto");
      gx_checked(GXSetFloat(handle_, GX_FLOAT_GAIN, gain), "SetGain");

      bool has_wb = false;
      if (
        GXIsImplemented(handle_, GX_ENUM_BALANCE_WHITE_AUTO, &has_wb) == GX_STATUS_SUCCESS &&
        has_wb) {
        (void)GXSetEnum(handle_, GX_ENUM_BALANCE_WHITE_AUTO, GX_BALANCE_WHITE_AUTO_CONTINUOUS);
      }

      gx_checked(GXGetEnum(handle_, GX_ENUM_PIXEL_FORMAT, &pixel_format_), "GetPixelFormat");
      int64_t payload = 0;
      gx_checked(GXGetInt(handle_, GX_INT_PAYLOAD_SIZE, &payload), "GetPayloadSize");
      raw_buf_.resize(static_cast<size_t>(payload));
      frame_data_.pImgBuf = raw_buf_.data();

      gx_checked(GXSendCommand(handle_, GX_COMMAND_ACQUISITION_START), "AcquisitionStart");
      streaming_ = true;

      double eff_us = exposure_ms * 1000.0;
      double eff_gain = gain;
      (void)GXGetFloat(handle_, GX_FLOAT_EXPOSURE_TIME, &eff_us);
      (void)GXGetFloat(handle_, GX_FLOAT_GAIN, &eff_gain);
      effective_exposure_ms_ = eff_us / 1000.0;
      effective_gain_ = eff_gain;

      tools::logger()->info(
        "[debug_daheng] Opened serial={} exposure_ms={:.3f} gain={:.2f} timeout_ms={}",
        serial, effective_exposure_ms_, effective_gain_, timeout_ms_);
    } catch (...) {
      cleanup();
      throw;
    }
  }

  ~DebugDahengCamera() { cleanup(); }

  double set_exposure_ms(double exposure_ms)
  {
    gx_checked(
      GXSetFloat(handle_, GX_FLOAT_EXPOSURE_TIME, exposure_ms * 1000.0), "SetExposureTime");
    double eff_us = exposure_ms * 1000.0;
    (void)GXGetFloat(handle_, GX_FLOAT_EXPOSURE_TIME, &eff_us);
    effective_exposure_ms_ = eff_us / 1000.0;
    return effective_exposure_ms_;
  }

  double set_gain(double gain)
  {
    gx_checked(GXSetFloat(handle_, GX_FLOAT_GAIN, gain), "SetGain");
    double eff_gain = gain;
    (void)GXGetFloat(handle_, GX_FLOAT_GAIN, &eff_gain);
    effective_gain_ = eff_gain;
    return effective_gain_;
  }

  double effective_exposure_ms() const { return effective_exposure_ms_; }
  double effective_gain() const { return effective_gain_; }

  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
  {
    gx_checked(GXGetImage(handle_, &frame_data_, timeout_ms_), "GXGetImage");
    timestamp = std::chrono::steady_clock::now();
    if (frame_data_.nStatus != GX_FRAME_STATUS_SUCCESS) {
      throw std::runtime_error(
        "Daheng Galaxy: incomplete frame status=" + std::to_string(frame_data_.nStatus));
    }
    const int w = frame_data_.nWidth;
    const int h = frame_data_.nHeight;
    const int64_t fmt = (frame_data_.nPixelFormat != 0) ? frame_data_.nPixelFormat : pixel_format_;
    cv::Mat bgr;
    switch (fmt) {
      case GX_PIXEL_FORMAT_BAYER_GR8:
        cv::cvtColor(cv::Mat(h, w, CV_8UC1, frame_data_.pImgBuf), bgr, cv::COLOR_BayerGR2RGB);
        break;
      case GX_PIXEL_FORMAT_BAYER_RG8:
        cv::cvtColor(cv::Mat(h, w, CV_8UC1, frame_data_.pImgBuf), bgr, cv::COLOR_BayerRG2RGB);
        break;
      case GX_PIXEL_FORMAT_BAYER_GB8:
        cv::cvtColor(cv::Mat(h, w, CV_8UC1, frame_data_.pImgBuf), bgr, cv::COLOR_BayerGB2RGB);
        break;
      case GX_PIXEL_FORMAT_BAYER_BG8:
        cv::cvtColor(cv::Mat(h, w, CV_8UC1, frame_data_.pImgBuf), bgr, cv::COLOR_BayerBG2RGB);
        break;
      case GX_PIXEL_FORMAT_MONO8:
        cv::cvtColor(cv::Mat(h, w, CV_8UC1, frame_data_.pImgBuf), bgr, cv::COLOR_GRAY2BGR);
        break;
      case GX_PIXEL_FORMAT_RGB8:
        cv::cvtColor(cv::Mat(h, w, CV_8UC3, frame_data_.pImgBuf), bgr, cv::COLOR_RGB2BGR);
        break;
      case GX_PIXEL_FORMAT_BGR8:
        cv::Mat(h, w, CV_8UC3, frame_data_.pImgBuf).copyTo(bgr);
        break;
      default:
        throw std::runtime_error("Daheng Galaxy: unsupported pixel_format=" + std::to_string(fmt));
    }
    img = std::move(bgr);
  }

private:
  void cleanup() noexcept
  {
    if (handle_ != nullptr) {
      if (streaming_) {
        (void)GXSendCommand(handle_, GX_COMMAND_ACQUISITION_STOP);
        streaming_ = false;
      }
      (void)GXCloseDevice(handle_);
      handle_ = nullptr;
    }
    if (lib_init_) {
      (void)GXCloseLib();
      lib_init_ = false;
    }
  }

  bool lib_init_ = false;
  bool streaming_ = false;
  GX_DEV_HANDLE handle_ = nullptr;
  int timeout_ms_ = 200;
  int64_t pixel_format_ = 0;
  double effective_exposure_ms_ = 0.0;
  double effective_gain_ = 0.0;
  std::vector<uint8_t> raw_buf_;
  GX_FRAME_DATA frame_data_{};
};

struct DebugParams
{
  double exposure_ms = 2.0;
  double gamma = 0.5;
  double gain = 10.0;
  bool camera_dirty = false;

  int detect_color = rm_detector::BLUE;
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

  double classifier_threshold = 0.8;
  int number_binary_thres = 0;  // 0: Otsu; 1..254: manual threshold
  bool detector_dirty = false;

  std::string view_mode = "grid";  // grid | raw | binary | lights | numbers | final
  bool snapshot_requested = false;
};

struct Telemetry
{
  std::string camera_name = "mindvision";
  bool can_tune_camera = false;
  double effective_exposure_ms = 0.0;
  double effective_gamma = 0.5;
  double effective_gain = 10.0;
  double fps = 0.0;
  double read_ms = 0.0;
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
  uint64_t frame_count = 0;
  std::string recognized_summary = "none";
  std::string last_snapshot;
  std::string last_error;
};

struct SharedState
{
  std::mutex mutex;
  DebugParams params;
  DebugParams initial_params;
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
    if (g_stop != 0) {
      return false;
    }
    if (seq_ == last_seq || latest_jpeg_.empty()) {
      return true;
    }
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
    if (c == '"') {
      out += "\\\"";
    } else if (c == '\\') {
      out += "\\\\";
    } else if (c == '\n') {
      out += "\\n";
    } else if (c == '\r') {
      out += "\\r";
    } else if (c < 0x20) {
      out += ' ';
    } else {
      out += static_cast<char>(c);
    }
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
    if (amp == std::string::npos) {
      break;
    }
    pos = amp + 1;
  }
  return kv;
}

bool parse_double_strict(const std::string & s, double & out)
{
  try {
    size_t idx = 0;
    const double v = std::stod(s, &idx);
    if (idx != s.size() || !std::isfinite(v)) {
      return false;
    }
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
    if (idx != s.size()) {
      return false;
    }
    out = v;
    return true;
  } catch (...) {
    return false;
  }
}

std::string build_state_json(SharedState & shared)
{
  DebugParams p;
  Telemetry t;
  {
    std::lock_guard<std::mutex> lk(shared.mutex);
    p = shared.params;
    t = shared.telemetry;
  }
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << "{"
      << "\"ok\":true,"
      << "\"camera_name\":\"" << json_escape(t.camera_name) << "\","
      << "\"can_tune_camera\":" << (t.can_tune_camera ? "true" : "false") << ","
      << "\"exposure_ms\":" << p.exposure_ms << ","
      << "\"effective_exposure_ms\":" << t.effective_exposure_ms << ","
      << "\"gamma\":" << p.gamma << ","
      << "\"effective_gamma\":" << t.effective_gamma << ","
      << "\"gain\":" << p.gain << ","
      << "\"effective_gain\":" << t.effective_gain << ","
      << "\"detect_color\":\"" << (p.detect_color == rm_detector::RED ? "red" : "blue") << "\","
      << "\"binary_thres\":" << p.binary_thres << ","
      << "\"light_min_ratio\":" << p.light_min_ratio << ","
      << "\"light_max_ratio\":" << p.light_max_ratio << ","
      << "\"light_max_angle\":" << p.light_max_angle << ","
      << "\"armor_min_light_ratio\":" << p.armor_min_light_ratio << ","
      << "\"armor_min_small_center_distance\":" << p.armor_min_small_center_distance << ","
      << "\"armor_max_small_center_distance\":" << p.armor_max_small_center_distance << ","
      << "\"armor_min_large_center_distance\":" << p.armor_min_large_center_distance << ","
      << "\"armor_max_large_center_distance\":" << p.armor_max_large_center_distance << ","
      << "\"armor_max_angle\":" << p.armor_max_angle << ","
      << "\"classifier_threshold\":" << p.classifier_threshold << ","
      << "\"number_binary_thres\":" << p.number_binary_thres << ","
      << "\"view_mode\":\"" << json_escape(p.view_mode) << "\","
      << "\"fps\":" << t.fps << ","
      << "\"read_ms\":" << t.read_ms << ","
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
      << "\"frame_count\":" << t.frame_count << ","
      << "\"recognized_summary\":\"" << json_escape(t.recognized_summary) << "\","
      << "\"last_snapshot\":\"" << json_escape(t.last_snapshot) << "\","
      << "\"last_error\":\"" << json_escape(t.last_error) << "\""
      << "}";
  return oss.str();
}

std::string build_export_yaml(SharedState & shared)
{
  DebugParams p;
  std::string cam_name;
  {
    std::lock_guard<std::mutex> lk(shared.mutex);
    p = shared.params;
    cam_name = shared.telemetry.camera_name;
  }
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3);
  oss << "enemy_color: \"" << (p.detect_color == rm_detector::RED ? "red" : "blue") << "\"\n"
      << "exposure_ms: " << p.exposure_ms << "\n";
  if (cam_name == "daheng") {
    oss << "gain: " << p.gain << "\n\n";
  } else {
    oss << "gamma: " << p.gamma << "\n\n";
  }
  oss << "main_rm_detector:\n"
      << "  binary_thres: " << p.binary_thres << "\n"
      << "  light:\n"
      << "    min_ratio: " << p.light_min_ratio << "\n"
      << "    max_ratio: " << p.light_max_ratio << "\n"
      << "    max_angle: " << p.light_max_angle << "\n"
      << "  armor:\n"
      << "    min_light_ratio: " << p.armor_min_light_ratio << "\n"
      << "    min_small_center_distance: " << p.armor_min_small_center_distance << "\n"
      << "    max_small_center_distance: " << p.armor_max_small_center_distance << "\n"
      << "    min_large_center_distance: " << p.armor_min_large_center_distance << "\n"
      << "    max_large_center_distance: " << p.armor_max_large_center_distance << "\n"
      << "    max_angle: " << p.armor_max_angle << "\n"
      << "  classifier_threshold: " << p.classifier_threshold << "\n"
      << "  number_binary_thres: " << p.number_binary_thres << "\n";
  return oss.str();
}

const char * kIndexHtml = R"HTML(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>RM Main Camera + rm_detector 可视化调参</title>
<style>
  :root {
    --bg: #0f1419;
    --panel: #171f27;
    --border: #2a3644;
    --text: #e6edf3;
    --muted: #8b9bb0;
    --accent: #38bdf8;
    --ok: #22c55e;
    --warn: #f59e0b;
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
  .stats { display: flex; flex-wrap: wrap; gap: 10px; font-size: 12px; color: var(--muted); }
  .stat-pill {
    background: #10171f;
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 4px 8px;
    color: var(--text);
  }
  .main {
    display: grid;
    grid-template-columns: minmax(0, 1fr) 360px;
    gap: 12px;
    padding: 12px;
    flex: 1;
  }
  @media (max-width: 1080px) {
    .main { grid-template-columns: 1fr; }
  }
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
    margin-bottom: 10px;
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
    max-height: 82vh;
    object-fit: contain;
    display: block;
    margin: 0 auto;
  }
  .ctrl-card {
    overflow-y: auto;
    max-height: calc(100vh - 80px);
  }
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
    height: 190px;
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
  <h1>主工业相机 + rm_detector 可视化调参台</h1>
  <div class="stats" id="stats">连接中...</div>
</header>
<div class="main">
  <div class="video-card">
    <div class="toolbar">
      <span style="font-size:12px;color:var(--muted)">视图模式:</span>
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
      <h3 id="camTitle">工业相机</h3>
      <div class="row">
        <label><span>曝光 exposure_ms</span><span id="effExp">-</span></label>
        <input id="exposure_ms_r" type="range" min="0.1" max="50.0" step="0.1" />
        <input id="exposure_ms" type="number" min="0.1" max="500.0" step="0.1" />
      </div>
      <div class="row" id="gainRow">
        <label><span>增益 gain (dB)</span><span id="effGain">-</span></label>
        <input id="gain_r" type="range" min="0.0" max="24.0" step="0.5" />
        <input id="gain" type="number" min="0.0" max="24.0" step="0.1" />
      </div>
      <div class="row" id="gammaRow">
        <label><span>Gamma (gamma)</span><span id="effGamma">-</span></label>
        <input id="gamma_r" type="range" min="0.1" max="3.0" step="0.05" />
        <input id="gamma" type="number" min="0.1" max="5.0" step="0.05" />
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
const numericFields = [
  "exposure_ms", "gain", "gamma", "binary_thres",
  "light_min_ratio", "light_max_ratio", "light_max_angle",
  "armor_min_light_ratio", "armor_min_small_center_distance",
  "armor_max_small_center_distance", "armor_min_large_center_distance",
  "armor_max_large_center_distance", "armor_max_angle",
  "number_binary_thres", "classifier_threshold"
];
let initialized = false;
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
      setStatus("已应用参数 (exposure=" + data.effective_exposure_ms.toFixed(2) + " ms, thres=" + data.binary_thres + ")", false);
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
    if (timer) {
      clearTimeout(timer);
      timer = null;
    }
    n.value = r.value;
    const obj = {};
    obj[f] = r.value;
    await postParams(obj);
    if (editingField === f) editingField = null;
  });
  n.addEventListener("focus", () => { editingField = f; });
  n.addEventListener("blur", () => { editingField = null; });
  n.addEventListener("change", async () => {
    if (timer) {
      clearTimeout(timer);
      timer = null;
    }
    r.value = n.value;
    const obj = {};
    obj[f] = n.value;
    await postParams(obj);
  });
}

document.getElementById("detect_color").addEventListener("change", (e) => {
  postParams({detect_color: e.target.value});
});

function setView(mode) {
  postParams({view_mode: mode});
}

async function takeSnapshot() {
  const res = await fetch("/snapshot", {method: "POST"});
  const data = await res.json();
  if (data.ok) {
    setStatus("已请求保存4阶段快照...", false);
  }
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
  if (timer) {
    clearTimeout(timer);
    timer = null;
  }
  editingField = null;
  try {
    const res = await fetch("/reset", {method: "POST"});
    const data = await res.json();
    if (!data.ok) {
      setStatus("重置失败: " + (data.error || "unknown"), true);
    } else {
      applyState(data, false);
      setStatus("已重置为初始配置参数", false);
    }
  } catch (err) {
    setStatus("重置请求失败: " + (err && err.message ? err.message : String(err)), true);
  }
}

function applyState(s, fromPost) {
  const stats = document.getElementById("stats");
  stats.innerHTML =
    `<span class="stat-pill">${s.width}x${s.height}</span>` +
    `<span class="stat-pill">FPS: ${s.fps.toFixed(1)}</span>` +
    `<span class="stat-pill">read: ${s.read_ms.toFixed(2)} ms</span>` +
    `<span class="stat-pill">det: ${s.det_ms.toFixed(2)} ms</span>` +
    `<span class="stat-pill">亮度均值/P95: ${s.mean_luma.toFixed(1)} / ${s.p95_luma.toFixed(0)}</span>` +
    `<span class="stat-pill">过爆(&ge;250): ${s.overexposed_pct.toFixed(2)}%</span>` +
    `<span class="stat-pill">二值白点: ${s.binary_white_pct.toFixed(2)}%</span>` +
    `<span class="stat-pill">轮廓:${s.contours_count} 灯条:${s.lights_count} 候选:${s.candidates_count} 识别:${s.armors_count}</span>` +
    `<span class="stat-pill">识别结果: ${s.recognized_summary || "none"}</span>`;

  const isDaheng = (s.camera_name === "daheng");
  const isMv = (s.camera_name === "mindvision");
  document.getElementById("camTitle").textContent = "工业相机 (" + (s.camera_name || "unknown") + ")";
  document.getElementById("effExp").textContent = "实测 " + s.effective_exposure_ms.toFixed(3) + " ms";
  document.getElementById("effGain").textContent = "实测 " + (s.effective_gain || 0).toFixed(2) + " dB";
  document.getElementById("effGamma").textContent = "实测 " + s.effective_gamma.toFixed(2);
  document.getElementById("exposure_ms").disabled = !s.can_tune_camera;
  document.getElementById("exposure_ms_r").disabled = !s.can_tune_camera;
  document.getElementById("gain").disabled = !(s.can_tune_camera && isDaheng);
  document.getElementById("gain_r").disabled = !(s.can_tune_camera && isDaheng);
  document.getElementById("gamma").disabled = !(s.can_tune_camera && isMv);
  document.getElementById("gamma_r").disabled = !(s.can_tune_camera && isMv);
  document.getElementById("gainRow").style.display = isDaheng ? "" : "none";
  document.getElementById("gammaRow").style.display = isDaheng ? "none" : "";

  document.querySelectorAll("button[data-view]").forEach(btn => {
    btn.classList.toggle("active", btn.dataset.view === s.view_mode);
  });

  if (!initialized || !fromPost) {
    document.getElementById("detect_color").value = s.detect_color;
    for (const f of numericFields) {
      if (editingField === f) continue;
      const r = document.getElementById(f + "_r");
      const n = document.getElementById(f);
      r.value = s[f];
      n.value = s[f];
    }
    initialized = true;
  }
  if (s.last_error) {
    setStatus("错误: " + s.last_error, true);
  } else if (s.last_snapshot && !fromPost) {
    // keep status informational
  }
}

async function pollState() {
  try {
    const res = await fetch("/state");
    if (res.ok) {
      const s = await res.json();
      applyState(s, false);
    }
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

  auto reject = [](const std::string & msg) -> std::string {
    return "{\"ok\":false,\"error\":\"" + json_escape(msg) + "\"}";
  };

  if (auto it = kv.find("view_mode"); it != kv.end()) {
    const auto & m = it->second;
    if (
      m != "grid" && m != "raw" && m != "binary" && m != "lights" && m != "numbers" &&
      m != "final") {
      return reject("invalid view_mode");
    }
    next.view_mode = m;
  }

  if (auto it = kv.find("detect_color"); it != kv.end()) {
    if (it->second == "red" || it->second == "0") {
      next.detect_color = rm_detector::RED;
      next.detector_dirty = true;
    } else if (it->second == "blue" || it->second == "1") {
      next.detect_color = rm_detector::BLUE;
      next.detector_dirty = true;
    } else {
      return reject("detect_color must be red or blue");
    }
  }

  auto check_double = [&](const char * key, double min_v, double max_v, double & dst, bool is_cam) -> std::string {
    auto it = kv.find(key);
    if (it == kv.end()) return "";
    double v = 0.0;
    if (!parse_double_strict(it->second, v) || v < min_v || v > max_v) {
      return std::string(key) + " out of range";
    }
    dst = v;
    if (is_cam) next.camera_dirty = true;
    else next.detector_dirty = true;
    return "";
  };

  if (auto it = kv.find("binary_thres"); it != kv.end()) {
    int v = 0;
    if (!parse_int_strict(it->second, v) || v < 1 || v > 254) {
      return reject("binary_thres must be in [1, 254]");
    }
    next.binary_thres = v;
    next.detector_dirty = true;
  }

  if (auto it = kv.find("number_binary_thres"); it != kv.end()) {
    int v = 0;
    if (!parse_int_strict(it->second, v) || v < 0 || v > 254) {
      return reject("number_binary_thres must be in [0, 254]");
    }
    next.number_binary_thres = v;
    next.detector_dirty = true;
  }

  for (const auto & err : {
         check_double("exposure_ms", 0.05, 500.0, next.exposure_ms, true),
         check_double("gain", 0.0, 24.0, next.gain, true),
         check_double("gamma", 0.1, 5.0, next.gamma, true),
         check_double("light_min_ratio", 0.01, 1.0, next.light_min_ratio, false),
         check_double("light_max_ratio", 0.05, 2.0, next.light_max_ratio, false),
         check_double("light_max_angle", 1.0, 89.0, next.light_max_angle, false),
         check_double("armor_min_light_ratio", 0.1, 1.0, next.armor_min_light_ratio, false),
         check_double(
           "armor_min_small_center_distance", 0.1, 5.0, next.armor_min_small_center_distance,
           false),
         check_double(
           "armor_max_small_center_distance", 0.5, 8.0, next.armor_max_small_center_distance,
           false),
         check_double(
           "armor_min_large_center_distance", 0.5, 8.0, next.armor_min_large_center_distance,
           false),
         check_double(
           "armor_max_large_center_distance", 1.0, 12.0, next.armor_max_large_center_distance,
           false),
         check_double("armor_max_angle", 1.0, 89.0, next.armor_max_angle, false),
         check_double("classifier_threshold", 0.01, 1.0, next.classifier_threshold, false),
       }) {
    if (!err.empty()) {
      return reject(err);
    }
  }

  if (next.light_min_ratio >= next.light_max_ratio) {
    return reject("light_min_ratio must be < light_max_ratio");
  }
  if (next.armor_min_small_center_distance >= next.armor_max_small_center_distance) {
    return reject("armor_min_small_center_distance must be < max_small");
  }
  if (next.armor_min_large_center_distance >= next.armor_max_large_center_distance) {
    return reject("armor_min_large_center_distance must be < max_large");
  }

  shared.params = next;
  return "";
}

void handle_client(int client_fd, SharedState & shared, JpegFrameHub & hub)
{
  struct timeval tv{};
  tv.tv_sec = 5;
  tv.tv_usec = 0;
  ::setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  ::setsockopt(client_fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

  std::string req;
  char buf[4096];
  size_t hdr_end = std::string::npos;
  while (req.size() < 65536) {
    const ssize_t n = ::recv(client_fd, buf, sizeof(buf), 0);
    if (n <= 0) {
      ::close(client_fd);
      return;
    }
    req.append(buf, static_cast<size_t>(n));
    hdr_end = req.find("\r\n\r\n");
    if (hdr_end != std::string::npos) {
      break;
    }
  }
  if (hdr_end == std::string::npos) {
    ::close(client_fd);
    return;
  }

  const size_t first_crlf = req.find("\r\n");
  const std::string request_line = req.substr(0, first_crlf);
  std::istringstream rls(request_line);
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
  if (body.size() > content_length) {
    body.resize(content_length);
  }

  if (method == "GET" && (path == "/" || path == "/index.html")) {
    send_http_response(client_fd, "200 OK", "text/html; charset=utf-8", kIndexHtml);
    ::close(client_fd);
    return;
  }

  if (method == "GET" && path == "/state") {
    send_http_response(client_fd, "200 OK", "application/json", build_state_json(shared));
    ::close(client_fd);
    return;
  }

  if (method == "GET" && path == "/export_yaml") {
    send_http_response(
      client_fd, "200 OK", "text/plain; charset=utf-8", build_export_yaml(shared));
    ::close(client_fd);
    return;
  }

  if (method == "POST" && path == "/snapshot") {
    {
      std::lock_guard<std::mutex> lk(shared.mutex);
      shared.params.snapshot_requested = true;
    }
    send_http_response(client_fd, "200 OK", "application/json", "{\"ok\":true}");
    ::close(client_fd);
    return;
  }

  if (method == "POST" && path == "/reset") {
    {
      std::lock_guard<std::mutex> lk(shared.mutex);
      const std::string cur_view = shared.params.view_mode;
      shared.params = shared.initial_params;
      shared.params.view_mode = cur_view;
      shared.params.camera_dirty = true;
      shared.params.detector_dirty = true;
    }
    send_http_response(client_fd, "200 OK", "application/json", build_state_json(shared));
    ::close(client_fd);
    return;
  }

  if (method == "POST" && path == "/params") {
    const auto kv = parse_form_urlencoded(body);
    const std::string err_json = apply_params_update(shared, kv);
    if (!err_json.empty()) {
      send_http_response(client_fd, "400 Bad Request", "application/json", err_json);
    } else {
      send_http_response(client_fd, "200 OK", "application/json", build_state_json(shared));
    }
    ::close(client_fd);
    return;
  }

  if (method == "GET" && path == "/stream") {
    const std::string hdr =
      "HTTP/1.1 200 OK\r\n"
      "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
      "Cache-Control: no-store, no-cache, must-revalidate\r\n"
      "Connection: close\r\n\r\n";
    if (!send_all(client_fd, hdr.data(), hdr.size())) {
      ::close(client_fd);
      return;
    }
    uint64_t seq = 0;
    std::vector<unsigned char> jpeg;
    while (g_stop == 0) {
      if (!hub.wait_next(seq, jpeg)) {
        break;
      }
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
    ::close(client_fd);
    return;
  }

  send_http_response(client_fd, "404 Not Found", "text/plain", "Not Found");
  ::close(client_fd);
}

class HttpServer
{
public:
  HttpServer(
    const std::string & host, int port, SharedState & shared, JpegFrameHub & hub)
  : shared_(shared), hub_(hub)
  {
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) {
      throw std::runtime_error("socket() failed: " + std::string(std::strerror(errno)));
    }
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
      throw std::runtime_error(
        "bind(" + host + ":" + std::to_string(port) + ") failed: " + std::strerror(err));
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
    if (accept_thread_.joinable()) {
      accept_thread_.join();
    }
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
        if (workers_[i].thread.joinable()) {
          workers_[i].thread.join();
        }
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
      const int prc = ::poll(&pfd, 1, 200);
      if (prc <= 0) continue;

      sockaddr_in cli{};
      socklen_t cli_len = sizeof(cli);
      const int cfd = ::accept(listen_fd_, reinterpret_cast<sockaddr *>(&cli), &cli_len);
      if (cfd < 0) continue;

      std::lock_guard<std::mutex> lk(workers_mutex_);
      reap_finished_workers_locked();
      if (workers_.size() >= 32) {
        // Bound active concurrent client threads; finished workers are reaped above.
        ::close(cfd);
        continue;
      }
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
    for (int c = 0; c < gray.cols; ++c) {
      hist[row[c]]++;
    }
  }

  const size_t total = static_cast<size_t>(gray.rows) * static_cast<size_t>(gray.cols);
  double sum = 0.0;
  size_t overexposed = 0;
  size_t cumulative = 0;
  size_t p95_target = static_cast<size_t>(0.95 * static_cast<double>(total));
  bool found_p95 = false;
  p95_luma = 0.0;

  hist_bins.fill(0);
  for (int v = 0; v < 256; ++v) {
    const int cnt = hist[static_cast<size_t>(v)];
    sum += static_cast<double>(v) * static_cast<double>(cnt);
    if (v >= 250) {
      overexposed += static_cast<size_t>(cnt);
    }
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
  const int bar_h = std::min(38, std::max(28, img.rows / 22));
  cv::rectangle(img, cv::Point(0, 0), cv::Point(img.cols, bar_h), cv::Scalar(16, 20, 26), cv::FILLED);
  cv::putText(
    img, text, cv::Point(10, bar_h - 10), cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 2, cv::LINE_AA);
}

cv::Mat render_stage1_raw(
  const cv::Mat & raw, const std::array<int, 64> & hist_bins, double eff_exp_ms, double eff_gamma,
  double mean_luma, double p95_luma, double overexposed_pct)
{
  cv::Mat out = raw.clone();
  const int box_w = std::min(320, out.cols / 3);
  const int box_h = std::min(120, out.rows / 4);
  const int x0 = 12;
  const int y0 = out.rows - box_h - 12;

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
      const cv::Scalar col =
        (i >= 62) ? cv::Scalar(0, 0, 255) : cv::Scalar(220, 200, 100);
      cv::rectangle(
        out, cv::Point(bx, y0 + box_h - 4 - h), cv::Point(bx + bw, y0 + box_h - 4), col,
        cv::FILLED);
    }
    cv::putText(
      out, "Luma Hist [0..255] (Red>=248)", cv::Point(x0 + 6, y0 + 14),
      cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(220, 220, 220), 1, cv::LINE_AA);
  }

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2)
      << "[1.RAW] exp=" << eff_exp_ms << "ms gamma=" << eff_gamma
      << " mean=" << mean_luma << " p95=" << static_cast<int>(p95_luma)
      << " sat=" << overexposed_pct << "%";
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
    for (int k = 0; k < 4; ++k) {
      cv::line(out, pts[k], pts[(k + 1) % 4], box_col, 2);
    }
    const double ratio = (light.length > 1e-6) ? (light.width / light.length) : 0.0;
    std::ostringstream lbl;
    lbl << std::fixed << std::setprecision(2)
        << (light.color == rm_detector::RED ? "R " : "B ")
        << "r=" << ratio << " a=" << light.tilt_angle;
    cv::putText(
      out, lbl.str(), cv::Point(static_cast<int>(light.top.x) + 4, static_cast<int>(light.top.y)),
      cv::FONT_HERSHEY_SIMPLEX, 0.45, box_col, 1, cv::LINE_AA);
  }

  int y = 58;
  const int max_lines = 6;
  int shown = 0;
  for (const auto & dl : detector.debug_lights) {
    if (shown >= max_lines) break;
    std::ostringstream line;
    line << std::fixed << std::setprecision(2)
         << "L x=" << dl.center_x << " r=" << dl.ratio << " a=" << dl.angle
         << (dl.is_light ? " [OK]" : " [REJ]");
    cv::putText(
      out, line.str(), cv::Point(12, y), cv::FONT_HERSHEY_SIMPLEX, 0.48,
      dl.is_light ? cv::Scalar(80, 255, 120) : cv::Scalar(130, 130, 255), 1, cv::LINE_AA);
    y += 20;
    ++shown;
  }

  y += 6;
  shown = 0;
  for (const auto & da : detector.debug_armors) {
    if (shown >= max_lines) break;
    std::ostringstream line;
    line << std::fixed << std::setprecision(2)
         << "A x=" << da.center_x << " lr=" << da.light_ratio
         << " d=" << da.center_distance << " ang=" << da.angle
         << " [" << da.type << "]";
    cv::putText(
      out, line.str(), cv::Point(12, y), cv::FONT_HERSHEY_SIMPLEX, 0.48,
      (da.type != "invalid") ? cv::Scalar(0, 255, 255) : cv::Scalar(160, 160, 220), 1,
      cv::LINE_AA);
    y += 20;
    ++shown;
  }

  std::ostringstream hdr;
  hdr << "[3.LIGHTS+PAIR] contours=" << contours_count
      << " cand=" << detector.debug_lights.size()
      << " ok_lights=" << detector.lights().size()
      << " pairs=" << detector.debug_armors.size();
  draw_banner(out, hdr.str(), cv::Scalar(120, 255, 120));
  return out;
}

const rm_detector::Armor * find_matching_final_armor(
  const rm_detector::Armor & cand, const std::vector<rm_detector::Armor> & final_armors)
{
  for (const auto & fin : final_armors) {
    if (cand.type == fin.type && cv::norm(cand.center - fin.center) < 1.0f) {
      return &fin;
    }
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
      out, "No matched armor candidates", cv::Point(40, out.rows / 2 - 12),
      cv::FONT_HERSHEY_SIMPLEX, 0.9, cv::Scalar(180, 190, 210), 2, cv::LINE_AA);
    cv::putText(
      out, "Check exposure / binary_thres / light & armor params",
      cv::Point(40, out.rows / 2 + 28), cv::FONT_HERSHEY_SIMPLEX, 0.65,
      cv::Scalar(120, 140, 165), 1, cv::LINE_AA);
  } else {
    const int top_pad = 54;
    const int margin = 16;
    const int gap_x = 18;
    const int gap_y = 20;
    const int label_h = 46;
    const int cols = 4;
    const int max_slots = 8;
    const int n_show = std::min<int>(static_cast<int>(cand_armors.size()), max_slots);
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

      const int col = i % cols;
      const int row = i / cols;
      const int x0 = margin + col * (avail_w + gap_x);
      const int y0 = top_pad + row * (tile_h + label_h + gap_y);
      if (x0 + tile_w >= out.cols || y0 + tile_h + label_h >= out.rows) {
        continue;
      }

      if (!cand.number_img.empty()) {
        cv::Mat roi_bgr, scaled;
        cv::cvtColor(cand.number_img, roi_bgr, cv::COLOR_GRAY2BGR);
        cv::resize(roi_bgr, scaled, cv::Size(tile_w, tile_h), 0, 0, cv::INTER_NEAREST);
        scaled.copyTo(out(cv::Rect(x0, y0, tile_w, tile_h)));
      }
      cv::rectangle(out, cv::Rect(x0 - 1, y0 - 1, tile_w + 2, tile_h + 2), border_col, 2);

      std::ostringstream l1;
      l1 << "#" << (i + 1) << " "
         << rm_detector::ARMOR_TYPE_STR[static_cast<int>(cand.type)]
         << " (" << static_cast<int>(cand.center.x) << "," << static_cast<int>(cand.center.y)
         << ")";
      cv::putText(
        out, l1.str(), cv::Point(x0, y0 + tile_h + 18), cv::FONT_HERSHEY_SIMPLEX, 0.48,
        cv::Scalar(220, 225, 235), 1, cv::LINE_AA);

      const std::string l2 =
        passed ? ("PASS: " + fin->classfication_result) : "REJECTED (thres/ignore/type)";
      cv::putText(
        out, l2, cv::Point(x0, y0 + tile_h + 38), cv::FONT_HERSHEY_SIMPLEX, 0.48, border_col, 1,
        cv::LINE_AA);
    }
  }

  std::ostringstream hdr;
  hdr << "[4.NUMBER BINARY "
      << (num_bin_thres > 0 ? ("thres=" + std::to_string(num_bin_thres)) : std::string("Otsu"))
      << " 20x28] candidates=" << cand_armors.size()
      << " passed=" << final_armors.size();
  draw_banner(out, hdr.str(), cv::Scalar(165, 243, 252));
  return out;
}

cv::Mat render_stage5_final(
  const cv::Mat & raw, const rm_detector::Detector & detector, double fps, double read_ms,
  double det_ms)
{
  cv::Mat out = raw.clone();
  detector.drawResults(out);

  for (size_t i = 0; i < detector.armors().size(); ++i) {
    const auto & armor = detector.armors()[i];
    const std::vector<cv::Point> poly = {
      armor.left_light.top, armor.right_light.top, armor.right_light.bottom,
      armor.left_light.bottom};
    cv::polylines(out, poly, true, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);

    const std::string tag =
      armor.classfication_result + " [" +
      rm_detector::ARMOR_TYPE_STR[static_cast<int>(armor.type)] + "]";
    int baseline = 0;
    const cv::Size tsz = cv::getTextSize(tag, cv::FONT_HERSHEY_SIMPLEX, 0.6, 2, &baseline);
    const int tx = std::clamp(static_cast<int>(armor.left_light.top.x), 4, std::max(4, out.cols - tsz.width - 10));
    const int ty = std::clamp(static_cast<int>(armor.left_light.top.y) - 8, tsz.height + 46, out.rows - 6);
    cv::rectangle(
      out, cv::Point(tx - 3, ty - tsz.height - 4),
      cv::Point(tx + tsz.width + 4, ty + baseline), cv::Scalar(12, 24, 16), cv::FILLED);
    cv::putText(
      out, tag, cv::Point(tx, ty), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 160), 2,
      cv::LINE_AA);
  }

  // Top-left live recognition list
  const int bar_h = std::min(38, std::max(28, out.rows / 22));
  int y = bar_h + 26;
  if (detector.armors().empty()) {
    cv::rectangle(out, cv::Point(8, y - 18), cv::Point(280, y + 8), cv::Scalar(16, 20, 26), cv::FILLED);
    cv::putText(
      out, "No armor recognized", cv::Point(14, y), cv::FONT_HERSHEY_SIMPLEX, 0.58,
      cv::Scalar(160, 175, 195), 1, cv::LINE_AA);
  } else {
    const size_t n_show = std::min<size_t>(detector.armors().size(), 8);
    cv::rectangle(
      out, cv::Point(8, y - 20),
      cv::Point(std::min(out.cols - 8, 560), y + static_cast<int>(n_show) * 24 - 12),
      cv::Scalar(14, 22, 18), cv::FILLED);
    for (size_t i = 0; i < n_show; ++i) {
      const auto & a = detector.armors()[i];
      std::ostringstream line;
      line << "#" << (i + 1) << " "
           << (detector.detect_color == rm_detector::RED ? "RED " : "BLUE ")
           << a.classfication_result << " ["
           << rm_detector::ARMOR_TYPE_STR[static_cast<int>(a.type)] << "] ("
           << static_cast<int>(a.center.x) << "," << static_cast<int>(a.center.y) << ")";
      cv::putText(
        out, line.str(), cv::Point(14, y), cv::FONT_HERSHEY_SIMPLEX, 0.55,
        cv::Scalar(80, 255, 160), 1, cv::LINE_AA);
      y += 24;
    }
  }

  cv::Mat roi_gray = detector.getAllNumbersImage();
  if (!roi_gray.empty() && !detector.armors().empty()) {
    cv::Mat roi_bgr;
    cv::cvtColor(roi_gray, roi_bgr, cv::COLOR_GRAY2BGR);
    const int max_h = std::max(56, out.rows / 2);
    int scale = 4;
    if (roi_bgr.rows * scale > max_h) {
      scale = std::max(1, max_h / std::max(1, roi_bgr.rows));
    }
    cv::Mat scaled;
    cv::resize(
      roi_bgr, scaled, cv::Size(roi_bgr.cols * scale, roi_bgr.rows * scale), 0, 0,
      cv::INTER_NEAREST);
    if (scaled.cols + 20 <= out.cols && scaled.rows + 32 <= out.rows) {
      const int x0 = out.cols - scaled.cols - 12;
      const int y0 = out.rows - scaled.rows - 12;
      scaled.copyTo(out(cv::Rect(x0, y0, scaled.cols, scaled.rows)));
      cv::rectangle(
        out, cv::Rect(x0 - 1, y0 - 1, scaled.cols + 2, scaled.rows + 2), cv::Scalar(0, 255, 255),
        1);
      cv::putText(
        out, "MLP ROI", cv::Point(x0, y0 - 6), cv::FONT_HERSHEY_SIMPLEX, 0.48,
        cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
    }
  }

  std::ostringstream hdr;
  hdr << std::fixed << std::setprecision(1)
      << "[5.FINAL] fps=" << fps
      << " read=" << read_ms << "ms"
      << " det=" << det_ms << "ms"
      << " armors=" << detector.armors().size();
  draw_banner(out, hdr.str(), cv::Scalar(0, 255, 255));
  return out;
}

cv::Mat render_summary_card(
  const cv::Size & size, const DebugParams & p, double eff_exp_ms, double eff_gamma,
  size_t cand_count, const std::vector<rm_detector::Armor> & final_armors)
{
  cv::Mat card(size, CV_8UC3, cv::Scalar(16, 21, 28));
  draw_banner(card, "[6.SUMMARY] Live Params & Final Recognition", cv::Scalar(220, 230, 245));

  std::vector<std::string> lines;
  auto fmt = [](const char * label, double val, int prec = 2) {
    std::ostringstream ss;
    ss << label << std::fixed << std::setprecision(prec) << val;
    return ss.str();
  };
  lines.push_back(
    std::string("detect_color: ") + (p.detect_color == rm_detector::RED ? "red" : "blue") +
    "   binary_thres: " + std::to_string(p.binary_thres));
  lines.push_back(fmt("exposure_ms: ", eff_exp_ms, 3) + fmt("   gamma: ", eff_gamma, 2));
  lines.push_back(
    fmt("light ratio: [", p.light_min_ratio) + fmt(", ", p.light_max_ratio) +
    fmt("]   max_ang: ", p.light_max_angle, 1));
  lines.push_back(
    fmt("armor lr>", p.armor_min_light_ratio) + fmt("  S[", p.armor_min_small_center_distance) +
    fmt(",", p.armor_max_small_center_distance) + fmt("]  L[", p.armor_min_large_center_distance) +
    fmt(",", p.armor_max_large_center_distance) + "]");
  lines.push_back(
    fmt("cls_thres: ", p.classifier_threshold) +
    "  num_bin: " +
    (p.number_binary_thres > 0 ? std::to_string(p.number_binary_thres) : std::string("Otsu")) +
    "  cand/pass: " + std::to_string(cand_count) + "/" + std::to_string(final_armors.size()));

  int y = 78;
  for (const auto & line : lines) {
    cv::putText(
      card, line, cv::Point(18, y), cv::FONT_HERSHEY_SIMPLEX, 0.72, cv::Scalar(200, 215, 235), 2,
      cv::LINE_AA);
    y += 40;
  }

  cv::line(card, cv::Point(18, y - 10), cv::Point(card.cols - 18, y - 10), cv::Scalar(55, 70, 90), 1);
  y += 26;
  cv::putText(
    card, "Final Recognized Armors:", cv::Point(18, y), cv::FONT_HERSHEY_SIMPLEX, 0.8,
    cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
  y += 40;

  if (final_armors.empty()) {
    cv::putText(
      card, "  (none)", cv::Point(18, y), cv::FONT_HERSHEY_SIMPLEX, 0.78,
      cv::Scalar(140, 155, 175), 2, cv::LINE_AA);
  } else {
    const size_t n_show = std::min<size_t>(final_armors.size(), 8);
    for (size_t i = 0; i < n_show; ++i) {
      const auto & a = final_armors[i];
      std::ostringstream ss;
      ss << "  #" << (i + 1) << " " << a.classfication_result << " ["
         << rm_detector::ARMOR_TYPE_STR[static_cast<int>(a.type)] << "] center=("
         << static_cast<int>(a.center.x) << ", " << static_cast<int>(a.center.y) << ")";
      cv::putText(
        card, ss.str(), cv::Point(18, y), cv::FONT_HERSHEY_SIMPLEX, 0.76,
        cv::Scalar(80, 255, 140), 2, cv::LINE_AA);
      y += 38;
    }
  }
  return card;
}

cv::Mat compose_grid(
  const cv::Mat & s1, const cv::Mat & s2, const cv::Mat & s3, const cv::Mat & s4,
  const cv::Mat & s5, const cv::Mat & s6)
{
  const int tile_w = 480;
  const int tile_h = 384;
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
    if (!yaml["camera_name"]) {
      throw std::invalid_argument("Missing 'camera_name' in config: " + config_path);
    }
    const std::string camera_name = yaml["camera_name"].as<std::string>();

    rm_detector::Detector detector(rm_detector::load_config(config_path, "main_rm_detector"));

    std::unique_ptr<DebugMindVisionCamera> mv_cam;
    std::unique_ptr<DebugDahengCamera> daheng_cam;
    std::unique_ptr<io::Camera> generic_cam;
    const bool can_tune_camera = (camera_name == "mindvision" || camera_name == "daheng");
    if (camera_name == "mindvision") {
      mv_cam = std::make_unique<DebugMindVisionCamera>(yaml, serial_override);
    } else if (camera_name == "daheng") {
      daheng_cam = std::make_unique<DebugDahengCamera>(yaml, serial_override);
    } else {
      generic_cam = std::make_unique<io::Camera>(config_path);
    }

    SharedState shared;
    {
      std::lock_guard<std::mutex> lk(shared.mutex);
      shared.params.exposure_ms =
        mv_cam ? mv_cam->effective_exposure_ms()
               : (daheng_cam ? daheng_cam->effective_exposure_ms()
                             : (yaml["exposure_ms"] ? yaml["exposure_ms"].as<double>() : 2.0));
      shared.params.gamma =
        mv_cam ? mv_cam->effective_gamma() : (yaml["gamma"] ? yaml["gamma"].as<double>() : 1.0);
      shared.params.gain =
        daheng_cam ? daheng_cam->effective_gain() : (yaml["gain"] ? yaml["gain"].as<double>() : 10.0);
      shared.params.detect_color = detector.detect_color;
      shared.params.binary_thres = detector.binary_thres;
      shared.params.light_min_ratio = detector.l.min_ratio;
      shared.params.light_max_ratio = detector.l.max_ratio;
      shared.params.light_max_angle = detector.l.max_angle;
      shared.params.armor_min_light_ratio = detector.a.min_light_ratio;
      shared.params.armor_min_small_center_distance = detector.a.min_small_center_distance;
      shared.params.armor_max_small_center_distance = detector.a.max_small_center_distance;
      shared.params.armor_min_large_center_distance = detector.a.min_large_center_distance;
      shared.params.armor_max_large_center_distance = detector.a.max_large_center_distance;
      shared.params.armor_max_angle = detector.a.max_angle;
      shared.params.classifier_threshold =
        detector.classifier ? detector.classifier->threshold : 0.8;
      shared.params.number_binary_thres =
        detector.classifier ? detector.classifier->binary_thres : 0;

      shared.telemetry.camera_name = camera_name;
      shared.telemetry.can_tune_camera = can_tune_camera;
      shared.telemetry.effective_exposure_ms = shared.params.exposure_ms;
      shared.telemetry.effective_gamma = shared.params.gamma;
      shared.telemetry.effective_gain = shared.params.gain;
      shared.initial_params = shared.params;
    }

    JpegFrameHub hub;
    std::unique_ptr<HttpServer> server;
    if (http_port > 0) {
      server = std::make_unique<HttpServer>(http_host, http_port, shared, hub);
      tools::logger()->info(
        "[main_camera_detector_debug] HTTP UI listening on http://{}:{}/", http_host, http_port);
    }

    const std::vector<int> encode_params = {cv::IMWRITE_JPEG_QUALITY, jpeg_quality};
    auto last_fps_ts = std::chrono::steady_clock::now();
    size_t window_frames = 0;
    double current_fps = 0.0;
    uint64_t total_frames = 0;

    while (g_stop == 0) {
      DebugParams p;
      bool apply_cam = false;
      bool apply_det = false;
      bool want_snapshot = false;
      {
        std::lock_guard<std::mutex> lk(shared.mutex);
        p = shared.params;
        apply_cam = shared.params.camera_dirty;
        apply_det = shared.params.detector_dirty;
        want_snapshot = shared.params.snapshot_requested;
        shared.params.camera_dirty = false;
        shared.params.detector_dirty = false;
        shared.params.snapshot_requested = false;
      }

      std::string cycle_error;
      if (apply_cam && (mv_cam || daheng_cam)) {
        try {
          if (mv_cam) {
            mv_cam->set_exposure_ms(p.exposure_ms);
            mv_cam->set_gamma(p.gamma);
          } else if (daheng_cam) {
            daheng_cam->set_exposure_ms(p.exposure_ms);
            daheng_cam->set_gain(p.gain);
          }
        } catch (const std::exception & e) {
          cycle_error = e.what();
          tools::logger()->warn("[main_camera_detector_debug] Camera tune failed: {}", cycle_error);
        }
      }

      if (apply_det) {
        detector.detect_color = p.detect_color;
        detector.binary_thres = p.binary_thres;
        detector.l.min_ratio = p.light_min_ratio;
        detector.l.max_ratio = p.light_max_ratio;
        detector.l.max_angle = p.light_max_angle;
        detector.a.min_light_ratio = p.armor_min_light_ratio;
        detector.a.min_small_center_distance = p.armor_min_small_center_distance;
        detector.a.max_small_center_distance = p.armor_max_small_center_distance;
        detector.a.min_large_center_distance = p.armor_min_large_center_distance;
        detector.a.max_large_center_distance = p.armor_max_large_center_distance;
        detector.a.max_angle = p.armor_max_angle;
        if (detector.classifier) {
          detector.classifier->threshold = p.classifier_threshold;
          detector.classifier->binary_thres = p.number_binary_thres;
        }
      }

      cv::Mat raw;
      std::chrono::steady_clock::time_point ts;
      const auto t_read0 = std::chrono::steady_clock::now();
      if (mv_cam) {
        mv_cam->read(raw, ts);
      } else if (daheng_cam) {
        daheng_cam->read(raw, ts);
      } else {
        generic_cam->read(raw, ts);
      }
      const auto t_read1 = std::chrono::steady_clock::now();
      if (raw.empty()) {
        throw std::runtime_error("Camera returned an empty frame");
      }

      const auto t_det0 = std::chrono::steady_clock::now();
      const auto armors = detector.detect(raw);
      const auto t_det1 = std::chrono::steady_clock::now();

      std::vector<rm_detector::Armor> cand_armors = detector.matchLights(detector.lights());
      if (!cand_armors.empty() && detector.classifier) {
        detector.classifier->extractNumbers(raw, cand_armors);
      }

      const double read_ms =
        std::chrono::duration<double, std::milli>(t_read1 - t_read0).count();
      const double det_ms =
        std::chrono::duration<double, std::milli>(t_det1 - t_det0).count();

      ++window_frames;
      ++total_frames;
      const auto now = std::chrono::steady_clock::now();
      const double win_sec = std::chrono::duration<double>(now - last_fps_ts).count();
      if (win_sec >= 0.5) {
        current_fps = static_cast<double>(window_frames) / win_sec;
        window_frames = 0;
        last_fps_ts = now;
      }

      std::array<int, 64> hist_bins{};
      double mean_luma = 0.0;
      double p95_luma = 0.0;
      double overexposed_pct = 0.0;
      compute_luma_stats(raw, hist_bins, mean_luma, p95_luma, overexposed_pct);

      const double eff_exp =
        mv_cam ? mv_cam->effective_exposure_ms()
               : (daheng_cam ? daheng_cam->effective_exposure_ms() : p.exposure_ms);
      const double eff_gam = mv_cam ? mv_cam->effective_gamma() : p.gamma;
      const double eff_gain = daheng_cam ? daheng_cam->effective_gain() : p.gain;

      double white_pct = 0.0;
      size_t contours_count = 0;
      cv::Mat s1 =
        render_stage1_raw(raw, hist_bins, eff_exp, eff_gam, mean_luma, p95_luma, overexposed_pct);
      cv::Mat s2 = render_stage2_binary(detector.binary(), detector.binary_thres, white_pct);
      cv::Mat s3 = render_stage3_lights(raw, detector.binary(), detector, contours_count);
      const int num_bin_thres =
        detector.classifier ? detector.classifier->binary_thres : p.number_binary_thres;
      cv::Mat s4 = render_stage4_numbers(raw.size(), num_bin_thres, cand_armors, armors);
      cv::Mat s5 = render_stage5_final(raw, detector, current_fps, read_ms, det_ms);
      cv::Mat s6 = render_summary_card(
        raw.size(), p, eff_exp, eff_gam, cand_armors.size(), armors);

      cv::Mat output_view;
      if (p.view_mode == "raw") {
        output_view = s1;
      } else if (p.view_mode == "binary") {
        output_view = s2;
      } else if (p.view_mode == "lights") {
        output_view = s3;
      } else if (p.view_mode == "numbers") {
        output_view = s4;
      } else if (p.view_mode == "final") {
        output_view = s5;
      } else {
        output_view = compose_grid(s1, s2, s3, s4, s5, s6);
      }

      std::string saved_snap;
      if (want_snapshot) {
        namespace fs = std::filesystem;
        fs::create_directories(save_dir);
        const fs::path out_dir(save_dir);
        cv::Mat grid = (p.view_mode == "grid") ? output_view : compose_grid(s1, s2, s3, s4, s5, s6);
        cv::imwrite((out_dir / "stage1_raw.png").string(), s1);
        cv::imwrite((out_dir / "stage2_binary.png").string(), s2);
        cv::imwrite((out_dir / "stage3_lights.png").string(), s3);
        cv::imwrite((out_dir / "stage4_numbers.png").string(), s4);
        cv::imwrite((out_dir / "stage5_final.png").string(), s5);
        cv::imwrite((out_dir / "stage_grid.png").string(), grid);
        saved_snap = (out_dir / "stage_grid.png").string();
        tools::logger()->info("[main_camera_detector_debug] Saved 6-stage snapshot to {}", save_dir);
      }

      std::string rec_summary = "none";
      if (!armors.empty()) {
        std::ostringstream rsum;
        for (size_t i = 0; i < armors.size(); ++i) {
          if (i > 0) rsum << ", ";
          rsum << armors[i].classfication_result << " ["
               << rm_detector::ARMOR_TYPE_STR[static_cast<int>(armors[i].type)] << "]";
        }
        rec_summary = rsum.str();
      }

      if (server) {
        std::vector<unsigned char> jpeg_buf;
        if (cv::imencode(".jpg", output_view, jpeg_buf, encode_params)) {
          hub.publish(std::move(jpeg_buf));
        }
      }

      if (display) {
        cv::imshow("main_camera_detector_debug", output_view);
        if (cv::waitKey(1) == 'q') {
          g_stop = 1;
        }
      }

      {
        std::lock_guard<std::mutex> lk(shared.mutex);
        shared.telemetry.effective_exposure_ms = eff_exp;
        shared.telemetry.effective_gamma = eff_gam;
        shared.telemetry.effective_gain = eff_gain;
        shared.telemetry.fps = current_fps;
        shared.telemetry.read_ms = read_ms;
        shared.telemetry.det_ms = det_ms;
        shared.telemetry.mean_luma = mean_luma;
        shared.telemetry.p95_luma = p95_luma;
        shared.telemetry.overexposed_pct = overexposed_pct;
        shared.telemetry.binary_white_pct = white_pct;
        shared.telemetry.width = raw.cols;
        shared.telemetry.height = raw.rows;
        shared.telemetry.contours_count = contours_count;
        shared.telemetry.lights_count = detector.lights().size();
        shared.telemetry.candidates_count = cand_armors.size();
        shared.telemetry.armors_count = armors.size();
        shared.telemetry.frame_count = total_frames;
        shared.telemetry.recognized_summary = rec_summary;
        if (!saved_snap.empty()) {
          shared.telemetry.last_snapshot = saved_snap;
        }
        shared.telemetry.last_error = cycle_error;
      }
    }

    if (server) {
      server->stop();
    }
    tools::logger()->info("[main_camera_detector_debug] Exited cleanly.");
  } catch (const std::exception & e) {
    std::cerr << "[main_camera_detector_debug] Fatal: " << e.what() << "\n";
    return 1;
  }

  return 0;
}
