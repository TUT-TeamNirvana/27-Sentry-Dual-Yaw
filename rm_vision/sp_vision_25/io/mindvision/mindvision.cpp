#include "mindvision.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace io
{
namespace
{
void checked(CameraSdkStatus status, const char * operation)
{
  if (status != CAMERA_STATUS_SUCCESS)
    throw std::runtime_error(std::string("MindVision official: ") + operation +
                             " status=" + std::to_string(status));
}
}
MindVision::MindVision(const YAML::Node & config)
{
  const auto serial = tools::read<std::string>(config, "serial");
  const auto exposure = tools::read<double>(config, "exposure_ms");
  const auto gamma = tools::read<double>(config, "gamma");
  const auto speed = tools::read<int>(config, "frame_speed");
  timeout_ms_ = tools::read<int>(config, "grab_timeout_ms");
  if (serial.empty() || !std::isfinite(exposure) || exposure <= 0 ||
      !std::isfinite(gamma) || gamma <= 0 || gamma > 10 || timeout_ms_ <= 0)
    throw std::invalid_argument("invalid MindVision official configuration");
  checked(CameraSdkInit(1), "CameraSdkInit");
  const int count = CameraEnumerateDeviceEx();
  if (count <= 0) throw std::runtime_error("MindVision official: enumeration count=" + std::to_string(count));
  std::vector<tSdkCameraDevInfo> devices(count);
  int capacity = count;
  checked(CameraEnumerateDevice(devices.data(), &capacity), "CameraEnumerateDevice");
  const tSdkCameraDevInfo * selected = nullptr;
  for (int i = 0; i < capacity; ++i) {
    if (serial == devices[i].acSn) {
      if (selected) throw std::runtime_error("MindVision official: duplicate serial");
      selected = &devices[i];
    }
  }
  if (!selected) throw std::runtime_error("MindVision official: configured serial not found: " + serial);
  CameraHandle candidate = -1;
  checked(CameraInit(const_cast<tSdkCameraDevInfo *>(selected), -1, -1, &candidate), "CameraInit");
  handle_ = candidate;
  try {
    tSdkCameraCapbility cap{};
    checked(CameraGetCapability(handle_, &cap), "CameraGetCapability");
    max_width_ = cap.sResolutionRange.iWidthMax;
    max_height_ = cap.sResolutionRange.iHeightMax;
    bool valid_speed = false;
    for (int i = 0; i < cap.iFrameSpeedDesc; ++i)
      if (cap.pFrameSpeedDesc[i].iIndex == speed) valid_speed = true;
    if (!valid_speed) throw std::invalid_argument("unsupported MindVision frame_speed index");
    checked(CameraSetAeState(handle_, FALSE), "CameraSetAeState");
    checked(CameraSetExposureTime(handle_, exposure * 1000), "CameraSetExposureTime");
    checked(CameraSetGamma(handle_, static_cast<int>(std::lround(gamma * 100))), "CameraSetGamma");
    checked(CameraSetTriggerMode(handle_, 0), "CameraSetTriggerMode");
    checked(CameraSetFrameSpeed(handle_, speed), "CameraSetFrameSpeed");
    checked(CameraPlay(handle_), "CameraPlay");
    checked(CameraSetIspOutFormat(handle_, CAMERA_MEDIA_TYPE_BGR8), "CameraSetIspOutFormat");
    tSdkImageResolution resolution{};
    double effective_exposure = 0;
    int effective_speed = -1;
    checked(CameraGetImageResolution(handle_, &resolution), "CameraGetImageResolution");
    checked(CameraGetExposureTime(handle_, &effective_exposure), "CameraGetExposureTime");
    checked(CameraGetFrameSpeed(handle_, &effective_speed), "CameraGetFrameSpeed");
    tools::logger()->info("MindVision official serial={} resolution={}x{} exposure_us={} speed={} timeout_ms={}",
      serial, resolution.iWidth, resolution.iHeight, effective_exposure, effective_speed, timeout_ms_);
  } catch (...) {
    const auto status = CameraUnInit(handle_); handle_ = -1;
    if (status != CAMERA_STATUS_SUCCESS) tools::logger()->error("MindVision partial-init cleanup status={}", status);
    throw;
  }
}
MindVision::~MindVision()
{
  if (handle_ != -1) {
    const auto status = CameraUnInit(handle_);
    tools::logger()->info("MindVision official CameraUnInit status={}", status);
  }
}
void MindVision::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  tSdkFrameHead head{};
  BYTE * raw = nullptr;
  checked(
    CameraGetImageBufferPriority(
      handle_, &head, &raw, timeout_ms_, CAMERA_GET_IMAGE_PRIORITY_NEWEST),
    "CameraGetImageBufferPriority");
  const auto dequeued = std::chrono::steady_clock::now();
  cv::Mat result;
  CameraSdkStatus processing = CAMERA_STATUS_FAILED;
  try {
    if (!raw || head.iWidth <= 0 || head.iHeight <= 0 ||
        head.iWidth > max_width_ || head.iHeight > max_height_)
      throw std::runtime_error("MindVision official: invalid frame dimensions");
    result.create(head.iHeight, head.iWidth, CV_8UC3);
    processing = CameraImageProcess(handle_, raw, result.data, &head);
  } catch (...) {
    const auto status = CameraReleaseImageBuffer(handle_, raw);
    if (status != CAMERA_STATUS_SUCCESS) tools::logger()->error("MindVision exceptional release status={}", status);
    throw;
  }
  const auto release = CameraReleaseImageBuffer(handle_, raw);
  checked(processing, "CameraImageProcess");
  checked(release, "CameraReleaseImageBuffer");
  if (head.uiMediaType != CAMERA_MEDIA_TYPE_BGR8 || head.iWidth != result.cols || head.iHeight != result.rows)
    throw std::runtime_error("MindVision official: unexpected processed image layout");
  img = std::move(result);
  timestamp = dequeued;
}
}
