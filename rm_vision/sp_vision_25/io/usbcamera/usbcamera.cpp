#include "usbcamera.hpp"
#include "decoder.hpp"
#include "detail/green_gain.hpp"
#include "detail/latest_slot.hpp"
#include "v4l2_capture.hpp"
#include "uvc_capture.hpp"
#include <yaml-cpp/yaml.h>
#include <opencv2/videoio.hpp>
#include <atomic>
#include <cmath>
#include <algorithm>
#include <condition_variable>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace io {
namespace {
template<class T> T get(const YAML::Node & n, const char * key, T fallback) {
  return n[key] ? n[key].as<T>() : fallback;
}
struct MatBuffer final : sp_camera::Buffer {
  cv::Mat image;
  const uint8_t * data() const override { return image.data; }
  size_t size() const override { return image.step*image.rows; }
};
}
struct USBCamera::Impl {
  std::atomic<bool> quit{false};
  std::thread capture_thread, decode_thread;
  sp_camera::LatestSlot<sp_camera::JpegFrame> pending;
  sp_camera::LatestSlot<sp_camera::Frame> output;
  std::unique_ptr<sp_camera::V4l2Capture> capture;
  std::unique_ptr<sp_camera::UvcCapture> uvc;
  std::string backend, capture_backend;
  std::unique_ptr<sp_camera::Decoder> decoder;
  cv::VideoCapture cv_capture;
  std::mutex error_mutex;
  std::string failure;
  std::mutex join_mutex;
  std::string role;
  uint32_t width=0, height=0;
  uint16_t green_gain_q7=sp_camera::kNeutralGreenGainQ7;
  std::chrono::steady_clock::duration max_age{};
  std::chrono::steady_clock::duration min_decode_interval{};
  std::mutex stop_mutex;
  std::condition_variable stop_cv;
  ~Impl() { stop(); }
  void request_stop() {
    { std::lock_guard<std::mutex> lock(stop_mutex); quit=true; }
    stop_cv.notify_all();
    pending.close(); output.close();
  }
  void stop_producer() { if(uvc) uvc->stop(); }
  void stop() { request_stop(); stop_producer(); finish_stop(); }
  void finish_stop() {
    std::lock_guard<std::mutex> lock(join_mutex);
    if (capture_thread.joinable()) capture_thread.join();
    if (decode_thread.joinable()) decode_thread.join();
    // MPP context is destroyed before capture buffers; outstanding BGR leases own
    // their separate DMA output pool even after this object has been destroyed.
    decoder.reset(); capture.reset(); cv_capture.release();
    if(uvc) {
      auto message=uvc->close();
      if(!message.empty()) { std::cerr<<message<<'\n'; std::lock_guard<std::mutex> error_lock(error_mutex); failure+=message; }
      uvc.reset();
    }
  }
  void fail(const std::string & message) {
    { std::lock_guard<std::mutex> lock(error_mutex); failure=message; }
    std::cerr << "USB camera " << role << ": " << message << '\n';
    quit=true; pending.close(); output.close();
  }
  bool fresh(std::chrono::steady_clock::time_point ts) const {
    const auto age=std::chrono::steady_clock::now()-ts;
    return age >= std::chrono::steady_clock::duration::zero() && age <= max_age;
  }
};
USBCamera::USBCamera(const std::string & open_name, const std::string & config_path)
: USBCamera(open_name,config_path,true) {}
USBCamera::USBCamera(const std::string & open_name, const std::string & config_path, bool start_immediately)
: impl_(std::make_unique<Impl>()) {
  auto yaml=YAML::LoadFile(config_path);
  // Keys are constructor names (video0, etc.); device values may be stable paths.
  auto cameras=yaml["usb_cameras"];
  YAML::Node n=YAML::Node(YAML::NodeType::Map);
  if (cameras && cameras[open_name]) n=cameras[open_name];
  auto & p=*impl_;
  const auto legacy=get<std::string>(n,"backend","");
  if(!legacy.empty() && (n["capture_backend"] || n["decoder_backend"]))
    throw std::invalid_argument("use backend OR capture_backend/decoder_backend, not both");
  p.capture_backend=get<std::string>(n,"capture_backend",legacy.empty() || legacy=="opencv" ? "opencv" : "v4l2");
  if(p.capture_backend!="opencv" && p.capture_backend!="v4l2" && p.capture_backend!="libuvc")
    throw std::invalid_argument("unknown capture_backend");
  const auto backend=p.capture_backend=="opencv" ? std::string("opencv") : get<std::string>(n,"decoder_backend",legacy.empty()?"software":legacy);
  if(p.capture_backend=="opencv" && n["decoder_backend"]) throw std::invalid_argument("opencv capture already decodes frames");
  p.backend=backend;
  std::string device=get<std::string>(n,"device",open_name);
  if (device.rfind("/",0)!=0) device="/dev/"+device;
  p.role=get<std::string>(n,"role","");
  const auto width=get<int>(n,"width",get<int>(yaml,"image_width",1280));
  const auto height=get<int>(n,"height",get<int>(yaml,"image_height",720));
  const auto fps=get<double>(n,"fps",get<double>(yaml,"usb_frame_rate",30));
  const auto max_age=get<double>(n,"frame_max_age",0.2);
  const auto max_decode_fps=get<double>(n,"max_decode_fps",0.0);
  const auto green_gain=get<double>(n,"green_gain",1.0);
  if (width<=0 || height<=0 || !std::isfinite(fps) || fps<=0 || !std::isfinite(max_age) || max_age<=0 ||
      !std::isfinite(max_decode_fps) || max_decode_fps<0.0)
    throw std::invalid_argument("invalid USB camera geometry, fps, frame_max_age or max_decode_fps");
  p.green_gain_q7=sp_camera::green_gain_to_q7(green_gain);
  p.width=static_cast<uint32_t>(width); p.height=static_cast<uint32_t>(height);
  p.max_age=std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(max_age));
  if (max_decode_fps > 0.0) {
    p.min_decode_interval = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / max_decode_fps));
  }
  if (backend=="opencv") {
    if (!p.cv_capture.open(device,cv::CAP_ANY)) throw std::runtime_error("cannot open USB camera: "+device);
    // Preserve legacy direction inference only for old configurations.
    if (p.role.empty()) {
      const auto sharp=p.cv_capture.get(cv::CAP_PROP_SHARPNESS);
      if (sharp==2) p.role="left";
      else if (sharp==3) p.role="right";
    }
    p.cv_capture.set(cv::CAP_PROP_FOURCC,cv::VideoWriter::fourcc('M','J','P','G'));
    p.cv_capture.set(cv::CAP_PROP_FRAME_WIDTH,width);
    p.cv_capture.set(cv::CAP_PROP_FRAME_HEIGHT,height);
    p.cv_capture.set(cv::CAP_PROP_FPS,fps);
    p.cv_capture.set(cv::CAP_PROP_AUTO_EXPOSURE,1);
    p.cv_capture.set(cv::CAP_PROP_EXPOSURE,get<int>(n,"exposure",get<int>(yaml,"usb_exposure",500)));
    p.cv_capture.set(cv::CAP_PROP_GAMMA,get<int>(n,"gamma",get<int>(yaml,"usb_gamma",160)));
    p.cv_capture.set(cv::CAP_PROP_GAIN,get<int>(n,"gain",get<int>(yaml,"usb_gain",10)));
    std::clog << device << " OpenCV negotiated " << p.cv_capture.get(cv::CAP_PROP_FRAME_WIDTH)
              << 'x' << p.cv_capture.get(cv::CAP_PROP_FRAME_HEIGHT) << " @ "
              << p.cv_capture.get(cv::CAP_PROP_FPS) << " fps\n";
  } else if (backend=="software" || backend=="mpp") {
    if (p.role.empty() || p.role.rfind("REPLACE",0)==0) throw std::invalid_argument("explicit existing camera role required for compressed capture");
    sp_camera::DecoderOptions options;
    options.width=p.width; options.height=p.height;
    options.pool_size=get<size_t>(n,"pool_size",3);
    options.timeout_ms=get<int>(n,"decode_timeout_ms",100);
    options.input_capacity=get<size_t>(n,"input_capacity",8*1024*1024);
    options.green_gain=green_gain;
    p.decoder=sp_camera::make_decoder(backend,options);
    if(p.capture_backend=="libuvc") {
      if(fps!=std::floor(fps) || fps>1000) throw std::invalid_argument("libuvc requires integer fps <= 1000");
      sp_camera::UvcOptions options_uvc;
      options_uvc.usb_port=get<std::string>(n,"usb_port","");
      options_uvc.serial=get<std::string>(n,"serial","");
      options_uvc.width=p.width; options_uvc.height=p.height; options_uvc.fps=static_cast<uint32_t>(fps);
      options_uvc.payload=get<uint32_t>(n,"payload",512); options_uvc.input_capacity=options.input_capacity;
      options_uvc.exposure=get<int>(n,"exposure",-1);
      options_uvc.gamma=get<int>(n,"gamma",-1);
      options_uvc.gain=get<int>(n,"gain",-1);
      options_uvc.white_balance_temp=get<int>(n,"white_balance_temp",-1);
      p.uvc=std::make_unique<sp_camera::UvcCapture>(options_uvc);
    } else {
#ifdef SP_CAMERA_HAS_V4L2
    sp_camera::CaptureOptions c;
    c.device=device; c.width=p.width; c.height=p.height; c.fps=fps;
    c.exposure=get<int>(n,"exposure",-1); c.gamma=get<int>(n,"gamma",-1); c.gain=get<int>(n,"gain",-1);
    p.capture=std::make_unique<sp_camera::V4l2Capture>(c);
#else
    throw std::runtime_error("V4L2 capture is available only in a Linux build");
#endif
    }
  } else throw std::invalid_argument("unknown USB backend: "+backend);
  device_name=p.role;
  if(start_immediately) start();
}
void USBCamera::start() {
  auto & p=*impl_;
  const auto & backend=p.backend;
  if(p.capture_thread.joinable() || p.decode_thread.joinable() || p.quit) throw std::runtime_error("camera cannot be started twice");
  // All fields visible to workers are finalized before either thread starts.
  if (backend=="opencv") {
    p.capture_thread=std::thread([state=&p] {
      try {
        uint64_t sequence=0;
        while (!state->quit) {
          auto owner=std::make_shared<MatBuffer>();
          if (!state->cv_capture.read(owner->image) || owner->image.empty())
            throw std::runtime_error("OpenCV capture failed");
          if (owner->image.type() == CV_8UC3) {
            sp_camera::apply_bgr_green_gain_inplace(
              owner->image.data, static_cast<uint32_t>(owner->image.cols),
              static_cast<uint32_t>(owner->image.rows), static_cast<uint32_t>(owner->image.step),
              state->green_gain_q7);
          }
          sp_camera::Frame frame;
          frame.owner=owner; frame.bgr=owner->image;
          frame.timestamp=std::chrono::steady_clock::now();
          frame.timestamp_source="host_after_opencv_read";
          frame.sequence=sequence++; frame.camera=state->role;
          state->output.push(std::move(frame));
        }
      } catch (const std::exception & e) { state->fail(e.what()); }
    });
  } else {
    if(p.uvc) p.uvc->start();
    p.capture_thread=std::thread([state=&p] {
      try {
        while (!state->quit) {
          sp_camera::JpegFrame frame;
          bool ready=false;
          if(state->uvc) ready=state->uvc->read(frame);
#ifdef SP_CAMERA_HAS_V4L2
          else ready=state->capture->read(frame);
#endif
          if (ready && state->fresh(frame.timestamp))
            state->pending.push(std::move(frame));
        }
      } catch (const std::exception & e) { state->fail(e.what()); }
    });
    p.decode_thread=std::thread([state=&p] {
      try {
        auto next_decode_at = std::chrono::steady_clock::time_point{};
        while (!state->quit) {
          if (state->min_decode_interval > std::chrono::steady_clock::duration::zero() &&
              next_decode_at != std::chrono::steady_clock::time_point{}) {
            std::unique_lock<std::mutex> lock(state->stop_mutex);
            state->stop_cv.wait_until(lock, next_decode_at, [state] { return state->quit.load(); });
            if (state->quit) break;
          }
          sp_camera::JpegFrame jpeg;
          if (!state->pending.pop(jpeg,std::chrono::milliseconds(100)) || !state->fresh(jpeg.timestamp)) continue;
          if (state->min_decode_interval > std::chrono::steady_clock::duration::zero()) {
            const auto now = std::chrono::steady_clock::now();
            if (next_decode_at == std::chrono::steady_clock::time_point{} ||
                next_decode_at + state->min_decode_interval <= now) {
              next_decode_at = now + state->min_decode_interval;
            } else {
              next_decode_at += state->min_decode_interval;
            }
          }
          uint32_t stride=0;
          auto owner=state->decoder->decode(jpeg.bytes,state->width,state->height,stride);
          if (!owner || !state->fresh(jpeg.timestamp)) continue;
          if (stride < uint64_t(state->width)*3 || state->height > owner->size()/stride)
            throw std::runtime_error("decoder returned invalid BGR layout");
          sp_camera::Frame frame;
          frame.owner=std::move(owner);
          // Existing detectors accept const Mat&, and must not write the input.
          frame.bgr=cv::Mat(state->height,state->width,CV_8UC3,
            const_cast<uint8_t *>(frame.owner->data()),stride);
          frame.timestamp=jpeg.timestamp; frame.timestamp_source=jpeg.timestamp_source;
          frame.sequence=jpeg.sequence; frame.camera=state->role;
          state->output.push(std::move(frame));
        }
      } catch (const std::exception & e) { state->fail(e.what()); }
    });
  }
}
USBCamera::~USBCamera() = default;
void USBCamera::stop() { impl_->stop(); }
void USBCamera::request_stop() { impl_->request_stop(); }
void USBCamera::stop_producer() { impl_->stop_producer(); }
void USBCamera::finish_stop() { impl_->finish_stop(); }
std::string USBCamera::error() const {
  std::lock_guard<std::mutex> lock(impl_->error_mutex); return impl_->failure;
}
sp_camera::ReadStatus USBCamera::read_frame(sp_camera::Frame & frame, std::chrono::milliseconds timeout) {
  frame={};
  const auto deadline=std::chrono::steady_clock::now()+timeout;
  do {
    const auto remaining=std::chrono::duration_cast<std::chrono::milliseconds>(deadline-std::chrono::steady_clock::now());
    if (!impl_->output.pop(frame,std::max(remaining,std::chrono::milliseconds(0)))) break;
    if (impl_->fresh(frame.timestamp)) return sp_camera::ReadStatus::frame;
    frame={};
  } while (std::chrono::steady_clock::now()<deadline);
  if (!error().empty()) return sp_camera::ReadStatus::error;
  return impl_->quit ? sp_camera::ReadStatus::stopped : sp_camera::ReadStatus::timeout;
}
void USBCamera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) {
  sp_camera::Frame frame;
  if (read_frame(frame)==sp_camera::ReadStatus::frame) {
    img=frame.bgr.clone(); timestamp=frame.timestamp;
  } else { img.release(); timestamp={}; }
}
cv::Mat USBCamera::read() {
  cv::Mat img; std::chrono::steady_clock::time_point ts; read(img,ts); return img;
}
USBCameraGroup::USBCameraGroup(const std::vector<std::string> & keys, const std::string & config) {
  if(keys.empty()) throw std::invalid_argument("empty USB camera group");
  try {
    for(const auto & key:keys) {
      std::unique_ptr<USBCamera> camera(new USBCamera(key,config,false));
      cameras_.push_back(std::move(camera));
    }
    for(auto & camera:cameras_) camera->start();
  } catch(...) { stop(); throw; }
}
USBCameraGroup::~USBCameraGroup() { stop(); }
void USBCameraGroup::stop() {
  for(auto & camera:cameras_) camera->request_stop();
  for(auto & camera:cameras_) camera->stop_producer();
  for(auto & camera:cameras_) camera->finish_stop();
}
std::string USBCameraGroup::error() const {
  for(const auto & camera:cameras_) {
    const auto message=camera->error();
    if(!message.empty()) return camera->device_name+": "+message;
  }
  return {};
}

}
