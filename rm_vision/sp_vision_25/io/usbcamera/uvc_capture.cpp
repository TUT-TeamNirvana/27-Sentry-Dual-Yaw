#include "uvc_capture.hpp"
#include "detail/latest_slot.hpp"
#include "detail/usb_match.hpp"
#include "detail/uvc_probe.hpp"
#include <libuvc/libuvc.h>
#include <libusb.h>
#include <time.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace sp_camera {
namespace {
using Clock=std::chrono::steady_clock;
int64_t now_ns() { return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count(); }
void uvc_check(int rc, const char * operation) {
  if(rc<0) throw std::runtime_error(std::string(operation)+": "+uvc_strerror(static_cast<uvc_error_t>(rc)));
}
}
struct UvcCapture::Impl {
  UvcOptions options;
  uvc_context_t * context=nullptr;
  libusb_context * usb_context=nullptr;
  uvc_device_handle_t * handle=nullptr;
  uvc_stream_handle_t * stream=nullptr;
  libusb_device_handle * restore_handle=nullptr;
  std::vector<std::pair<int,bool>> original_drivers;
  LatestSlot<JpegFrame> pending;
  std::mutex mutex;
  std::string failure;
  std::atomic<bool> accepting{false};
  std::atomic<int64_t> last_frame{0};
  bool started=false;
  uint8_t stream_interface=0;
  explicit Impl(UvcOptions o):options(std::move(o)) {}
  ~Impl() { stop(); const auto error=close(); if(!error.empty()) std::cerr<<error<<'\n'; }
  void fail(const std::string & message) {
    { std::lock_guard<std::mutex> lock(mutex); if(failure.empty()) failure=message; }
    accepting=false; pending.close();
  }
  static void callback(uvc_frame_t * raw, void * user) noexcept {
    auto & self=*static_cast<Impl *>(user);
    if(!self.accepting) return;
    try {
      self.last_frame=now_ns();
      const auto * bytes=static_cast<const uint8_t *>(raw->data);
      if(!bytes || raw->data_bytes<4 || raw->data_bytes>self.options.input_capacity ||
         bytes[0]!=0xff || bytes[1]!=0xd8 || bytes[raw->data_bytes-2]!=0xff || bytes[raw->data_bytes-1]!=0xd9)
        throw std::runtime_error("invalid/incomplete MJPEG frame");
      if(raw->width!=self.options.width || raw->height!=self.options.height)
        throw std::runtime_error("libuvc frame geometry differs from requested mode");
      JpegFrame frame;
      frame.bytes.assign(bytes,bytes+raw->data_bytes); frame.sequence=raw->sequence;
      timespec mono{};
      if(clock_gettime(CLOCK_MONOTONIC,&mono)!=0) throw std::runtime_error("CLOCK_MONOTONIC unavailable");
      const auto complete=std::chrono::seconds(raw->capture_time_finished.tv_sec)+
        std::chrono::nanoseconds(raw->capture_time_finished.tv_nsec);
      const auto current=std::chrono::seconds(mono.tv_sec)+std::chrono::nanoseconds(mono.tv_nsec);
      if(complete.count()<=0 || complete>current) throw std::runtime_error("invalid libuvc completion timestamp");
      // Sample steady_clock next to CLOCK_MONOTONIC, rather than assuming epochs match.
      frame.timestamp=Clock::now()-std::chrono::duration_cast<Clock::duration>(current-complete);
      frame.timestamp_source="libuvc_complete_monotonic";
      if(self.accepting) self.pending.push(std::move(frame));
    } catch(const std::exception & e) { self.fail(e.what()); }
    catch(...) { self.fail("libuvc callback failed"); }
  }
  void stop() {
    accepting=false; pending.close();
    if(started) { uvc_stream_stop(stream); started=false; }
  }
  std::string close() {
    stop();
    if(stream) { uvc_stream_close(stream); stream=nullptr; }
    if(handle) { uvc_close(handle); handle=nullptr; }
    std::string error;
    if(restore_handle) {
      // Restore only the interfaces that this adapter may have borrowed. Check the
      // resulting state: a successful close is not proof of driver restoration.
      for(auto [interface,original]:original_drivers) {
        int active=libusb_kernel_driver_active(restore_handle,interface);
        if(active>=0 && bool(active)!=original) {
          const int rc=original ? libusb_attach_kernel_driver(restore_handle,interface)
                                : libusb_detach_kernel_driver(restore_handle,interface);
          active=libusb_kernel_driver_active(restore_handle,interface);
          if(rc<0 || active<0 || bool(active)!=original)
            error+="driver restore failed on "+usb_target_label(options.serial,options.usb_port)+" interface "+std::to_string(interface)+"; ";
        } else if(active<0) error+="cannot verify driver on "+usb_target_label(options.serial,options.usb_port)+"; ";
      }
      libusb_close(restore_handle); restore_handle=nullptr;
    }
    if(context) { uvc_exit(context); context=nullptr; }
    if(usb_context) { libusb_exit(usb_context); usb_context=nullptr; }
    return error;
  }
};
UvcCapture::UvcCapture(const UvcOptions & o):impl_(std::make_unique<Impl>(o)) {
  const std::string target = usb_target_label(o.serial, o.usb_port);
  if(target.empty() || !o.width || !o.height || !o.fps || o.fps>1000 ||
     (o.payload!=512 && o.payload!=768 && o.payload!=1024) || !o.input_capacity)
    throw std::invalid_argument("invalid libuvc options (payload must be 512, 768, or 1024)");
  if(o.exposure>=0 && (o.exposure<1 || o.exposure>10000))
    throw std::invalid_argument("libuvc exposure must be in [1, 10000] (or -1)");
  if(o.gamma>=0 && (o.gamma<100 || o.gamma>500))
    throw std::invalid_argument("libuvc gamma must be in [100, 500] (or -1)");
  if(o.gain>=0 && (o.gain<0 || o.gain>65535))
    throw std::invalid_argument("libuvc gain must be in [0, 65535] (or -1)");
  if(o.white_balance_temp>=0 && (o.white_balance_temp<2800 || o.white_balance_temp>6500))
    throw std::invalid_argument("libuvc white_balance_temp must be in [2800, 6500] (or -1)");
  auto & p=*impl_;
  uvc_check(uvc_init(&p.context,nullptr),"uvc_init");
  uvc_device_t ** devices=nullptr;
  uvc_check(uvc_get_device_list(p.context,&devices),"uvc_get_device_list");
  struct ListGuard { uvc_device_t ** list; ~ListGuard(){uvc_free_device_list(list,1);} } guard{devices};
  uvc_device_t * selected=nullptr;
  // Resolve bus/address from USB serial (sysfs) and/or physical port chain.
  // libuvc's public API does not expose the port chain; enumerate libusb directly.
  if(libusb_init(&p.usb_context)<0) throw std::runtime_error("libusb_init failed");
  libusb_device ** usb_devices=nullptr;
  const auto count=libusb_get_device_list(p.usb_context,&usb_devices);
  if(count<0) throw std::runtime_error("libusb enumeration failed");
  struct UsbListGuard { libusb_device ** list; ~UsbListGuard(){libusb_free_device_list(list,1);} } usb_guard{usb_devices};
  libusb_device * usb_selected=nullptr;
  for(ssize_t i=0;i<count;++i) {
    if(matches_usb_target(usb_devices[i], o.serial, o.usb_port)) {
      if(usb_selected) throw std::runtime_error("Ambiguous USB camera selector: "+target);
      usb_selected=usb_devices[i];
    }
  }
  if(!usb_selected) throw std::runtime_error("USB camera not found: "+target);
  if(libusb_get_device_speed(usb_selected)!=LIBUSB_SPEED_HIGH)
    throw std::runtime_error("small-payload adapter requires a high-speed USB 2.0 link");
  for(size_t i=0;devices[i];++i)
    if(uvc_get_bus_number(devices[i])==libusb_get_bus_number(usb_selected) &&
       uvc_get_device_address(devices[i])==libusb_get_device_address(usb_selected)) { selected=devices[i]; break; }
  if(!selected) throw std::runtime_error("no UVC device at "+target);
  int rc=libusb_open(usb_selected,&p.restore_handle);
  if(rc<0) throw std::runtime_error(std::string("libusb open: ")+libusb_error_name(rc));
  libusb_config_descriptor * config=nullptr;
  rc=libusb_get_active_config_descriptor(usb_selected,&config);
  if(rc<0) throw std::runtime_error("cannot read USB configuration");
  struct ConfigGuard { libusb_config_descriptor * config; ~ConfigGuard(){libusb_free_config_descriptor(config);} } cg{config};
  for(int i=0;i<config->bNumInterfaces;++i) {
    const auto & iface=config->interface[i];
    if(!iface.num_altsetting) continue;
    const auto & desc=iface.altsetting[0];
    if(desc.bInterfaceClass==14 && (desc.bInterfaceSubClass==1 || desc.bInterfaceSubClass==2)) {
      int active=libusb_kernel_driver_active(p.restore_handle,desc.bInterfaceNumber);
      if(active<0) throw std::runtime_error("cannot inspect original UVC driver binding");
      p.original_drivers.emplace_back(desc.bInterfaceNumber,active==1);
    }
  }
  uvc_check(uvc_open(selected,&p.handle),"uvc_open");
  uvc_stream_ctrl_t ctrl = probe_mjpeg_stream_ctrl(p.handle, target, o.width, o.height, o.fps);
  if(!ctrl.dwFrameInterval || std::abs(1e7/ctrl.dwFrameInterval-o.fps)>std::max(.05,o.fps*.01))
    throw std::runtime_error("UVC frame rate differs from requested mode");
  bool exact_geometry=false;
  for(auto * format=uvc_get_format_descs(p.handle);format;format=format->next) {
    if(format->bFormatIndex!=ctrl.bFormatIndex) continue;
    for(auto * frame=format->frame_descs;frame;frame=frame->next)
      if(frame->bFrameIndex==ctrl.bFrameIndex && frame->wWidth==o.width && frame->wHeight==o.height)
        exact_geometry=true;
  }
  if(!exact_geometry) throw std::runtime_error("UVC negotiated a different geometry");
  const auto probe_payload=ctrl.dwMaxPayloadTransferSize;
  ctrl.dwMaxPayloadTransferSize=o.payload; p.stream_interface=ctrl.bInterfaceNumber;
  uvc_check(uvc_stream_open_ctrl(p.handle,&p.stream,&ctrl),"UVC Commit");
  if(o.exposure>=0) {
    uvc_check(uvc_set_ae_mode(p.handle,1),"uvc_set_ae_mode(manual)");
    uvc_check(uvc_set_exposure_abs(p.handle,static_cast<uint32_t>(o.exposure)),"uvc_set_exposure_abs");
  }
  if(o.gamma>=0) uvc_check(uvc_set_gamma(p.handle,static_cast<uint16_t>(o.gamma)),"uvc_set_gamma");
  if(o.gain>=0) uvc_check(uvc_set_gain(p.handle,static_cast<uint16_t>(o.gain)),"uvc_set_gain");
  if(o.white_balance_temp>=0) {
    uvc_check(uvc_set_white_balance_temperature_auto(p.handle,0),"uvc_set_white_balance_temperature_auto(manual)");
    uvc_check(uvc_set_white_balance_temperature(p.handle,static_cast<uint16_t>(o.white_balance_temp)),"uvc_set_white_balance_temperature");
  } else {
    uvc_check(uvc_set_white_balance_temperature_auto(p.handle,1),"uvc_set_white_balance_temperature_auto(auto)");
  }

  uint8_t rb_ae=0, rb_wb_auto=0; uint32_t rb_exp=0; uint16_t rb_gamma=0, rb_gain=0, rb_wb_temp=0;
  const bool has_ae=(uvc_get_ae_mode(p.handle,&rb_ae,UVC_GET_CUR)==UVC_SUCCESS);
  const bool has_exp=(uvc_get_exposure_abs(p.handle,&rb_exp,UVC_GET_CUR)==UVC_SUCCESS);
  const bool has_gam=(uvc_get_gamma(p.handle,&rb_gamma,UVC_GET_CUR)==UVC_SUCCESS);
  const bool has_gain=(uvc_get_gain(p.handle,&rb_gain,UVC_GET_CUR)==UVC_SUCCESS);
  const bool has_wb_auto=(uvc_get_white_balance_temperature_auto(p.handle,&rb_wb_auto,UVC_GET_CUR)==UVC_SUCCESS);
  const bool has_wb_temp=(uvc_get_white_balance_temperature(p.handle,&rb_wb_temp,UVC_GET_CUR)==UVC_SUCCESS);

  // The deployed DECXIN cameras advertise UVC 1.00. Keep the raw GET_CUR result in
  // logs; no claim is made that firmware accepted the smaller payload value.
  unsigned char accepted[48]{};
  const uint16_t spec=uvc_get_spec_version(p.handle);
  const uint16_t control_size=spec>=0x0150 ? 48 : (spec>=0x0110 ? 34 : 26);
  rc=libusb_control_transfer(uvc_get_libusb_handle(p.handle),0xa1,0x81,2<<8,p.stream_interface,
                            accepted,control_size,1000);
  auto le32=[](const unsigned char * b){return uint32_t(b[0])|(uint32_t(b[1])<<8)|(uint32_t(b[2])<<16)|(uint32_t(b[3])<<24);};
  std::clog<<target<<" MJPEG "<<o.width<<'x'<<o.height<<" @ "<<o.fps
           <<" probe_payload="<<probe_payload<<" host_payload="<<o.payload
           <<" commit_readback_bytes="<<rc;
  if(rc>=26) std::clog<<" commit_payload="<<le32(accepted+22);
  if(has_ae) std::clog<<" ae="<<int(rb_ae);
  if(has_exp) std::clog<<" exp="<<rb_exp;
  if(has_gam) std::clog<<" gamma="<<rb_gamma;
  if(has_gain) std::clog<<" gain="<<rb_gain;
  if(has_wb_auto) std::clog<<" wb_auto="<<int(rb_wb_auto);
  if(has_wb_temp) std::clog<<" wb_temp="<<rb_wb_temp;
  std::clog<<'\n';
}
UvcCapture::~UvcCapture() = default;
void UvcCapture::start() {
  auto & p=*impl_;
  if(p.started) return;
  p.accepting=true; p.last_frame=now_ns();
  const int rc=uvc_stream_start(p.stream,Impl::callback,&p,0);
  if(rc<0) { p.accepting=false; uvc_check(rc,"uvc_stream_start"); }
  p.started=true;
  unsigned char alternate=0;
  const int queried=libusb_control_transfer(uvc_get_libusb_handle(p.handle),0x81,0x0a,0,
                                           p.stream_interface,&alternate,1,1000);
  if(queried!=1) throw std::runtime_error("cannot read actual UVC alternate setting");
  libusb_config_descriptor * config=nullptr;
  if(libusb_get_active_config_descriptor(libusb_get_device(p.restore_handle),&config)<0)
    throw std::runtime_error("cannot inspect selected endpoint");
  uint32_t capacity=0;
  for(int i=0;i<config->bNumInterfaces;++i) for(int j=0;j<config->interface[i].num_altsetting;++j) {
    const auto & desc=config->interface[i].altsetting[j];
    if(desc.bInterfaceNumber!=p.stream_interface || desc.bAlternateSetting!=alternate) continue;
    for(int k=0;k<desc.bNumEndpoints;++k) {
      const auto & ep=desc.endpoint[k];
      if((ep.bEndpointAddress&LIBUSB_ENDPOINT_DIR_MASK)==LIBUSB_ENDPOINT_IN &&
         (ep.bmAttributes&LIBUSB_TRANSFER_TYPE_MASK)==LIBUSB_TRANSFER_TYPE_ISOCHRONOUS) {
        capacity=(ep.wMaxPacketSize&0x7ff)*(1+((ep.wMaxPacketSize>>11)&3));
        if(ep.bInterval!=1) capacity=0; // this adapter targets high-speed 125-us intervals
      }
    }
  }
  libusb_free_config_descriptor(config);
  std::clog<<usb_target_label(p.options.serial,p.options.usb_port)<<" actual_alternate="<<int(alternate)<<" bytes_per_microframe="<<capacity<<'\n';
  if(capacity!=p.options.payload) throw std::runtime_error("host endpoint differs from configured small payload");
}
bool UvcCapture::read(JpegFrame & frame) {
  auto & p=*impl_;
  const bool ready=p.pending.pop(frame,std::chrono::milliseconds(100));
  { std::lock_guard<std::mutex> lock(p.mutex); if(!p.failure.empty()) throw std::runtime_error(p.failure); }
  if(!ready && p.accepting && now_ns()-p.last_frame>3000000000LL) throw std::runtime_error("libuvc no frame for 3 seconds");
  return ready;
}
void UvcCapture::stop() { impl_->stop(); }
std::string UvcCapture::close() { return impl_->close(); }
}
