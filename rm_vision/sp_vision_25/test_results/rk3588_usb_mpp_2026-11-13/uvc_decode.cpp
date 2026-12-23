// Experimental userspace UVC path: never report these bytes as V4L2 bytesused.
#include <libuvc/libuvc.h>
#include <libusb.h>
#include <opencv2/imgcodecs.hpp>
#include "decoder.hpp"
#include "bench_metrics.hpp"
#include <sys/syscall.h>
#include <unistd.h>
#include <time.h>
#include <atomic>
#include <chrono>
#include <climits>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>
using Clock=std::chrono::steady_clock;
namespace bench { thread_local DecodeMetrics decode; thread_local CaptureMetrics capture; }
static volatile std::sig_atomic_t quit=0;
static std::atomic<bool> callback_failed{false};
static void stop(int){quit=1;}
static int64_t ns(){return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();}
static uint32_t le32(unsigned char*p){return uint32_t(p[0])|(uint32_t(p[1])<<8)|(uint32_t(p[2])<<16)|(uint32_t(p[3])<<24);}
struct Camera{
 int port=0,address=0,width=0,height=0,start_result=-99;
 uvc_device_handle_t*handle=nullptr;uvc_stream_handle_t*stream=nullptr;
 std::ofstream csv,error_csv;std::filesystem::path dir;std::string error;
 std::atomic<uint64_t>frames{0},valid{0},invalid{0};std::atomic<int64_t>last{0};
 bool sampled=false;
 std::unique_ptr<sp_camera::Decoder> decoder;
 std::vector<uint8_t> jpeg;
 uint64_t pool_empty=0;
};
static void callback(uvc_frame_t*frame,void*user){
 auto&c=*static_cast<Camera*>(user);const auto arrived=ns();c.last=arrived;++c.frames;
 bool valid=false;int dw=0,dh=0;
 try{
  if(frame->data_bytes>8*1024*1024)throw std::runtime_error("JPEG exceeds configured input capacity");
  const auto*p=static_cast<const uint8_t*>(frame->data);
  const bool markers=frame->data_bytes>=4&&p[0]==0xff&&p[1]==0xd8&&p[frame->data_bytes-2]==0xff&&p[frame->data_bytes-1]==0xd9;
  if(!markers)throw std::runtime_error("incomplete JPEG markers");
  timespec mono{};
  if(clock_gettime(CLOCK_MONOTONIC,&mono)!=0)throw std::runtime_error("CLOCK_MONOTONIC unavailable");
  const int64_t complete=int64_t(frame->capture_time_finished.tv_sec)*1000000000+frame->capture_time_finished.tv_nsec;
  const int64_t monotonic_now=int64_t(mono.tv_sec)*1000000000+mono.tv_nsec;
  if(complete<=0||complete>monotonic_now)throw std::runtime_error("invalid libuvc completion timestamp");
  const auto complete_steady=ns()-(monotonic_now-complete);
  c.jpeg.assign(p,p+frame->data_bytes);
  bench::decode={};uint32_t stride=0;
  const auto decode_begin=ns();
  auto owner=c.decoder->decode(c.jpeg,c.width,c.height,stride);
  const auto decode_end=ns();
  c.pool_empty+=bench::decode.pool_empty;
  if(!owner)throw std::runtime_error(bench::decode.pool_empty?"BGR output pool exhausted":"decoder returned no BGR frame");
  if(stride<uint64_t(c.width)*3||owner->size()<uint64_t(stride)*c.height)throw std::runtime_error("invalid BGR stride or bounds");
  cv::Mat bgr(c.height,c.width,CV_8UC3,const_cast<uint8_t*>(owner->data()),stride);
  dw=bgr.cols;dh=bgr.rows;valid=dw==c.width&&dh==c.height;
  // The test consumer validates layout synchronously and retains the DMA lease.
  const auto consumed=ns();
  if(valid){
   ++c.valid;
   if(!c.sampled){
    std::ofstream jpeg(c.dir/("port"+std::to_string(c.port)+".jpg"),std::ios::binary);
    jpeg.write(static_cast<const char*>(frame->data),frame->data_bytes);
    if(!jpeg||!cv::imwrite((c.dir/("port"+std::to_string(c.port)+".png")).string(),bgr))throw std::runtime_error("cannot save sample");
    c.sampled=true;
   }
  }else ++c.invalid;
  c.csv<<frame->sequence<<','<<arrived<<','<<frame->data_bytes<<','<<frame->width<<','<<frame->height<<','<<dw<<','<<dh<<','<<valid
       <<','<<decode_begin<<','<<decode_end<<','<<(decode_end-decode_begin)/1000<<','<<bench::decode.mpp_us<<','<<bench::decode.rga_us
       <<','<<complete<<','<<complete_steady<<','<<consumed<<','<<(consumed-complete_steady)/1000<<','<<(consumed-arrived)/1000
       <<','<<syscall(SYS_gettid)<<','<<stride<<','<<bench::decode.pool_empty<<'\n';
  if(!c.csv)throw std::runtime_error("cannot write CSV");
 }catch(const std::exception&e){
  c.error=e.what();++c.invalid;callback_failed=true;
  c.error_csv<<frame->sequence<<','<<arrived<<','<<frame->data_bytes<<','<<e.what()<<'\n';c.error_csv.flush();
 }
}
int main(int argc,char**argv){
 if(argc<9){std::cerr<<"usage: uvc_decode BACKEND PAYLOAD SECONDS FPS WIDTH HEIGHT OUTDIR PORT...\n";return 2;}
 const std::string backend=argv[1];if(backend!="mpp"&&backend!="software")return 2;
 const unsigned payload=std::stoul(argv[2]);const double seconds=std::stod(argv[3]);const int fps=std::stoi(argv[4]);
 const int width=std::stoi(argv[5]),height=std::stoi(argv[6]);const std::filesystem::path out=argv[7];
 if(!payload||seconds<=0||fps<=0||width<=0||height<=0)return 2;
 std::filesystem::create_directories(out);std::signal(SIGINT,stop);std::signal(SIGTERM,stop);
 uvc_context_t*context=nullptr;uvc_device_t**devices=nullptr;std::vector<std::unique_ptr<Camera>>cameras;
 std::ofstream negotiation(out/"negotiation.csv");negotiation<<"port,address,stage,result,format,frame,interval_100ns,max_frame_bytes,max_payload_bytes\n";
 bool ok=true;
 try{
  int rc=uvc_init(&context,nullptr);if(rc<0)throw std::runtime_error(uvc_strerror(static_cast<uvc_error_t>(rc)));
  rc=uvc_get_device_list(context,&devices);if(rc<0)throw std::runtime_error("cannot enumerate UVC devices");
  for(int i=8;i<argc;++i){
   auto camera=std::make_unique<Camera>();auto&c=*camera;c.port=std::stoi(argv[i]);c.width=width;c.height=height;c.dir=out;
   std::ifstream address("/sys/bus/usb/devices/1-1.2."+std::to_string(c.port)+"/devnum");address>>c.address;
   if(!address)throw std::runtime_error("cannot resolve stable USB port");
   c.csv.open(out/("port"+std::to_string(c.port)+"_frames.csv"));
   if(!c.csv)throw std::runtime_error("cannot create CSV");
   c.error_csv.open(out/("port"+std::to_string(c.port)+"_errors.csv"));
   if(!c.error_csv)throw std::runtime_error("cannot create error CSV");
   c.error_csv<<"sequence,host_callback_ns,jpeg_frame_bytes,error\n";
   c.csv<<"sequence,host_callback_ns,jpeg_frame_bytes,reported_width,reported_height,decoded_width,decoded_height,valid,decode_start_ns,decode_end_ns,decode_total_us,mpp_us,rga_us,libuvc_complete_monotonic_ns,complete_steady_ns,consume_ns,consumer_age_us,callback_to_consume_us,thread_tid,bgr_stride,pool_empty\n";
   cameras.push_back(std::move(camera));
   sp_camera::DecoderOptions options;options.width=width;options.height=height;
   c.decoder=sp_camera::make_decoder(backend,options);
   std::cout<<"port="<<c.port<<" decoder="<<c.decoder.get()<<" backend="<<backend<<'\n';
   uvc_device_t*device=nullptr;
   for(size_t j=0;devices[j];++j)if(uvc_get_bus_number(devices[j])==1&&uvc_get_device_address(devices[j])==c.address){device=devices[j];break;}
   if(!device)throw std::runtime_error("requested UVC camera not found");
   rc=uvc_open(device,&c.handle);if(rc<0)throw std::runtime_error("uvc_open: "+std::string(uvc_strerror(static_cast<uvc_error_t>(rc))));
   uvc_stream_ctrl_t ctrl{};rc=uvc_get_stream_ctrl_format_size(c.handle,&ctrl,UVC_FRAME_FORMAT_MJPEG,width,height,fps);
   negotiation<<c.port<<','<<c.address<<",probe,"<<rc<<','<<int(ctrl.bFormatIndex)<<','<<int(ctrl.bFrameIndex)<<','<<ctrl.dwFrameInterval<<','<<ctrl.dwMaxVideoFrameSize<<','<<ctrl.dwMaxPayloadTransferSize<<'\n';
   if(rc<0)throw std::runtime_error("cannot negotiate exact requested MJPEG mode");
   ctrl.dwMaxPayloadTransferSize=payload;
   rc=uvc_stream_open_ctrl(c.handle,&c.stream,&ctrl);
   negotiation<<c.port<<','<<c.address<<",commit_requested,"<<rc<<','<<int(ctrl.bFormatIndex)<<','<<int(ctrl.bFrameIndex)<<','<<ctrl.dwFrameInterval<<','<<ctrl.dwMaxVideoFrameSize<<','<<ctrl.dwMaxPayloadTransferSize<<'\n';
   if(rc<0){c.error="commit failed";ok=false;continue;}
   unsigned char accepted[26]{};
   const int readback=libusb_control_transfer(uvc_get_libusb_handle(c.handle),0xa1,0x81,2<<8,1,accepted,26,1000);
   negotiation<<c.port<<','<<c.address<<",commit_readback,"<<readback<<','<<int(accepted[2])<<','<<int(accepted[3])<<','<<le32(accepted+4)<<','<<le32(accepted+18)<<','<<le32(accepted+22)<<'\n';
  }
  for(auto&c:cameras)if(c->stream){c->last=ns();c->start_result=uvc_stream_start(c->stream,callback,c.get(),0);std::cout<<"port="<<c->port<<" start_result="<<c->start_result<<'\n';if(c->start_result<0){c->error="stream start failed: "+std::string(uvc_strerror(static_cast<uvc_error_t>(c->start_result)));ok=false;}}
  const auto start=Clock::now();
  std::ofstream timing(out/"timing.txt");timing<<"start_monotonic_ns="<<ns()<<'\n';
  while(!quit&&!callback_failed&&Clock::now()-start<std::chrono::duration<double>(seconds)){
   for(auto&c:cameras)if(c->start_result==0&&ns()-c->last>3000000000LL){std::cerr<<"port="<<c->port<<" no frame for 3 seconds\n";ok=false;quit=1;}
   std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';ok=false;}
 const auto stop_ns=ns();
 std::ofstream lifecycle(out/"lifecycle.csv");lifecycle<<"stage,port,monotonic_ns\n";
 lifecycle<<"stop_requested,all,"<<stop_ns<<'\n';
 // Stop every producer before interface release can rebind kernel drivers.
 for(auto&c:cameras)if(c->stream&&c->start_result==0){uvc_stream_stop(c->stream);lifecycle<<"stream_stopped,"<<c->port<<','<<ns()<<'\n';}
 for(auto&c:cameras){if(c->stream){uvc_stream_close(c->stream);c->stream=nullptr;}if(c->handle){uvc_close(c->handle);c->handle=nullptr;}c->decoder.reset();lifecycle<<"closed,"<<c->port<<','<<ns()<<'\n';}
 if(devices)uvc_free_device_list(devices,1);if(context)uvc_exit(context);
 std::ofstream counters(out/"counters.csv");counters<<"port,frames,valid,invalid,pool_empty,start_result,error\n";
 for(auto&c:cameras){counters<<c->port<<','<<c->frames<<','<<c->valid<<','<<c->invalid<<','<<c->pool_empty<<','<<c->start_result<<','<<c->error<<'\n';if(!c->valid||c->invalid||!c->error.empty())ok=false;std::cout<<"port="<<c->port<<" frames="<<c->frames<<" valid="<<c->valid<<" invalid="<<c->invalid<<'\n';}
 std::cout<<"shutdown_us="<<(ns()-stop_ns)/1000<<'\n';
 return ok?0:1;
}
