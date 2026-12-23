// Experimental userspace UVC path: never report these bytes as V4L2 bytesused.
#include <libuvc/libuvc.h>
#include <libusb.h>
#include <opencv2/imgcodecs.hpp>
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
static volatile std::sig_atomic_t quit=0;
static std::atomic<bool> callback_failed{false};
static void stop(int){quit=1;}
static int64_t ns(){return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();}
static uint32_t le32(unsigned char*p){return uint32_t(p[0])|(uint32_t(p[1])<<8)|(uint32_t(p[2])<<16)|(uint32_t(p[3])<<24);}
struct Camera{
 int port=0,address=0,width=0,height=0,start_result=-99;
 uvc_device_handle_t*handle=nullptr;uvc_stream_handle_t*stream=nullptr;
 std::ofstream csv;std::filesystem::path dir;std::string error;
 std::atomic<uint64_t>frames{0},valid{0},invalid{0};std::atomic<int64_t>last{0};
 bool sampled=false;
};
static void callback(uvc_frame_t*frame,void*user){
 auto&c=*static_cast<Camera*>(user);const auto arrived=ns();c.last=arrived;++c.frames;
 bool valid=false;int dw=0,dh=0;
 try{
  if(frame->data_bytes>size_t(INT_MAX))throw std::runtime_error("JPEG exceeds OpenCV bounds");
  const auto*p=static_cast<const uint8_t*>(frame->data);
  const bool markers=frame->data_bytes>=4&&p[0]==0xff&&p[1]==0xd8&&p[frame->data_bytes-2]==0xff&&p[frame->data_bytes-1]==0xd9;
  cv::Mat bgr;
  if(markers)bgr=cv::imdecode(cv::Mat(1,frame->data_bytes,CV_8UC1,frame->data),cv::IMREAD_COLOR);
  dw=bgr.cols;dh=bgr.rows;valid=markers&&dw==c.width&&dh==c.height;
  if(valid){
   ++c.valid;
   if(!c.sampled){
    std::ofstream jpeg(c.dir/("port"+std::to_string(c.port)+".jpg"),std::ios::binary);
    jpeg.write(static_cast<const char*>(frame->data),frame->data_bytes);
    if(!jpeg||!cv::imwrite((c.dir/("port"+std::to_string(c.port)+".png")).string(),bgr))throw std::runtime_error("cannot save sample");
    c.sampled=true;
   }
  }else ++c.invalid;
  c.csv<<frame->sequence<<','<<arrived<<','<<frame->data_bytes<<','<<frame->width<<','<<frame->height<<','<<dw<<','<<dh<<','<<valid<<','<<(ns()-arrived)/1000<<'\n';
  if(!c.csv)throw std::runtime_error("cannot write CSV");
 }catch(const std::exception&e){c.error=e.what();++c.invalid;callback_failed=true;}
}
int main(int argc,char**argv){
 if(argc<8){std::cerr<<"usage: uvc_bandwidth PAYLOAD SECONDS FPS WIDTH HEIGHT OUTDIR PORT...\n";return 2;}
 const unsigned payload=std::stoul(argv[1]);const double seconds=std::stod(argv[2]);const int fps=std::stoi(argv[3]);
 const int width=std::stoi(argv[4]),height=std::stoi(argv[5]);const std::filesystem::path out=argv[6];
 if(!payload||seconds<=0||fps<=0||width<=0||height<=0)return 2;
 std::filesystem::create_directories(out);std::signal(SIGINT,stop);std::signal(SIGTERM,stop);
 uvc_context_t*context=nullptr;uvc_device_t**devices=nullptr;std::vector<std::unique_ptr<Camera>>cameras;
 std::ofstream negotiation(out/"negotiation.csv");negotiation<<"port,address,stage,result,format,frame,interval_100ns,max_frame_bytes,max_payload_bytes\n";
 bool ok=true;
 try{
  int rc=uvc_init(&context,nullptr);if(rc<0)throw std::runtime_error(uvc_strerror(static_cast<uvc_error_t>(rc)));
  rc=uvc_get_device_list(context,&devices);if(rc<0)throw std::runtime_error("cannot enumerate UVC devices");
  for(int i=7;i<argc;++i){
   auto camera=std::make_unique<Camera>();auto&c=*camera;c.port=std::stoi(argv[i]);c.width=width;c.height=height;c.dir=out;
   std::ifstream address("/sys/bus/usb/devices/1-1.2."+std::to_string(c.port)+"/devnum");address>>c.address;
   if(!address)throw std::runtime_error("cannot resolve stable USB port");
   c.csv.open(out/("port"+std::to_string(c.port)+"_frames.csv"));
   if(!c.csv)throw std::runtime_error("cannot create CSV");
   c.csv<<"sequence,host_callback_ns,jpeg_frame_bytes,reported_width,reported_height,decoded_width,decoded_height,valid,validation_us\n";
   cameras.push_back(std::move(camera));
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
 for(auto&c:cameras){if(c->stream){if(c->start_result==0)uvc_stream_stop(c->stream);uvc_stream_close(c->stream);c->stream=nullptr;}if(c->handle){uvc_close(c->handle);c->handle=nullptr;}}
 if(devices)uvc_free_device_list(devices,1);if(context)uvc_exit(context);
 std::ofstream counters(out/"counters.csv");counters<<"port,frames,valid,invalid,start_result,error\n";
 for(auto&c:cameras){counters<<c->port<<','<<c->frames<<','<<c->valid<<','<<c->invalid<<','<<c->start_result<<','<<c->error<<'\n';if(!c->valid||c->invalid||!c->error.empty())ok=false;std::cout<<"port="<<c->port<<" frames="<<c->frames<<" valid="<<c->valid<<" invalid="<<c->invalid<<'\n';}
 std::cout<<"shutdown_us="<<(ns()-stop_ns)/1000<<'\n';
 return ok?0:1;
}
