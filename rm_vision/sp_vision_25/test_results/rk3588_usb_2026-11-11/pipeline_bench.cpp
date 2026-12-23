#include "v4l2_capture.hpp"
#include "decoder.hpp"
#include "bench_metrics.hpp"
#include <opencv2/imgcodecs.hpp>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

namespace bench { thread_local DecodeMetrics decode; thread_local CaptureMetrics capture; }
using Clock=std::chrono::steady_clock;
static int64_t ns(Clock::time_point t) { return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count(); }
static volatile std::sig_atomic_t interrupted=0;
static void interrupt(int) { interrupted=1; }

// Single bounded latest-frame slot. Replacement is counted at the producer.
template<class T> struct Slot {
  std::mutex mutex; std::condition_variable cv; std::optional<T> value; bool closed=false;
  bool push(T item) {
    std::lock_guard<std::mutex> lock(mutex);
    if (closed) return false;
    const bool replaced=value.has_value(); value=std::move(item); cv.notify_one(); return replaced;
  }
  bool pop(T & item, std::chrono::milliseconds wait) {
    std::unique_lock<std::mutex> lock(mutex);
    cv.wait_for(lock,wait,[&]{return closed||value.has_value();});
    if (!value) return false;
    item=std::move(*value); value.reset(); return true;
  }
  void close() { std::lock_guard<std::mutex> lock(mutex); closed=true; value.reset(); cv.notify_all(); }
};
struct BgrFrame {
  std::shared_ptr<const sp_camera::Buffer> owner; Clock::time_point timestamp;
  uint64_t sequence=0; uint32_t stride=0;
};
struct Camera {
  std::string device, id, error;
  Slot<sp_camera::JpegFrame> pending; Slot<BgrFrame> output;
  std::thread capture_thread, decode_thread;
  std::atomic<uint64_t> captured{0}, decoded{0}, consumed{0}, pending_overwrites{0}, output_overwrites{0};
  uint64_t stale_before=0, stale_after=0, stale_consumer=0, pool_empty=0, invalid=0, error_buffers=0, empty_buffers=0;
  int64_t capture_stop_ns=0, decoder_stop_ns=0;
};

int main(int argc,char **argv) {
  if(argc<8) { std::cerr<<"usage: pipeline_bench BACKEND SECONDS FPS WIDTH HEIGHT OUTDIR DEVICE...\n"; return 2; }
  const std::string backend=argv[1]; const double seconds=std::stod(argv[2]),fps=std::stod(argv[3]);
  const uint32_t width=std::stoul(argv[4]),height=std::stoul(argv[5]);
  if((backend!="none"&&backend!="mpp"&&backend!="software")||seconds<=10||fps<=0||!width||!height) return 2;
  const std::filesystem::path outdir=argv[6]; std::filesystem::create_directories(outdir);
  std::signal(SIGINT,interrupt); std::signal(SIGTERM,interrupt);
  std::atomic<bool> quit{false};
  std::mutex start_mutex,error_mutex; std::condition_variable start_cv;
  size_t ready=0; bool started=false;
  Clock::time_point start,deadline;
  std::vector<std::unique_ptr<Camera>> cameras;
  auto fail=[&](Camera & c,const std::exception &e) {
    { std::lock_guard<std::mutex> lock(error_mutex); c.error=e.what(); std::cerr<<c.device<<": "<<e.what()<<'\n'; }
    quit=true; for(auto & cam:cameras) { cam->pending.close();cam->output.close(); }
    start_cv.notify_all();
  };
  for(int i=7;i<argc;++i) { auto c=std::make_unique<Camera>();c->device=argv[i];c->id="cam"+std::to_string(i-7);cameras.push_back(std::move(c)); }
  for(auto & ptr:cameras) {
    auto *c=ptr.get();
    c->capture_thread=std::thread([&,c] {
      try {
        sp_camera::CaptureOptions options; options.device=c->device;options.width=width;options.height=height;options.fps=fps;
        sp_camera::V4l2Capture capture(options);
        std::ofstream csv(outdir/(c->id+"_capture.csv"));
        if(!csv) throw std::runtime_error("cannot open capture CSV");
        csv<<"sequence,timestamp_ns,timestamp_source,raw_v4l2_timestamp_us,v4l2_flags,host_dequeue_ns,bytesused,pending_overwrites\n";
        { std::unique_lock<std::mutex> lock(start_mutex);++ready;start_cv.notify_all();start_cv.wait(lock,[&]{return started||quit;}); }
        auto last=Clock::now();
        while(!quit&&Clock::now()<deadline) {
          sp_camera::JpegFrame frame;
          if(!capture.read(frame)) {
            if(Clock::now()-last>std::chrono::seconds(2)) throw std::runtime_error("no complete MJPEG frame for 2 seconds (benchmark timeout)");
            continue;
          }
          last=Clock::now();++c->captured;
          csv<<frame.sequence<<','<<ns(frame.timestamp)<<','<<frame.timestamp_source<<','<<bench::capture.raw_timestamp_us<<','
             <<bench::capture.flags<<','<<ns(last)<<','<<frame.bytes.size()<<','<<c->pending_overwrites.load()<<'\n';
          if(backend!="none"&&c->pending.push(std::move(frame))) ++c->pending_overwrites;
        }
        c->error_buffers=bench::capture.error_buffers;c->empty_buffers=bench::capture.empty_buffers;
      } catch(const std::exception&e) {fail(*c,e);}
      c->capture_stop_ns=ns(Clock::now());c->pending.close();
    });
    if(backend!="none") c->decode_thread=std::thread([&,c] {
      try {
        sp_camera::DecoderOptions options;options.width=width;options.height=height;
        auto decoder=sp_camera::make_decoder(backend,options);
        std::ofstream csv(outdir/(c->id+"_decode.csv"));
        if(!csv) throw std::runtime_error("cannot open decode CSV");
        csv<<"sequence,start_ns,end_ns,total_us,mpp_us,rga_us,success,pool_empty,invalid,age_us\n";
        {std::unique_lock<std::mutex>lock(start_mutex);++ready;start_cv.notify_all();start_cv.wait(lock,[&]{return started||quit;});}
        bool sampled=false;
        while(!quit&&Clock::now()<deadline) {
          sp_camera::JpegFrame jpeg;
          if(!c->pending.pop(jpeg,std::chrono::milliseconds(100)))continue;
          const auto begin=Clock::now();
          if(begin-jpeg.timestamp>std::chrono::milliseconds(200)) {++c->stale_before;continue;}
          bench::decode={};uint32_t stride=0;
          auto owner=decoder->decode(jpeg.bytes,width,height,stride);
          const auto end=Clock::now();const auto age=std::chrono::duration_cast<std::chrono::microseconds>(end-jpeg.timestamp).count();
          csv<<jpeg.sequence<<','<<ns(begin)<<','<<ns(end)<<','<<std::chrono::duration_cast<std::chrono::microseconds>(end-begin).count()
             <<','<<bench::decode.mpp_us<<','<<bench::decode.rga_us<<','<<bool(owner)<<','<<bench::decode.pool_empty<<','<<bench::decode.invalid<<','<<age<<'\n';
          c->pool_empty+=bench::decode.pool_empty;c->invalid+=bench::decode.invalid;
          if(!owner)continue;
          ++c->decoded;
          if(stride<width*3||owner->size()<size_t(stride)*height)throw std::runtime_error("invalid BGR bounds");
          if(!sampled) {
            std::ofstream jpg(outdir/(c->id+".jpg"),std::ios::binary);jpg.write(reinterpret_cast<const char*>(jpeg.bytes.data()),jpeg.bytes.size());
            cv::Mat bgr(height,width,CV_8UC3,const_cast<uint8_t*>(owner->data()),stride);
            if(!cv::imwrite((outdir/(c->id+".png")).string(),bgr))throw std::runtime_error("sample PNG write failed");
            sampled=true;
          }
          if(Clock::now()-jpeg.timestamp>std::chrono::milliseconds(200)) {++c->stale_after;continue;}
          if(c->output.push(BgrFrame{std::move(owner),jpeg.timestamp,jpeg.sequence,stride}))++c->output_overwrites;
        }
        decoder.reset();
      }catch(const std::exception&e){fail(*c,e);}
      c->decoder_stop_ns=ns(Clock::now());c->output.close();
    });
  }
  {
    std::unique_lock<std::mutex>lock(start_mutex);
    if(!start_cv.wait_for(lock,std::chrono::seconds(15),[&]{return ready==cameras.size()*(backend=="none"?1:2)||quit;})) {quit=true;std::cerr<<"benchmark initialization timeout\n";}
    start=Clock::now();deadline=start+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));started=true;
  }
  start_cv.notify_all();
  std::ofstream consumed(outdir/"consumer.csv");consumed<<"camera,sequence,consume_ns,timestamp_ns,age_us,stale\n";
  while(!quit&&!interrupted&&Clock::now()<deadline) {
    if(backend=="none") {std::this_thread::sleep_for(std::chrono::milliseconds(10));continue;}
    for(auto & c:cameras) {
      BgrFrame frame;if(!c->output.pop(frame,std::chrono::milliseconds(1)))continue;
      const auto now=Clock::now();const auto age=std::chrono::duration_cast<std::chrono::microseconds>(now-frame.timestamp).count();
      const bool stale=age>200000||age<0;if(stale)++c->stale_consumer;else ++c->consumed;
      consumed<<c->id<<','<<frame.sequence<<','<<ns(now)<<','<<ns(frame.timestamp)<<','<<age<<','<<stale<<'\n';
    }
  }
  const auto stopping=Clock::now();quit=true;
  for(auto & c:cameras){c->pending.close();c->output.close();}
  for(auto & c:cameras){c->capture_thread.join();if(c->decode_thread.joinable())c->decode_thread.join();}
  std::ofstream summary(outdir/"counters.csv");
  summary<<"camera,device,captured,decoded,consumed,pending_overwrites,output_overwrites,stale_before,stale_after,stale_consumer,pool_empty,invalid,error_buffers,empty_buffers,error\n";
  bool ok=true;
  for(auto & c:cameras) {
    summary<<c->id<<','<<c->device<<','<<c->captured<<','<<c->decoded<<','<<c->consumed<<','<<c->pending_overwrites<<','<<c->output_overwrites<<','
      <<c->stale_before<<','<<c->stale_after<<','<<c->stale_consumer<<','<<c->pool_empty<<','<<c->invalid<<','<<c->error_buffers<<','<<c->empty_buffers<<','<<c->error<<'\n';
    if(!c->error.empty()||!c->captured||(backend!="none"&&!c->consumed))ok=false;
  }
  std::ofstream timing(outdir/"timing.txt");timing<<"start_monotonic_ns="<<ns(start)<<"\nstop_requested_ns="<<ns(stopping)<<"\nexit_ns="<<ns(Clock::now())<<"\nshutdown_us="<<std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-stopping).count()<<'\n';
  return ok?0:1;
}
