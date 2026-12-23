#include "v4l2_capture.hpp"
#include "decoder.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/core.hpp>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using Clock = std::chrono::steady_clock;
static int64_t ns(Clock::time_point t) {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
}

struct Result { std::string error; uint64_t frames=0, decoded=0; };

int main(int argc, char ** argv) {
  if (argc < 8) {
    std::cerr << "usage: camera_bench BACKEND(none|software|mpp) SECONDS FPS WIDTH HEIGHT OUTDIR DEVICE...\n";
    return 2;
  }
  const std::string backend=argv[1];
  if (backend!="none" && backend!="software" && backend!="mpp") return 2;
  const double seconds=std::stod(argv[2]), fps=std::stod(argv[3]);
  const unsigned width=std::stoul(argv[4]), height=std::stoul(argv[5]);
  const std::filesystem::path outdir=argv[6];
  if (seconds<=0 || fps<=0 || width==0 || height==0) return 2;
  std::filesystem::create_directories(outdir);
  std::vector<Result> results(argc-7);
  std::vector<std::thread> workers;
  std::atomic<unsigned> ready{0};
  std::atomic<bool> start{false};
  for (int i=7; i<argc; ++i) {
    workers.emplace_back([&,i] {
      const int index=i-7;
      const std::string id="cam"+std::to_string(index);
      try {
        sp_camera::CaptureOptions capture_options;
        capture_options.device=argv[i]; capture_options.fps=fps;
        capture_options.width=width; capture_options.height=height;
        sp_camera::V4l2Capture capture(capture_options);
        std::unique_ptr<sp_camera::Decoder> decoder;
        if (backend!="none") {
          sp_camera::DecoderOptions options;
          options.width=width; options.height=height;
          decoder=sp_camera::make_decoder(backend,options);
        }
        std::ofstream csv(outdir/(id+".csv"));
        if (!csv) throw std::runtime_error("cannot create CSV");
        csv << "device,sequence,v4l2_timestamp_ns,timestamp_source,host_dequeue_ns,bytesused,decode_us,consumer_age_us,decoded\n";
        ++ready;
        while (!start) std::this_thread::yield();
        const auto deadline=Clock::now()+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
        bool sampled=false;
        while (Clock::now()<deadline) {
          sp_camera::JpegFrame frame;
          if (!capture.read(frame)) continue;
          const auto dequeued=Clock::now();
          ++results[index].frames;
          bool decoded=false;
          int64_t decode_us=0, age_us=0;
          std::shared_ptr<const sp_camera::Buffer> owner;
          uint32_t stride=0;
          if (decoder) {
            const auto begin=Clock::now();
            owner=decoder->decode(frame.bytes,width,height,stride);
            const auto end=Clock::now();
            decode_us=std::chrono::duration_cast<std::chrono::microseconds>(end-begin).count();
            age_us=std::chrono::duration_cast<std::chrono::microseconds>(end-frame.timestamp).count();
            decoded=bool(owner);
            if (decoded) ++results[index].decoded;
          }
          csv << argv[i] << ',' << frame.sequence << ',' << ns(frame.timestamp) << ','
              << frame.timestamp_source << ',' << ns(dequeued) << ',' << frame.bytes.size()
              << ',' << decode_us << ',' << age_us << ',' << decoded << '\n';
          if (!sampled && decoded) {
            std::ofstream jpeg(outdir/(id+".jpg"),std::ios::binary);
            jpeg.write(reinterpret_cast<const char *>(frame.bytes.data()),frame.bytes.size());
            if (owner && stride>=width*3 && owner->size()>=size_t(stride)*height) {
              cv::Mat bgr(height,width,CV_8UC3,const_cast<uint8_t *>(owner->data()),stride);
              cv::imwrite((outdir/(id+".png")).string(),bgr);
            }
            sampled=true;
          }
        }
      } catch (const std::exception & e) { results[index].error=e.what(); ++ready; }
    });
  }
  const auto init_deadline=Clock::now()+std::chrono::seconds(15);
  while (ready.load()<workers.size() && Clock::now()<init_deadline) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  start=true;
  for (auto & worker: workers) worker.join();
  bool ok=true;
  for (size_t i=0; i<results.size(); ++i) {
    std::cout << "cam" << i << " frames=" << results[i].frames << " decoded=" << results[i].decoded
              << " error=" << results[i].error << '\n';
    if (!results[i].error.empty() || results[i].frames==0 || (backend!="none" && results[i].decoded==0)) ok=false;
  }
  return ok ? 0 : 1;
}
