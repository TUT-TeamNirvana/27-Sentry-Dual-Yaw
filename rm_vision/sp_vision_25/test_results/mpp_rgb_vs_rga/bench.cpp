#include "decoder.hpp"
#include "bench_metrics.hpp"
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <chrono>
#include <thread>
#include <atomic>
#include <fstream>
#include <iostream>
#include <iterator>
#include <array>
#include <sys/resource.h>
namespace bench {thread_local DecodeMetrics decode;thread_local CaptureMetrics capture;}
namespace sp_camera {std::unique_ptr<Decoder> make_mpp_decoder(const DecoderOptions&);std::unique_ptr<Decoder> make_rgb_decoder(const DecoderOptions&);}
using Clock=std::chrono::steady_clock;
struct Row{int index;double total,mpp,color;};
int main(int argc,char**argv){
 if(argc!=6)return 2;
 cv::setNumThreads(4);
 std::string backend=argv[1],out=argv[2],jpgdir=argv[3];int warm=std::stoi(argv[4]),seconds=std::stoi(argv[5]);
 if(backend!="rga"&&backend!="rgb")return 2;
 std::atomic<int> ready{0};std::atomic<bool> go{false},error{false};Clock::time_point start;
 std::array<std::thread,4> threads;std::array<std::vector<Row>,4> rows;
 for(int c=0;c<4;c++)threads[c]=std::thread([&,c]{
  try{
   std::ifstream f(jpgdir+"/port"+std::to_string(c+1)+".jpg",std::ios::binary);if(!f)throw std::runtime_error("JPEG missing");
   std::vector<uint8_t> jpeg((std::istreambuf_iterator<char>(f)),{});auto ref=cv::imdecode(jpeg,cv::IMREAD_COLOR);if(ref.empty())throw std::runtime_error("JPEG invalid");
   sp_camera::DecoderOptions opt;opt.width=ref.cols;opt.height=ref.rows;
   auto decoder=backend=="rga"?sp_camera::make_mpp_decoder(opt):sp_camera::make_rgb_decoder(opt);
   rows[c].reserve(seconds*10);ready++;
   while(!go.load())std::this_thread::yield();
   for(int i=0;i<(warm+seconds)*10&&!error;i++){
    std::this_thread::sleep_until(start+std::chrono::milliseconds(i*100));
    auto t=Clock::now();bench::decode={};uint32_t stride=0;
    auto frame=decoder->decode(jpeg,opt.width,opt.height,stride);
    auto done=Clock::now();if(!frame||stride<opt.width*3||frame->size()<size_t(stride)*opt.height)throw std::runtime_error("invalid BGR output");
    if(i==0){cv::Mat bgr(opt.height,opt.width,CV_8UC3,const_cast<uint8_t*>(frame->data()),stride);if(!cv::imwrite(out+"/port"+std::to_string(c+1)+".png",bgr))throw std::runtime_error("PNG failed");}
    if(i>=warm*10)rows[c].push_back({i-warm*10,std::chrono::duration<double,std::micro>(done-t).count(),double(bench::decode.mpp_us),double(bench::decode.rga_us)});
   }
  }catch(const std::exception&e){std::cerr<<"camera "<<c+1<<": "<<e.what()<<'\n';error=true;ready++;}
 });
 while(ready<4&&!error)std::this_thread::sleep_for(std::chrono::milliseconds(1));
 start=Clock::now()+std::chrono::milliseconds(100);go=true;
 rusage before{},after{};
 if(!error){std::this_thread::sleep_until(start+std::chrono::seconds(warm));getrusage(RUSAGE_SELF,&before);std::this_thread::sleep_until(start+std::chrono::seconds(warm+seconds));getrusage(RUSAGE_SELF,&after);}
 for(auto&t:threads)t.join();
 for(int c=0;c<4;c++){std::ofstream f(out+"/port"+std::to_string(c+1)+".csv");f<<"frame,total_us,mpp_us,color_us\n";for(auto&r:rows[c])f<<r.index<<','<<r.total<<','<<r.mpp<<','<<r.color<<'\n';if(rows[c].size()!=size_t(seconds*10))error=true;}
 auto cpu=[](const rusage&r){return r.ru_utime.tv_sec+r.ru_utime.tv_usec/1e6+r.ru_stime.tv_sec+r.ru_stime.tv_usec/1e6;};
 std::ofstream f(out+"/process.json");f<<"{\"cpu_percent_one_core\":"<<(cpu(after)-cpu(before))/seconds*100<<",\"opencv_threads\":"<<cv::getNumThreads()<<",\"formal_seconds\":"<<seconds<<",\"warmup_seconds\":"<<warm<<",\"failed\":"<<(error?"true":"false")<<"}\n";
 return error?1:0;
}
