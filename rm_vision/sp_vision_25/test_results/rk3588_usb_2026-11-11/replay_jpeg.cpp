#include "decoder.hpp"
#include "bench_metrics.hpp"
#include <opencv2/imgcodecs.hpp>
#include <fstream>
#include <iostream>
#include <iterator>
namespace bench { thread_local DecodeMetrics decode; thread_local CaptureMetrics capture; }
int main(int argc,char**argv) {
  if(argc!=4)return 2;
  try {
    std::ifstream input(argv[2],std::ios::binary);
    if(!input)throw std::runtime_error("cannot read JPEG");
    std::vector<uint8_t>jpeg((std::istreambuf_iterator<char>(input)),{});
    auto reference=cv::imdecode(jpeg,cv::IMREAD_COLOR);
    if(reference.empty())throw std::runtime_error("invalid JPEG");
    sp_camera::DecoderOptions options;options.width=reference.cols;options.height=reference.rows;
    auto decoder=sp_camera::make_decoder(argv[1],options);uint32_t stride=0;
    auto owner=decoder->decode(jpeg,options.width,options.height,stride);
    if(!owner)throw std::runtime_error("decoder returned no frame");
    if(stride<options.width*3||owner->size()<size_t(stride)*options.height)throw std::runtime_error("invalid output layout");
    cv::Mat bgr(options.height,options.width,CV_8UC3,const_cast<uint8_t*>(owner->data()),stride);
    if(!cv::imwrite(argv[3],bgr))throw std::runtime_error("PNG save failed");
    std::cout<<options.width<<'x'<<options.height<<" stride="<<stride<<" mpp_us="<<bench::decode.mpp_us<<" rga_us="<<bench::decode.rga_us<<'\n';
    return 0;
  }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
}
