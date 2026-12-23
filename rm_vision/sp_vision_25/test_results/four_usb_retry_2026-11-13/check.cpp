#include "usbcamera.hpp"
#include <opencv2/imgcodecs.hpp>
#include <chrono>
#include <array>
#include <vector>
#include <fstream>
#include <iostream>
struct Row {double received,age;uint64_t seq;};
int main(int argc,char**argv){
 if(argc!=3)return 2;
 using Clock=std::chrono::steady_clock;
 const std::vector<std::string> keys={"video0","video2","video4","video6"};
 std::array<std::vector<Row>,4> rows;for(auto&r:rows)r.reserve(2000);
 std::array<bool,4> saved{};int result=1;double stop_ms=-1;
 try{
  io::USBCameraGroup group(keys,argv[1]);auto begin=Clock::now();
  while(std::chrono::duration<double>(Clock::now()-begin).count()<130){
   for(size_t i=0;i<4;i++){
    sp_camera::Frame frame;auto status=group.at(i).read_frame(frame);
    if(status==sp_camera::ReadStatus::error)throw std::runtime_error(group.at(i).error());
    if(status==sp_camera::ReadStatus::stopped)throw std::runtime_error("camera stopped "+keys[i]);
    if(status!=sp_camera::ReadStatus::frame)continue;
    auto now=Clock::now();
    if(frame.bgr.cols!=1600||frame.bgr.rows!=1300||frame.bgr.type()!=CV_8UC3||!frame.owner)throw std::runtime_error("invalid BGR frame");
    if(rows[i].size()>=2000)throw std::runtime_error("bounded metrics capacity exceeded");
    rows[i].push_back({std::chrono::duration<double>(now-begin).count(),std::chrono::duration<double,std::milli>(now-frame.timestamp).count(),frame.sequence});
    if(!saved[i]){if(!cv::imwrite(std::string(argv[2])+"/port"+std::to_string(i+1)+".png",frame.bgr))throw std::runtime_error("sample save failed");saved[i]=true;}
   }
  }
  auto stopped=Clock::now();group.stop();stop_ms=std::chrono::duration<double,std::milli>(Clock::now()-stopped).count();
  if(!group.error().empty())throw std::runtime_error(group.error());
  result=0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';}
 for(size_t i=0;i<4;i++){
  std::ofstream f(std::string(argv[2])+"/port"+std::to_string(i+1)+".csv");f.precision(12);f<<"received_s,sequence,host_complete_to_consumer_ms\n";
  for(auto&r:rows[i])f<<r.received<<','<<r.seq<<','<<r.age<<'\n';
  if(rows[i].empty())result=1;
 }
 std::ofstream f(std::string(argv[2])+"/program_result.json");f<<"{\"exit_code\":"<<result<<",\"stop_ms\":"<<stop_ms<<"}\n";
 return result;
}
