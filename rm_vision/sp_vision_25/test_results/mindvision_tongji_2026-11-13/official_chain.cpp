
#include "io/camera.hpp"
#include <opencv2/imgcodecs.hpp>
#include <fstream>
#include <iostream>
#include <vector>
#include <chrono>
struct Row{double received_s,timestamp_s,age_ms;int width,height;double mean;};
int main(int argc,char**argv){
 if(argc!=4)return 2;
 const double duration=std::stod(argv[3]);
 std::vector<Row> rows;rows.reserve(50000);
 std::ofstream live(std::string(argv[2])+"/live_frames.csv");live.precision(12);live<<"received_s,driver_host_timestamp_s,host_buffer_to_consumer_ms,width,height,mean_blue\n";live.flush();
 try{
  {io::Camera camera(argv[1]);auto start=std::chrono::steady_clock::now();bool sample=false;
   while(true){
    cv::Mat img;std::chrono::steady_clock::time_point timestamp;
    camera.read(img,timestamp);auto now=std::chrono::steady_clock::now();
    double elapsed=std::chrono::duration<double>(now-start).count();
    if(img.empty()||img.type()!=CV_8UC3)throw std::runtime_error("invalid BGR image");
    if(rows.size()>=50000)throw std::runtime_error("bounded metric capacity exhausted");
    rows.push_back({elapsed,std::chrono::duration<double>(timestamp.time_since_epoch()).count(),std::chrono::duration<double,std::milli>(now-timestamp).count(),img.cols,img.rows,cv::mean(img)[0]});
    auto&r=rows.back();live<<r.received_s<<','<<r.timestamp_s<<','<<r.age_ms<<','<<r.width<<','<<r.height<<','<<r.mean<<'\n';if(rows.size()%10==0)live.flush();
    if(!sample){if(!cv::imwrite(std::string(argv[2])+"/sample.png",img))throw std::runtime_error("save failed");sample=true;}
    if(elapsed>=duration)break;
   }
  }
  std::ofstream f(std::string(argv[2])+"/frames.csv");f.precision(12);f<<"received_s,driver_host_timestamp_s,host_buffer_to_consumer_ms,width,height,mean_blue\n";
  for(auto&r:rows)f<<r.received_s<<','<<r.timestamp_s<<','<<r.age_ms<<','<<r.width<<','<<r.height<<','<<r.mean<<'\n';
  std::cout<<"DONE frames="<<rows.size()<<std::endl;return rows.size()>1?0:3;
 }catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 1;}
}
