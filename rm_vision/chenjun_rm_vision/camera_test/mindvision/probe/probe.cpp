#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <chrono>
#include <vector>
#include <algorithm>
#include <iostream>
#include <numeric>
using Clock = std::chrono::steady_clock;
static double pct(std::vector<double> v, double p) { if(v.empty()) return 0; std::sort(v.begin(),v.end()); return v[static_cast<size_t>((v.size()-1)*p)]; }
int main(int argc, char **argv) {
 rclcpp::init(argc,argv);
 auto n=std::make_shared<rclcpp::Node>("camera_rate_probe");
 double duration=n->declare_parameter("duration",60.0);
 double warmup=n->declare_parameter("warmup",5.0);
 auto topic=n->declare_parameter<std::string>("topic","/image_raw");
 bool reliable=n->declare_parameter("reliable",false);
 auto qos=rclcpp::SensorDataQoS();if(reliable)qos.reliable();
 std::vector<double> intervals, ages, stamps;
 size_t count=0,bad=0,changes=0; uint64_t fingerprint=0;
 uint32_t width=0,height=0,step=0; size_t bytes=0; std::string encoding,frame_id;
 double firststamp=0,laststamp=0; Clock::time_point first,last;
 auto begin=Clock::now();
 auto sub=n->create_subscription<sensor_msgs::msg::Image>(topic,qos,[&](sensor_msgs::msg::Image::ConstSharedPtr m){
  auto t=Clock::now(); if(std::chrono::duration<double>(t-begin).count()<warmup) return;
  double stamp=m->header.stamp.sec+m->header.stamp.nanosec*1e-9;
  if(count) { intervals.push_back(std::chrono::duration<double,std::milli>(t-last).count()); stamps.push_back((stamp-laststamp)*1000); }
  else {first=t; firststamp=stamp; width=m->width; height=m->height; step=m->step; bytes=m->data.size(); encoding=m->encoding; frame_id=m->header.frame_id;}
  if(m->width!=width || m->height!=height || m->data.size()!=static_cast<size_t>(m->step)*m->height || (count && stamp<=laststamp)) bad++;
  uint64_t f=0; for(size_t i=0;i<m->data.size();i+=4096) f=f*131+m->data[i]; if(count && f!=fingerprint) changes++; fingerprint=f;
  ages.push_back((n->now().seconds()-stamp)*1000); count++; last=t; laststamp=stamp;
 });
 size_t info_count=0; uint32_t iw=0,ih=0; double fx=0;Clock::time_point info_first,info_last;
 auto info=n->create_subscription<sensor_msgs::msg::CameraInfo>("/camera_info",rclcpp::SensorDataQoS(),[&](sensor_msgs::msg::CameraInfo::ConstSharedPtr m){auto now=Clock::now();if(std::chrono::duration<double>(now-begin).count()<warmup)return;if(!info_count)info_first=now;info_last=now;info_count++;iw=m->width;ih=m->height;fx=m->k[0];});
 rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(n);
 auto end=begin+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(warmup+duration));
 while(rclcpp::ok() && Clock::now()<end) executor.spin_once(std::chrono::milliseconds(100));
 std::cout << "reliable="<<reliable<<" count="<<count<<" width="<<width<<" height="<<height<<" step="<<step<<" bytes="<<bytes<<" encoding="<<encoding<<" frame_id="<<frame_id<<" invalid="<<bad<<" changed_samples="<<changes<<" camera_info_count="<<info_count<<" info_size="<<iw<<"x"<<ih<<" info_fx="<<fx<<std::endl;
 if(count>1) std::cout<<"duration_s="<<std::chrono::duration<double>(last-first).count()<<" receive_fps="<<(count-1)/std::chrono::duration<double>(last-first).count()<<" stamp_fps="<<(count-1)/(laststamp-firststamp)<<" interval_ms_p50="<<pct(intervals,.5)<<" p95="<<pct(intervals,.95)<<" p99="<<pct(intervals,.99)<<" max="<<pct(intervals,1)<<" age_ms_p50="<<pct(ages,.5)<<" p95="<<pct(ages,.95)<<" p99="<<pct(ages,.99)<<" max="<<pct(ages,1)<<std::endl;
 if(info_count>1)std::cout<<"camera_info_fps="<<(info_count-1)/std::chrono::duration<double>(info_last-info_first).count()<<std::endl;
 rclcpp::shutdown();return count>1 && bad==0 ? 0:1;
}
