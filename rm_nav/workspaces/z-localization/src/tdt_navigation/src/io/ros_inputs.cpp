#include "tdt_navigation/ros_inputs.hpp"
#include <charconv>
#include <map>
#include <stdexcept>
namespace tdt_navigation {
BackendStatus parseBackendStatus(const std::string& text) {
  std::map<std::string,std::string> fields;
  for(size_t start=0;start<text.size();) {
    auto end=text.find(';',start);if(end==std::string::npos)end=text.size();
    auto eq=text.find('=',start);
    if(eq==std::string::npos||eq>=end||!fields.emplace(text.substr(start,eq-start),text.substr(eq+1,end-eq-1)).second)
      throw std::invalid_argument("malformed/duplicate backend state field");
    start=end+1;
  }
  auto get=[&](const char* name)->std::string {
    auto it=fields.find(name);if(it==fields.end())throw std::invalid_argument(std::string("missing state field: ")+name);return it->second;
  };
  auto boolean=[&](const char* name){auto v=get(name);if(v!="true"&&v!="false")throw std::invalid_argument("invalid state boolean");return v=="true";};
  auto integer=[&](const char* name){auto v=get(name);uint64_t n;auto r=std::from_chars(v.data(),v.data()+v.size(),n);
    if(r.ec!=std::errc()||r.ptr!=v.data()+v.size())throw std::invalid_argument("invalid state integer");return n;};
  BackendStatus out;out.status=get("status");out.pose_trusted=boolean("pose_trusted");
  out.tf_frozen=boolean("tf_frozen");out.tf_published=boolean("tf_published");
  out.epoch=integer("epoch");out.generation=integer("generation");out.pose_revision=integer("pose_revision");
  auto stamp=integer("stamp_ns");if(stamp>uint64_t(INT64_MAX))throw std::invalid_argument("backend time overflow");out.stamp_ns=stamp;
  if(out.status!="INITIALIZING"&&out.status!="NORMAL"&&out.status!="OBS_DEGRADED"&&out.status!="SUSPECT"&&out.status!="LOST")
    throw std::invalid_argument("unknown backend status");
  if(out.pose_trusted!=(out.status=="NORMAL"||out.status=="OBS_DEGRADED"))throw std::invalid_argument("inconsistent backend trusted flag");
  return out;
}
LocalizationSample associateInputs(const nav_msgs::msg::Odometry& o,
    const localization_interfaces::msg::FrontendOdometry& p,
    const localization_interfaces::msg::FrontendSession& s,const BackendStatus& state,Time now,Time age,const InputFrames& frames) {
  LocalizationSample l;
  auto stamp=[](const builtin_interfaces::msg::Time& t)->Time{return Time(t.sec)*1000000000+t.nanosec;};
  l.stamp_ns=stamp(o.header.stamp);l.version.instance_id=s.instance_id;l.version.localization_epoch=s.epoch;
  if(frames.map.empty()||frames.odom.empty()||frames.imu.empty()||o.header.frame_id!=frames.map||o.child_frame_id!=frames.imu||
     p.odometry.header.frame_id!=frames.odom||p.odometry.child_frame_id!=frames.imu||o.header.stamp.nanosec>=1000000000||
     p.odometry.header.stamp.nanosec>=1000000000||!fresh(now,l.stamp_ns,age)||l.stamp_ns!=stamp(p.odometry.header.stamp)||
     state.stamp_ns!=l.stamp_ns||!state.pose_trusted||state.tf_frozen||!state.tf_published||s.failed||s.reset_required||
     s.instance_id==0||s.instance_id!=p.instance_id||s.epoch!=p.epoch||s.epoch!=state.epoch)return l;
  const auto& q=o.pose.pose.orientation;Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
  const auto& t=o.pose.pose.position;const auto& v=o.twist.twist.linear;const auto& w=o.twist.twist.angular;
  l.T_map_imu.translation()=Vec3(t.x,t.y,t.z);l.linear_imu={v.x,v.y,v.z};l.angular_imu={w.x,w.y,w.z};
  if(!rotation.coeffs().allFinite()||std::abs(rotation.norm()-1)>1e-6||!l.T_map_imu.translation().allFinite()||
     !l.linear_imu.allFinite()||!l.angular_imu.allFinite())return l;
  l.T_map_imu.linear()=rotation.normalized().toRotationMatrix();l.pose_trusted=true;return l;
}
}
