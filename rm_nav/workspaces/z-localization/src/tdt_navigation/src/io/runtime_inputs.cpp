#include "tdt_navigation/runtime_inputs.hpp"
#include <cmath>
#include <stdexcept>
namespace tdt_navigation {
Time stampNs(const builtin_interfaces::msg::Time& t) {
  if(t.sec<0||t.nanosec>=1000000000)throw std::invalid_argument("invalid ROS sensor stamp");
  return Time(t.sec)*1000000000+t.nanosec;
}
Eigen::Isometry3d odometryPose(const nav_msgs::msg::Odometry& o) {
  const auto& q=o.pose.pose.orientation;Eigen::Quaterniond r(q.w,q.x,q.y,q.z);
  const auto& p=o.pose.pose.position;
  if(!r.coeffs().allFinite()||std::abs(r.norm()-1)>1e-6||!Vec3(p.x,p.y,p.z).allFinite())
    throw std::invalid_argument("invalid odometry pose");
  auto t=Eigen::Isometry3d::Identity();t.linear()=r.toRotationMatrix();t.translation()=Vec3(p.x,p.y,p.z);return t;
}
ProjectionInput::ProjectionInput(InputFrames f,double dp,double dr):frames_(std::move(f)),translation_jump_(dp),rotation_jump_(dr) {
  if(frames_.map.empty()||frames_.odom.empty()||frames_.imu.empty()||!std::isfinite(dp)||dp<=0||!std::isfinite(dr)||dr<=0)
    throw std::invalid_argument("invalid projection frames or correction thresholds");
}
void ProjectionInput::reset(){++version_.frame_revision;frame_={};committed_frame_={};state_={};committed_state_={};correction_stamp_=0;committed_stamp_=0;}
void ProjectionInput::session(const localization_interfaces::msg::FrontendSession& s) {
  if(s.instance_id!=session_.instance_id||s.epoch!=session_.epoch||s.failed||s.reset_required) {
    reset();
  }
  session_=s;version_.instance_id=s.instance_id;version_.localization_epoch=s.epoch;
}
void ProjectionInput::frame(const localization_interfaces::msg::FrontendFrame& f){frame_=f;}
void ProjectionInput::status(const BackendStatus& s) {
  // Backend emits a non-TF diagnostic state (stamp_ns=0, tf_published=false)
  // when a trusted global observation updates pose_revision before the next frame's TF.
  if(committed_stamp_ && s.stamp_ns==0 && !s.tf_published &&
     s.pose_trusted && !s.tf_frozen &&
     s.epoch==committed_state_.epoch && s.generation==committed_state_.generation &&
     s.pose_revision>=committed_state_.pose_revision)return;
  state_=s;
}
void ProjectionInput::correction(const Eigen::Isometry3d& t,Time stamp) {
  if(!t.matrix().allFinite()||(t.linear().transpose()*t.linear()-Eigen::Matrix3d::Identity()).norm()>1e-6||
     std::abs(t.linear().determinant()-1)>1e-6)throw std::invalid_argument("invalid map to odom transform");
  pending_=t;correction_stamp_=stamp;
}
bool ProjectionInput::commit(Time now,Time age) {
  const Time t=stampNs(frame_.odometry.header.stamp);
  if(!fresh(now,t,age)||t<=committed_stamp_||correction_stamp_!=t||state_.stamp_ns!=t||!state_.pose_trusted||
     state_.tf_frozen||!state_.tf_published||state_.epoch!=session_.epoch||session_.failed||session_.reset_required||
     !session_.instance_id||frame_.instance_id!=session_.instance_id||frame_.epoch!=session_.epoch||!frame_.lidar_updated||
     frame_.odometry.header.frame_id!=frames_.odom||frame_.odometry.child_frame_id!=frames_.imu||
     frame_.cloud.header.frame_id!=frames_.imu||stampNs(frame_.cloud.header.stamp)!=t)return false;
  odometryPose(frame_.odometry);
  if(committed_stamp_ && ((pending_.translation()-committed_.translation()).norm()>translation_jump_ ||
     Eigen::AngleAxisd(committed_.linear().transpose()*pending_.linear()).angle()>rotation_jump_))++version_.frame_revision;
  committed_=pending_;committed_stamp_=t;committed_frame_=frame_;committed_state_=state_;return true;
}
LocalizationSample ProjectionInput::project(const localization_interfaces::msg::FrontendOdometry& p,Time now,Time pose_age,Time cloud_age)const {
  LocalizationSample l;l.version=version_;l.stamp_ns=stampNs(p.odometry.header.stamp);
  const bool same_tf=correction_stamp_==committed_stamp_&&pending_.matrix()==committed_.matrix();
  const bool small_pending_tf=correction_stamp_>committed_stamp_&&
      (pending_.translation()-committed_.translation()).norm()<=translation_jump_&&
      Eigen::AngleAxisd(committed_.linear().transpose()*pending_.linear()).angle()<=rotation_jump_;
  const bool valid_state=state_.stamp_ns>=committed_stamp_&&state_.pose_trusted&&!state_.tf_frozen&&
      state_.tf_published&&state_.epoch==session_.epoch&&state_.generation==committed_state_.generation&&
      state_.pose_revision>=committed_state_.pose_revision;
  if(!committed_stamp_||!(same_tf||small_pending_tf)||!valid_state||
     session_.failed||session_.reset_required||p.instance_id!=session_.instance_id||p.epoch!=session_.epoch||
     !fresh(now,committed_stamp_,cloud_age)||!fresh(now,l.stamp_ns,pose_age)||l.stamp_ns<committed_stamp_||
     p.odometry.header.frame_id!=frames_.odom||p.odometry.child_frame_id!=frames_.imu)return l;
  l.T_map_imu=committed_*odometryPose(p.odometry);
  const auto& v=p.odometry.twist.twist.linear;const auto& w=p.odometry.twist.twist.angular;
  l.linear_imu={v.x,v.y,v.z};l.angular_imu={w.x,w.y,w.z};
  l.pose_trusted=l.linear_imu.allFinite()&&l.angular_imu.allFinite();return l;
}
}
