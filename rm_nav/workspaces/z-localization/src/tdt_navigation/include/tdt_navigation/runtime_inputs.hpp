#pragma once
#include "tdt_navigation/ros_inputs.hpp"
#include <localization_interfaces/msg/frontend_frame.hpp>
namespace tdt_navigation {
Time stampNs(const builtin_interfaces::msg::Time&);
Eigen::Isometry3d odometryPose(const nav_msgs::msg::Odometry&);
// Latest-only staging. A correction is accepted only with the exact atomic frame
// and state stamp; separate DDS topics may arrive in any order.
class ProjectionInput {
 public:
  ProjectionInput(InputFrames,double translation_jump,double rotation_jump);
  void session(const localization_interfaces::msg::FrontendSession&);
  void frame(const localization_interfaces::msg::FrontendFrame&);
  void status(const BackendStatus&);
  void correction(const Eigen::Isometry3d&,Time);
  bool commit(Time now,Time cloud_age);
  LocalizationSample project(const localization_interfaces::msg::FrontendOdometry&,Time now,Time pose_age,Time cloud_age) const;
  const Version& version() const {return version_;}
  const Eigen::Isometry3d& transform() const {return committed_;}
  const localization_interfaces::msg::FrontendFrame& observation()const{return committed_frame_;}
  Time committedStamp()const{return committed_stamp_;}
  void reset();
 private:
  InputFrames frames_;double translation_jump_,rotation_jump_;
  localization_interfaces::msg::FrontendSession session_;
  localization_interfaces::msg::FrontendFrame frame_,committed_frame_;
  BackendStatus state_,committed_state_;
  Eigen::Isometry3d pending_=Eigen::Isometry3d::Identity(),committed_=Eigen::Isometry3d::Identity();
  Time correction_stamp_=0,committed_stamp_=0;Version version_;
};
}
