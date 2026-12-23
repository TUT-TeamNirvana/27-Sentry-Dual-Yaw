#pragma once
#include "tdt_navigation/core.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <localization_interfaces/msg/frontend_odometry.hpp>
#include <localization_interfaces/msg/frontend_session.hpp>
namespace tdt_navigation {
struct BackendStatus {
  std::string status;bool pose_trusted=false,tf_frozen=true,tf_published=false;
  uint64_t epoch=0,generation=0,pose_revision=0;Time stamp_ns=0;
};
struct InputFrames {std::string map,odom,imu;};
BackendStatus parseBackendStatus(const std::string&);
LocalizationSample associateInputs(const nav_msgs::msg::Odometry&,
    const localization_interfaces::msg::FrontendOdometry&,
    const localization_interfaces::msg::FrontendSession&,const BackendStatus&,Time now,Time age,const InputFrames&);
}
