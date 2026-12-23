#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace tdt_navigation {
using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Time = int64_t;
constexpr double unknown = std::numeric_limits<double>::quiet_NaN();
struct Version {
  uint64_t instance_id=0, localization_epoch=0, frame_revision=0, map_revision=0, goal_revision=0;
};
struct LocalizationSample {
  Time stamp_ns=0;
  Eigen::Isometry3d T_map_imu=Eigen::Isometry3d::Identity();
  Vec3 linear_imu=Vec3::Constant(unknown), angular_imu=Vec3::Constant(unknown);
  bool pose_trusted=false;
  Version version;
};
struct JointSample { Time stamp_ns; double yaw_chassis_from_gimbal, yaw_rate; bool valid; };
struct SiteCalibration {
  Eigen::Matrix3d R_gimbal_imu=Eigen::Matrix3d::Constant(unknown);
  Vec3 imu_to_axis_imu=Vec3::Constant(unknown);
  Vec3 axis_to_base_chassis=Vec3::Constant(unknown);
  Time joint_tolerance_ns=0;
};
struct BaseState {
  Time stamp_ns=0; Vec2 position_map=Vec2::Constant(unknown), velocity_map=Vec2::Constant(unknown);
  Version version; bool trusted=false;
};
struct MapSnapshot {
  Time stamp_ns=0; Version version;
  uint32_t width=0,height=0; double resolution_m=unknown; Vec2 origin_map=Vec2::Constant(unknown);
  std::vector<uint8_t> cells;
  bool inflated=false, healthy=false;
};
struct Goal { Vec2 position_map; uint64_t revision; };
struct PlanResult {
  Version version; Time created_ns=0; uint64_t request_id=0; std::vector<Vec2> path_map;
  bool success=false; std::string reason;
};
struct MapVelocity {
  Time stamp_ns=0; Version version; double vx=0,vy=0; bool valid=false;
};
enum class NavState { WAITING,READY,MOVING,BLOCKED,ARRIVED,FAULT };
inline bool sameFrame(const Version& a,const Version& b) {
  return a.instance_id==b.instance_id && a.localization_epoch==b.localization_epoch && a.frame_revision==b.frame_revision;
}
inline bool fresh(Time now,Time stamp,Time age) { return stamp>0 && age>0 && now>=stamp && now-stamp<=age; }
}
