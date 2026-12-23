#pragma once
#include "tdt_navigation/core.hpp"
#include <array>
#include <map>
namespace tdt_navigation {
struct SynchronizedCloud {
  Time stamp_ns=0; Version version;
  Eigen::Isometry3d T_odom_imu=Eigen::Isometry3d::Identity(),T_map_odom=Eigen::Isometry3d::Identity();
  Vec3 base_odom=Vec3::Constant(unknown);
  std::vector<Vec3> points_imu;
  // Empty means no clearing evidence. Otherwise each origin is measured and
  // deskewed into the same reference IMU frame as its corresponding endpoint.
  std::vector<Vec3> ray_origins_imu;
};
struct ObstacleLimits {
  double ground_z,min_height,max_height,self_radius,max_range,evidence_resolution,radius,margin;
  Time max_age_ns; size_t max_evidence_cells;
  Time evidence_ttl_ns=0;
  double base_height_above_ground=0.0;
};
// One owner; returned snapshots are values and can be shared as const by callers.
class ObstacleLayer {
 public:
  ObstacleLayer(MapSnapshot,ObstacleLimits);
  MapSnapshot update(const SynchronizedCloud&,Time now);
  MapSnapshot snapshot(Time now) const;
 private:
  MapSnapshot static_,last_; ObstacleLimits limits_; Time last_stamp_=0;
  struct Bounds { Vec3 lo,hi; Time last_seen_ns=0; };
  std::map<std::array<int64_t,3>,Bounds> occupied_odom_;
};
}
