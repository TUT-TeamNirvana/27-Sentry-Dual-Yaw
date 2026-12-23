#include "tdt_navigation/core.hpp"
#include <cmath>

namespace tdt_navigation {
BaseState makeBaseState(const LocalizationSample& l,const std::optional<JointSample>& j,const SiteCalibration& c) {
  BaseState b; b.stamp_ns=l.stamp_ns;b.version=l.version;
  const auto& R=l.T_map_imu.linear();
  auto rotation=[](const Eigen::Matrix3d& m) {
    return m.allFinite() && (m.transpose()*m-Eigen::Matrix3d::Identity()).norm()<1e-6 && std::abs(m.determinant()-1)<1e-6;
  };
  if(!l.pose_trusted || l.stamp_ns<=0 || !l.T_map_imu.matrix().allFinite() || !rotation(R) ||
     !rotation(c.R_gimbal_imu) || !c.imu_to_axis_imu.allFinite() || !c.axis_to_base_chassis.allFinite() ||
     !l.linear_imu.allFinite() || !l.angular_imu.allFinite()) return b;
  const Vec3 r_axis=R*c.imu_to_axis_imu;
  Vec3 p=l.T_map_imu.translation()+r_axis;
  const Vec3 omega=R*l.angular_imu;
  Vec3 v=R*l.linear_imu+omega.cross(r_axis);
  if(c.axis_to_base_chassis.norm()>0) {
    if(!j || !j->valid || !std::isfinite(j->yaw_chassis_from_gimbal) || !std::isfinite(j->yaw_rate) ||
       c.joint_tolerance_ns<=0 || std::abs(static_cast<long double>(j->stamp_ns)-l.stamp_ns)>c.joint_tolerance_ns) return b;
    const Eigen::Matrix3d R_map_chassis=R*c.R_gimbal_imu.transpose()*
      Eigen::AngleAxisd(-j->yaw_chassis_from_gimbal,Vec3::UnitZ()).toRotationMatrix();
    const Vec3 r_base=R_map_chassis*c.axis_to_base_chassis;
    p+=r_base;
    v+=(omega-R_map_chassis*Vec3::UnitZ()*j->yaw_rate).cross(r_base);
  }
  b.position_map=p.head<2>();b.velocity_map=v.head<2>();b.trusted=p.allFinite()&&v.allFinite();
  return b;
}
}
