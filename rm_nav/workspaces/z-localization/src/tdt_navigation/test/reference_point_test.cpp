#include <gtest/gtest.h>
#include "tdt_navigation/core.hpp"
using namespace tdt_navigation;

TEST(ReferencePoint, RotatingGimbalHasNoFalseBaseTranslation) {
  SiteCalibration c;
  c.R_gimbal_imu = Eigen::Matrix3d::Identity();
  c.imu_to_axis_imu = {-.2,0,0};
  c.axis_to_base_chassis = {.1,0,0};
  c.joint_tolerance_ns = 1000000;
  for (int i=0;i<=360;++i) {
    double a=i*M_PI/180;
    LocalizationSample l;
    l.stamp_ns=1000000000; l.pose_trusted=true;
    l.T_map_imu=Eigen::Isometry3d::Identity();
    l.T_map_imu.linear()=Eigen::AngleAxisd(a,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    l.T_map_imu.translation()=Eigen::Vector3d(3,4,0)+l.T_map_imu.linear()*Eigen::Vector3d(.2,0,0);
    l.angular_imu={0,0,1}; l.linear_imu={0,.2,0};
    JointSample j{l.stamp_ns,a,1,true};
    auto b=makeBaseState(l,j,c);
    ASSERT_TRUE(b.trusted);
    EXPECT_LT((b.position_map-Vec2(3.1,4)).norm(),1e-6);
    EXPECT_LT(b.velocity_map.norm(),1e-6);
  }
}
TEST(ReferencePoint, ChassisAndGimbalIndependentRotation) {
  SiteCalibration c; c.R_gimbal_imu=Eigen::Matrix3d::Identity();
  c.imu_to_axis_imu={-.2,0,0}; c.axis_to_base_chassis={.1,0,0}; c.joint_tolerance_ns=100;
  for (double wc : {0.,1.,-2.}) for(double wg : {0.,1.,-1.}) {
    LocalizationSample l; l.stamp_ns=1000;l.pose_trusted=true;
    l.T_map_imu=Eigen::Isometry3d::Identity(); l.T_map_imu.translation()=Vec3(.2,0,0);
    l.linear_imu={0,.2*wg,0}; l.angular_imu={0,0,wg};
    auto b=makeBaseState(l,JointSample{1000,0,wg-wc,true},c);
    ASSERT_TRUE(b.trusted); EXPECT_NEAR(b.velocity_map.y(),.1*wc,1e-6);
  }
  LocalizationSample l; l.stamp_ns=1000;l.pose_trusted=true;l.T_map_imu=Eigen::Isometry3d::Identity();
  l.linear_imu.setZero(); l.angular_imu.setZero();
  EXPECT_FALSE(makeBaseState(l,std::nullopt,c).trusted);
  EXPECT_FALSE(makeBaseState(l,JointSample{0,0,0,true},c).trusted);
  c.axis_to_base_chassis.setZero();
  EXPECT_TRUE(makeBaseState(l,std::nullopt,c).trusted);
  l.angular_imu.x()=NAN; EXPECT_FALSE(makeBaseState(l,std::nullopt,c).trusted);
  c.R_gimbal_imu.setConstant(NAN); EXPECT_FALSE(makeBaseState(l,std::nullopt,c).trusted);
}
