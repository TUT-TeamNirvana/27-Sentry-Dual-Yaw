#include <gtest/gtest.h>
#include "tdt_navigation/ros_inputs.hpp"
using namespace tdt_navigation;
TEST(RosInputs, ExactStampedPredictionSessionAndStateMustAgree) {
  nav_msgs::msg::Odometry odom;odom.header.frame_id="map";odom.child_frame_id="imu";
  odom.header.stamp.sec=1;odom.pose.pose.orientation.w=1;
  localization_interfaces::msg::FrontendOdometry prediction;prediction.instance_id=42;prediction.epoch=2;
  prediction.odometry.header.stamp=odom.header.stamp;
  prediction.odometry.header.frame_id="odom";prediction.odometry.child_frame_id="imu";
  localization_interfaces::msg::FrontendSession session;session.instance_id=42;session.epoch=2;
  auto status=parseBackendStatus("status=NORMAL;pose_trusted=true;tf_frozen=false;tf_published=true;epoch=2;generation=4;pose_revision=8;stamp_ns=1000000000;reason=ok");
  InputFrames frames{"map","odom","imu"};
  auto result=associateInputs(odom,prediction,session,status,1000000000,50000000,frames);
  ASSERT_TRUE(result.pose_trusted);EXPECT_EQ(result.version.instance_id,42u);
  session.instance_id++;
  EXPECT_FALSE(associateInputs(odom,prediction,session,status,1000000000,50000000,frames).pose_trusted);
  session.instance_id=42;session.failed=true;
  EXPECT_FALSE(associateInputs(odom,prediction,session,status,1000000000,50000000,frames).pose_trusted);
  session.failed=false;
  EXPECT_FALSE(associateInputs(odom,prediction,session,status,1100000000,50000000,frames).pose_trusted);
  odom.header.stamp.nanosec=1;
  EXPECT_FALSE(associateInputs(odom,prediction,session,status,1000000001,50000000,frames).pose_trusted);
  odom.header.stamp.nanosec=0;odom.pose.pose.orientation.w=0;
  EXPECT_FALSE(associateInputs(odom,prediction,session,status,1000000000,50000000,frames).pose_trusted);
  EXPECT_THROW(parseBackendStatus("pose_trusted=true"),std::invalid_argument);
  EXPECT_THROW(parseBackendStatus("status=NORMAL;status=LOST"),std::invalid_argument);
}
