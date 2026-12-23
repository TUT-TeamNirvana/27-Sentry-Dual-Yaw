#include <gtest/gtest.h>
#include "tdt_navigation/runtime_inputs.hpp"
using namespace tdt_navigation;
static localization_interfaces::msg::FrontendFrame frame(Time stamp=1000000000) {
  localization_interfaces::msg::FrontendFrame f;f.instance_id=42;f.epoch=2;f.sequence=1;f.lidar_updated=true;
  f.odometry.header.frame_id="odom";f.odometry.child_frame_id="imu";
  f.odometry.header.stamp.sec=stamp/1000000000;f.odometry.header.stamp.nanosec=stamp%1000000000;
  f.odometry.pose.pose.orientation.w=1;f.cloud.header=f.odometry.header;f.cloud.header.frame_id="imu";
  return f;
}
static BackendStatus status(Time t=1000000000) {BackendStatus s;s.status="NORMAL";s.pose_trusted=true;s.tf_frozen=false;s.tf_published=true;s.epoch=2;s.stamp_ns=t;return s;}
TEST(RuntimeInputs, NoTrustUntilExactFrameTransformAndStateMatch) {
  ProjectionInput input({"map","odom","imu"},.03,.5*M_PI/180);
  auto f=frame();localization_interfaces::msg::FrontendSession session;session.instance_id=42;session.epoch=2;
  input.session(session);input.frame(f);
  input.correction(Eigen::Isometry3d::Identity(),1000000000);input.status(status());
  ASSERT_TRUE(input.commit(1000000000,200000000));
  localization_interfaces::msg::FrontendOdometry prediction;prediction.instance_id=42;prediction.epoch=2;prediction.odometry=f.odometry;
  auto l=input.project(prediction,1000000000,50000000,200000000);ASSERT_TRUE(l.pose_trusted);
  EXPECT_EQ(l.version.instance_id,42u);
  auto bad=status();bad.pose_trusted=false;bad.status="LOST";input.status(bad);
  EXPECT_FALSE(input.project(prediction,1000000000,50000000,200000000).pose_trusted);
  input.status(status());session.instance_id=43;input.session(session);
  EXPECT_FALSE(input.project(prediction,1000000000,50000000,200000000).pose_trusted);
  EXPECT_FALSE(input.commit(1000000000,200000000));
}
TEST(RuntimeInputs, SmallCorrectionRetainsFrameLargeCorrectionFencesIt) {
  ProjectionInput input({"map","odom","imu"},.03,.5*M_PI/180);
  localization_interfaces::msg::FrontendSession s;s.instance_id=42;s.epoch=2;input.session(s);
  auto update=[&](Time t,double dx) {
    input.frame(frame(t));input.status(status(t));auto T=Eigen::Isometry3d::Identity();T.translation().x()=dx;
    input.correction(T,t);return input.commit(t,200000000);
  };
  ASSERT_TRUE(update(1000000000,0));auto v=input.version();
  ASSERT_TRUE(update(1100000000,.01));EXPECT_EQ(input.version().frame_revision,v.frame_revision);
  ASSERT_TRUE(update(1200000000,.10));EXPECT_GT(input.version().frame_revision,v.frame_revision);
  EXPECT_FALSE(input.commit(900000000,200000000));
}

TEST(RuntimeInputs, PendingNewTransformRevokesOldProjectionUntilAtomicCommit) {
  ProjectionInput input({"map","odom","imu"},.03,.5*M_PI/180);
  localization_interfaces::msg::FrontendSession s;s.instance_id=42;s.epoch=2;input.session(s);
  auto f=frame();input.frame(f);input.correction(Eigen::Isometry3d::Identity(),1000000000);input.status(status());
  ASSERT_TRUE(input.commit(1000000000,200000000));
  localization_interfaces::msg::FrontendOdometry p;p.instance_id=42;p.epoch=2;p.odometry=frame(1100000000).odometry;
  auto T=Eigen::Isometry3d::Identity();T.translation().x()=.1;
  input.correction(T,1100000000);input.status(status(1100000000));
  EXPECT_FALSE(input.project(p,1100000000,50000000,200000000).pose_trusted);
  input.frame(frame(1100000000));ASSERT_TRUE(input.commit(1100000000,200000000));
  auto projected=input.project(p,1100000000,50000000,200000000);
  ASSERT_TRUE(projected.pose_trusted);EXPECT_NEAR(projected.T_map_imu.translation().x(),.1,1e-12);
}
TEST(RuntimeInputs, SameStampChangedTransformCannotReuseOldCommit) {
  ProjectionInput input({"map","odom","imu"},.03,.5*M_PI/180);
  localization_interfaces::msg::FrontendSession s;s.instance_id=42;s.epoch=2;input.session(s);
  auto f=frame();input.frame(f);input.correction(Eigen::Isometry3d::Identity(),1000000000);input.status(status());
  ASSERT_TRUE(input.commit(1000000000,200000000));
  localization_interfaces::msg::FrontendOdometry p;p.instance_id=42;p.epoch=2;p.odometry=f.odometry;
  auto corrected=Eigen::Isometry3d::Identity();corrected.translation().x()=.1;
  input.correction(corrected,1000000000);
  EXPECT_FALSE(input.project(p,1000000000,50000000,200000000).pose_trusted);
}

TEST(RuntimeInputs, TrustedDiagnosticStateBetweenFramesDoesNotRevokeCommittedProjection) {
  ProjectionInput input({"map","odom","imu"},.03,.5*M_PI/180);
  localization_interfaces::msg::FrontendSession s;s.instance_id=42;s.epoch=2;input.session(s);
  auto f=frame(1000000000);input.frame(f);input.correction(Eigen::Isometry3d::Identity(),1000000000);
  auto st=status(1000000000);st.generation=2;st.pose_revision=10;input.status(st);
  ASSERT_TRUE(input.commit(1000000000,200000000));
  const auto rev_before=input.version().frame_revision;
  localization_interfaces::msg::FrontendOdometry p;p.instance_id=42;p.epoch=2;p.odometry=f.odometry;
  ASSERT_TRUE(input.project(p,1000000000,50000000,200000000).pose_trusted);

  auto diag=st;diag.stamp_ns=0;diag.tf_published=false;diag.pose_revision=11;
  input.status(diag);
  EXPECT_TRUE(input.project(p,1000000000,50000000,200000000).pose_trusted);

  auto next_f=frame(1100000000);input.frame(next_f);
  auto T=Eigen::Isometry3d::Identity();T.translation().x()=.1;input.correction(T,1100000000);
  auto next_st=status(1100000000);next_st.generation=2;next_st.pose_revision=11;input.status(next_st);
  ASSERT_TRUE(input.commit(1100000000,200000000));
  EXPECT_GT(input.version().frame_revision,rev_before);
  p.odometry=next_f.odometry;
  auto proj=input.project(p,1100000000,50000000,200000000);
  ASSERT_TRUE(proj.pose_trusted);EXPECT_NEAR(proj.T_map_imu.translation().x(),.1,1e-12);

  for(int bad_case=0;bad_case<4;++bad_case) {
    auto b=next_st;b.stamp_ns=0;b.tf_published=false;
    if(bad_case==0){b.status="SUSPECT";b.pose_trusted=false;}
    else if(bad_case==1){b.tf_frozen=true;}
    else if(bad_case==2){b.generation=3;}
    else {b.epoch=3;}
    input.status(b);
    EXPECT_FALSE(input.project(p,1100000000,50000000,200000000).pose_trusted);
    input.status(next_st);
    EXPECT_TRUE(input.project(p,1100000000,50000000,200000000).pose_trusted);
  }
}

TEST(RuntimeInputs, SmallInFlightTopicSkewBetweenTfAndStateDoesNotDropTrust) {
  ProjectionInput input({"map","odom","imu"},.03,.5*M_PI/180);
  localization_interfaces::msg::FrontendSession s;s.instance_id=42;s.epoch=2;input.session(s);
  auto f1=frame(1000000000);input.frame(f1);input.correction(Eigen::Isometry3d::Identity(),1000000000);
  auto st1=status(1000000000);st1.generation=2;st1.pose_revision=10;input.status(st1);
  ASSERT_TRUE(input.commit(1000000000,200000000));
  localization_interfaces::msg::FrontendOdometry p;p.instance_id=42;p.epoch=2;p.odometry=f1.odometry;

  // Case 1: tf arrives before state for t=1.1s with small dx=0.005 m <= 0.03 m.
  auto T_small=Eigen::Isometry3d::Identity();T_small.translation().x()=.005;
  input.correction(T_small,1100000000);
  p.odometry=frame(1100000000).odometry;
  auto proj1=input.project(p,1100000000,50000000,200000000);
  ASSERT_TRUE(proj1.pose_trusted);
  EXPECT_NEAR(proj1.T_map_imu.translation().x(),0.0,1e-12);
  // Commit t=1.1s (rev=11) -> projects with new transform.
  auto f2=frame(1100000000);input.frame(f2);
  auto st2=status(1100000000);st2.generation=2;st2.pose_revision=11;input.status(st2);
  ASSERT_TRUE(input.commit(1100000000,200000000));
  p.odometry=f2.odometry;
  auto proj1_committed=input.project(p,1100000000,50000000,200000000);
  ASSERT_TRUE(proj1_committed.pose_trusted);
  EXPECT_NEAR(proj1_committed.T_map_imu.translation().x(),.005,1e-12);

  // Case 2: state arrives before tf for t=1.2s with rev=12, pose_trusted=true.
  auto st3=status(1200000000);st3.generation=2;st3.pose_revision=12;input.status(st3);
  p.odometry=frame(1200000000).odometry;
  EXPECT_TRUE(input.project(p,1200000000,50000000,200000000).pose_trusted);

  // Case 3: large tf jump (dx=0.10 m > 0.03 m) for t=1.2s before commit immediately revokes trust.
  auto T_large=Eigen::Isometry3d::Identity();T_large.translation().x()=.10;
  input.correction(T_large,1200000000);
  EXPECT_FALSE(input.project(p,1200000000,50000000,200000000).pose_trusted);
  // Commit t=1.2s so Case 4/5 start cleanly.
  auto f3=frame(1200000000);input.frame(f3);
  ASSERT_TRUE(input.commit(1200000000,200000000));
  p.odometry=f3.odometry;
  ASSERT_TRUE(input.project(p,1200000000,50000000,200000000).pose_trusted);

  // Case 4: untrusted or generation-changed state for t=1.3s revokes trust immediately.
  auto st_bad=status(1300000000);st_bad.generation=2;st_bad.pose_revision=13;st_bad.pose_trusted=false;
  input.status(st_bad);
  p.odometry=frame(1300000000).odometry;
  EXPECT_FALSE(input.project(p,1300000000,50000000,200000000).pose_trusted);
  st_bad.pose_trusted=true;st_bad.generation=3;
  input.status(st_bad);
  EXPECT_FALSE(input.project(p,1300000000,50000000,200000000).pose_trusted);

  // Case 5: restore valid state; when sibling topic stalls past cloud_age (0.2s), trust expires.
  auto st_ok=status(1300000000);st_ok.generation=2;st_ok.pose_revision=13;input.status(st_ok);
  EXPECT_TRUE(input.project(p,1300000000,50000000,200000000).pose_trusted);
  p.odometry=frame(1450000000).odometry;
  EXPECT_FALSE(input.project(p,1450000000,50000000,200000000).pose_trusted);
}
