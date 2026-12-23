#include <gtest/gtest.h>
#include "tdt_navigation/obstacles.hpp"
using namespace tdt_navigation;
static MapSnapshot field() { return fromOccupancy(120,80,.1,{0,0},std::vector<int8_t>(120*80,0)); }
static SynchronizedCloud scan(Time t) {
  SynchronizedCloud c; c.stamp_ns=t;c.version.instance_id=1;c.version.localization_epoch=1;
  c.T_odom_imu=Eigen::Isometry3d::Identity();c.T_odom_imu.translation()=Vec3(1,4,0);
  c.T_map_odom=Eigen::Isometry3d::Identity(); c.base_odom={1,4,0};return c;
}
static ObstacleLimits limits() { return {0,.15,1.5,.25,5,.1,.0,.0,1000000000,10000}; }
static MapSnapshot measured(ObstacleLayer& layer,SynchronizedCloud& c,Time now) {
  c.ray_origins_imu.assign(c.points_imu.size(),Vec3::Zero());
  return layer.update(c,now);
}
TEST(Obstacles, OccupiedUntilObservedFreeAndStaticNeverCleared) {
  auto map=field();map.cells[40*120+60]=0;
  ObstacleLayer layer(map,limits());
  auto c=scan(1000000000);c.points_imu={{2,0,.5},{.01,0,.5},{2,0,0},{NAN,0,0}};
  auto a=measured(layer,c,c.stamp_ns);
  ASSERT_TRUE(a.healthy);EXPECT_FALSE(pointFree(a,{3.01,4.01}));
  auto rev=a.version.map_revision;
  c.stamp_ns+=100000000;c.points_imu={{2,0,.5}};
  auto same=measured(layer,c,c.stamp_ns); EXPECT_EQ(same.version.map_revision,rev);
  c.stamp_ns+=100000000;c.points_imu.clear();
  auto hidden=measured(layer,c,c.stamp_ns);EXPECT_FALSE(pointFree(hidden,{3.01,4.01}));
  // The clearing ray must pass through the former 3D hit, not below it.
  c.stamp_ns+=100000000;c.points_imu={{4,0,1.0}};
  auto cleared=measured(layer,c,c.stamp_ns);EXPECT_TRUE(pointFree(cleared,{3.01,4.01}));
  EXPECT_FALSE(pointFree(cleared,{6.01,4.01}));
  EXPECT_FALSE(layer.snapshot(c.stamp_ns+2000000000).healthy);
  EXPECT_FALSE(measured(layer,c,c.stamp_ns-1).healthy);
}
TEST(Obstacles, YawProjectionReprojectionAndProcessIdentity) {
  ObstacleLayer layer(field(),limits());
  auto c=scan(1000000000);c.points_imu={{2,0,.5}};
  auto a=measured(layer,c,c.stamp_ns);
  c.stamp_ns+=100000000;
  c.T_odom_imu.linear()=Eigen::AngleAxisd(M_PI/2,Vec3::UnitZ()).toRotationMatrix();
  c.points_imu={{0,-2,.5}};
  auto b=measured(layer,c,c.stamp_ns);EXPECT_FALSE(pointFree(b,{3.01,4.01}));
  // No raw scan cache is needed to retain occluded occupancy across map correction.
  c.stamp_ns+=100000000;c.points_imu.clear();c.T_map_odom.translation()=Vec3(1,0,0);
  auto corrected=measured(layer,c,c.stamp_ns);EXPECT_FALSE(pointFree(corrected,{4.01,4.01}));
  c.stamp_ns+=100000000;c.version.instance_id=2;
  auto reset=measured(layer,c,c.stamp_ns);EXPECT_TRUE(pointFree(reset,{4.01,4.01}));
  EXPECT_FALSE(measured(layer,c,c.stamp_ns).healthy); // duplicate/non-increasing observation
}
TEST(Obstacles, SameVoxelMustRetainBothHitsUntilBothObservedFree) {
  ObstacleLayer layer(field(),limits());auto c=scan(1000000000);
  c.points_imu={{2.01,.01,.51},{2.09,.09,.51}};
  auto occupied=measured(layer,c,c.stamp_ns);ASSERT_FALSE(pointFree(occupied,{3.01,4.01}));
  c.stamp_ns+=100000000;c.points_imu={{4.18,.18,1.02}};
  auto partially_cleared=measured(layer,c,c.stamp_ns);
  EXPECT_FALSE(pointFree(partially_cleared,{3.01,4.01}));
}
TEST(Obstacles, InvalidRigidTransformAndUnrepresentableEvidenceStopUpdate) {
  ObstacleLayer layer(field(),limits());auto c=scan(1000000000);c.points_imu={{2,0,.5}};
  c.T_odom_imu.linear()(0,0)=2;
  EXPECT_FALSE(measured(layer,c,c.stamp_ns).healthy);
  c=scan(1100000000);c.points_imu={{2,0,.5}};c.T_odom_imu.translation().x()=1e100;
  EXPECT_FALSE(measured(layer,c,c.stamp_ns).healthy);
}

TEST(Obstacles, MapCorrectionRetainsOccludedOdomEvidence) {
  ObstacleLayer layer(field(),limits());auto c=scan(1000000000);c.points_imu={{2,0,.5}};
  ASSERT_FALSE(pointFree(measured(layer,c,c.stamp_ns),{3.01,4.01}));
  c.stamp_ns+=100000000;c.version.frame_revision++;c.T_map_odom.translation().x()=.5;c.points_imu.clear();
  auto corrected=measured(layer,c,c.stamp_ns);ASSERT_TRUE(corrected.healthy);
  EXPECT_FALSE(pointFree(corrected,{3.51,4.01}));
}
TEST(Obstacles, UnmeasuredRayOriginCannotClearOccupiedEvidence) {
  ObstacleLayer layer(field(),limits());auto c=scan(1000000000);c.points_imu={{2,0,.5}};
  ASSERT_FALSE(pointFree(measured(layer,c,c.stamp_ns),{3.01,4.01}));
  c.stamp_ns+=100000000;c.points_imu={{4,0,1}};
  // Deskewed endpoints alone do not specify a physical line of sight.
  c.ray_origins_imu.clear();auto retained=layer.update(c,c.stamp_ns);
  EXPECT_FALSE(pointFree(retained,{3.01,4.01}));
  c.stamp_ns+=100000000;c.ray_origins_imu={{0,1,0}};
  retained=layer.update(c,c.stamp_ns);EXPECT_FALSE(pointFree(retained,{3.01,4.01}));
}

TEST(Obstacles, DynamicEvidenceExpiresAfterConfiguredTtlWhileStaticRemains) {
  auto map=field();map.cells[40*120+60]=0;
  auto l=limits();l.evidence_ttl_ns=2000000000;
  ObstacleLayer layer(map,l);
  auto c=scan(1000000000);c.points_imu={{2,0,.5}};
  auto first=layer.update(c,c.stamp_ns);
  ASSERT_TRUE(first.healthy);
  EXPECT_FALSE(pointFree(first,{3.01,4.01}));
  EXPECT_FALSE(pointFree(first,{6.05,4.05}));

  c.stamp_ns=2500000000;c.points_imu.clear();
  auto mid=layer.update(c,c.stamp_ns);
  ASSERT_TRUE(mid.healthy);
  EXPECT_FALSE(pointFree(mid,{3.01,4.01}));
  EXPECT_FALSE(pointFree(mid,{6.05,4.05}));

  c.stamp_ns=3100000000;c.points_imu.clear();
  auto expired=layer.update(c,c.stamp_ns);
  ASSERT_TRUE(expired.healthy);
  EXPECT_TRUE(pointFree(expired,{3.01,4.01}));
  EXPECT_FALSE(pointFree(expired,{6.05,4.05}));

  auto bad=limits();bad.evidence_ttl_ns=-1;
  EXPECT_THROW(ObstacleLayer(map,bad),std::invalid_argument);
}

TEST(Obstacles, LocalGroundHeightFiltersTiltedMapFloorWhileKeepingRealObstacle) {
  auto map=field();
  auto c=scan(1000000000);
  c.T_odom_imu.translation()=Vec3(1,2,0);
  c.base_odom={1,2,0};
  c.T_map_odom.linear()=Eigen::AngleAxisd(2.5*M_PI/180.0,Vec3::UnitX()).toRotationMatrix();
  // Floor point 4.0 m ahead in +Y (z=-0.37 in gravity-aligned odom -> map z rises above ground_z+0.15).
  // Real obstacle 0.30 m above floor at 3.0 m ahead in +Y (z=-0.07 in odom).
  c.points_imu={{0,4.0,-0.37},{0,3.0,-0.07}};

  auto global_lim=limits();
  global_lim.ground_z=-0.37;
  global_lim.base_height_above_ground=0.0;
  ObstacleLayer global_layer(map,global_lim);
  auto global_out=global_layer.update(c,c.stamp_ns);
  ASSERT_TRUE(global_out.healthy);
  EXPECT_FALSE(pointFree(global_out,{1.01,6.01}));

  auto local_lim=global_lim;
  local_lim.base_height_above_ground=0.37;
  ObstacleLayer local_layer(map,local_lim);
  auto local_out=local_layer.update(c,c.stamp_ns);
  ASSERT_TRUE(local_out.healthy);
  EXPECT_TRUE(pointFree(local_out,{1.01,6.01}));
  EXPECT_FALSE(pointFree(local_out,{1.01,5.00}));

  auto neg=local_lim;neg.base_height_above_ground=-0.1;
  EXPECT_THROW(ObstacleLayer(map,neg),std::invalid_argument);
  auto nan_lim=local_lim;nan_lim.base_height_above_ground=NAN;
  EXPECT_THROW(ObstacleLayer(map,nan_lim),std::invalid_argument);
}
