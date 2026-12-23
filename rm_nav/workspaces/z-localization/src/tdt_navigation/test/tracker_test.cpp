#include <gtest/gtest.h>
#include "tdt_navigation/tracker.hpp"
using namespace tdt_navigation;
static TrackingLimits limits() {return {1,2,4,.3,2,.03,.05,.5,.02,.02,.02,50000000,2000000000};}
static BaseState base() {BaseState b;b.position_map={0,0};b.velocity_map.setZero();b.trusted=true;b.version={1,1,1,0,1};b.stamp_ns=1000000000;return b;}
static MapSnapshot grid() { auto m=fromOccupancy(80,80,.1,{-2,-2},std::vector<int8_t>(6400,0));m.version={1,1,1,0,1};return m; }
static PlanResult path() {PlanResult p;p.success=true;p.version={1,1,1,0,1};p.created_ns=1000000000;p.path_map={{0,0},{0,0},{1,0},{1,1}};return p;}
TEST(Tracker, SpeedVectorAccelerationAndStaleness) {
  Tracker tracker;auto b=base();auto p=path();auto l=limits();
  for(int i=0;i<20;++i) {
    auto v=tracker.track(p,b,grid(),l,b.stamp_ns);
    ASSERT_TRUE(v.valid);EXPECT_LE(std::hypot(v.vx,v.vy),1.0+1e-12);
    EXPECT_LE((Vec2(v.vx,v.vy)-b.velocity_map).norm(),l.max_acc*.02+1e-10);
    b.velocity_map={v.vx,v.vy};b.position_map+=b.velocity_map*.02;b.stamp_ns+=20000000;
  }
  EXPECT_FALSE(tracker.track(p,b,grid(),l,b.stamp_ns+50000001).valid);
  p.success=false;EXPECT_FALSE(tracker.track(p,b,grid(),l,b.stamp_ns).valid);
  p.success=true;b.velocity_map.x()=NAN;EXPECT_FALSE(tracker.track(p,b,grid(),l,b.stamp_ns).valid);
  b=base();p=path();p.path_map={{0,0},{1,1}};
  for(int i=0;i<50;++i){b.stamp_ns+=20000000;auto v=tracker.track(p,b,grid(),l,b.stamp_ns);EXPECT_LE(std::hypot(v.vx,v.vy),1.0+1e-12);}
  l.position_tolerance=.1;EXPECT_THROW(tracker.track(p,b,grid(),l,b.stamp_ns),std::invalid_argument);
  l=limits();l.max_speed=2.3;EXPECT_NO_THROW(validateTracking(l));
  l.max_speed=2.6;EXPECT_THROW(validateTracking(l),std::invalid_argument);
}
TEST(Tracker, BoundedModelConvergesAndTranslationMustSettle) {
  Tracker tracker;ArrivalHistory history;auto b=base();auto p=path();auto l=limits();
  Goal goal{{1,1},1};bool reached=false;
  for(int i=0;i<2000;++i) {
    p.created_ns=b.stamp_ns; // external recertification keeps the same geometric plan fresh
    auto v=tracker.track(p,b,grid(),l,b.stamp_ns);ASSERT_TRUE(v.valid)<<"step="<<i<<" p="<<b.position_map.transpose()<<" v="<<b.velocity_map.transpose();
    b.velocity_map={v.vx,v.vy};b.position_map+=b.velocity_map*.02;
    if(arrived(goal,b,l,history,b.stamp_ns)){reached=true;break;}
    b.stamp_ns+=20000000;
  }
  EXPECT_TRUE(reached);EXPECT_LE((b.position_map-goal.position_map).norm(),.03);
  history={};b.position_map=goal.position_map;b.velocity_map={.2,0};
  EXPECT_FALSE(arrived(goal,b,l,history,b.stamp_ns));
  b.velocity_map.setZero();EXPECT_FALSE(arrived(goal,b,l,history,b.stamp_ns));
  b.stamp_ns+=500000000;EXPECT_TRUE(arrived(goal,b,l,history,b.stamp_ns));
  b.version.frame_revision++;EXPECT_FALSE(arrived(goal,b,l,history,b.stamp_ns));
}
TEST(Tracker, FaultRecoveryStartsFromMeasuredVelocity) {
  Tracker tracker;auto b=base();auto p=path();auto l=limits();
  b.velocity_map={.5,0};auto moving=tracker.track(p,b,grid(),l,b.stamp_ns);ASSERT_TRUE(moving.valid);
  EXPECT_GT(moving.vx,.4);
  b.stamp_ns+=20000000;b.trusted=false;EXPECT_FALSE(tracker.track(p,b,grid(),l,b.stamp_ns).valid);
  b.trusted=true;b.velocity_map.setZero();b.stamp_ns+=20000000;
  auto recovered=tracker.track(p,b,grid(),l,b.stamp_ns);
  ASSERT_TRUE(recovered.valid);EXPECT_NEAR(std::hypot(recovered.vx,recovered.vy),0,1e-12);
}
TEST(Tracker, UncertifiedCornerChordMustStop) {
  Tracker tracker;auto b=base();auto p=path();auto l=limits();
  auto m=fromOccupancy(30,30,.1,{0,0},std::vector<int8_t>(900,0));
  m.version=b.version;m.stamp_ns=b.stamp_ns;m.cells[11*30+19]=0;
  p.path_map={{1,1},{2,1},{2,2}};b.position_map={1.85,1};b.velocity_map={.5,.5};
  ASSERT_TRUE(segmentFree(m,p.path_map[0],p.path_map[1]));
  ASSERT_TRUE(segmentFree(m,p.path_map[1],p.path_map[2]));
  auto command=tracker.track(p,b,m,l,b.stamp_ns);
  EXPECT_FALSE(command.valid);
}
TEST(Tracker, CurveAheadReducesSpeedBeforeCorner) {
  auto l=limits();l.max_speed=2.0;l.max_acc=3.0;l.braking=1.8;l.lookahead=0.35;
  auto m=grid();
  auto run=[&](std::vector<Vec2> pts) {
    Tracker tr;auto b=base();b.position_map={0.35,0};b.velocity_map={1.5,0};
    PlanResult p;p.success=true;p.version=b.version;p.created_ns=b.stamp_ns;p.path_map=std::move(pts);
    double speed=0;
    for(int i=0;i<9;++i) {
      p.created_ns=b.stamp_ns;
      auto v=tr.track(p,b,m,l,b.stamp_ns);
      EXPECT_TRUE(v.valid)<<"step="<<i;
      speed=std::hypot(v.vx,v.vy);
      b.velocity_map={v.vx,v.vy};b.position_map+=b.velocity_map*.02;b.stamp_ns+=20000000;
    }
    return speed;
  };
  EXPECT_GT(run({{0,0},{3,0}}),1.5);
  EXPECT_LT(run({{0,0},{0.85,0},{0.85,2.4}}),1.3);
}
