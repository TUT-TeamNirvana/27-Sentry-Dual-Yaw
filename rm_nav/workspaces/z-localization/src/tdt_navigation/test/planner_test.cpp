#include <gtest/gtest.h>
#include "tdt_navigation/planner.hpp"
using namespace tdt_navigation;
static MapSnapshot field(bool sealed=false) {
  auto m=fromOccupancy(120,80,.1,{-2,-3},std::vector<int8_t>(9600,0));
  for(int y=0;y<80;++y)if(sealed||y<25||y>55)m.cells[y*120+60]=0;
  m.version={1,2,3,4,0};m.stamp_ns=1000000000;return m;
}
static BaseState start() { BaseState s;s.stamp_ns=1000000000;s.position_map={0,1};s.velocity_map.setZero();s.trusted=true;s.version={1,2,3,0,0};return s; }
static PlannerLimits limits(){return {1,1,1,1,8,.1,.05,1000000000};}
TEST(Planner, ActualSearchAndOptimizerPreserveContinuousGoal) {
  auto m=field();auto s=start();Goal g{{8.023,1.047},7};
  auto p=plan(s,g,m,limits(),s.stamp_ns);
  ASSERT_TRUE(p.success)<<p.reason;
  EXPECT_LT((p.path_map.back()-g.position_map).norm(),1e-6);
  EXPECT_LT((p.path_map.front()-s.position_map).norm(),1e-6);
  for(size_t i=1;i<p.path_map.size();++i)ASSERT_TRUE(segmentFree(m,p.path_map[i-1],p.path_map[i]));
  // A newly observed blocking car must reach both search and SFC/optimizer.
  for(int y=34;y<46;++y)for(int x=35;x<45;++x)m.cells[y*120+x]=0;
  auto detour=plan(s,g,m,limits(),s.stamp_ns);
  ASSERT_TRUE(detour.success)<<detour.reason;
  for(size_t i=1;i<detour.path_map.size();++i)ASSERT_TRUE(segmentFree(m,detour.path_map[i-1],detour.path_map[i]));
  EXPECT_FALSE(plan(s,g,field(true),limits(),s.stamp_ns).success);
}
TEST(Planner, RejectInvalidResultsAndRecertifyOnlyMapChanges) {
  auto s=start();auto m=field();Goal g{{8,1},7};
  PlanResult p; p.success=true;p.version={1,2,3,1,7};p.created_ns=s.stamp_ns;
  p.path_map={s.position_map,g.position_map};
  ASSERT_TRUE(certify(p,s,g,m,s.stamp_ns,1000000000));
  EXPECT_EQ(p.version.map_revision,m.version.map_revision);
  auto changed=s;changed.version.instance_id++;
  EXPECT_FALSE(certify(p,changed,g,m,s.stamp_ns,1000000000));
  changed=s;changed.version.frame_revision++;
  EXPECT_FALSE(certify(p,changed,g,m,s.stamp_ns,1000000000));
  EXPECT_FALSE(certify(p,s,Goal{g.position_map,8},m,s.stamp_ns,1000000000));
  EXPECT_FALSE(certify(p,s,g,m,s.stamp_ns+2000000000,1000000000));
  p.success=false;EXPECT_FALSE(certify(p,s,g,m,s.stamp_ns,1000000000));
  p.success=true;p.path_map[1].x()=NAN;EXPECT_FALSE(certify(p,s,g,m,s.stamp_ns,1000000000));
  EXPECT_FALSE(plan(s,Goal{{INFINITY,0},7},m,limits(),s.stamp_ns).success);
  EXPECT_FALSE(plan(s,Goal{{100,0},7},m,limits(),s.stamp_ns).success);
  auto l=limits();l.iterations=0;EXPECT_FALSE(plan(s,g,m,l,s.stamp_ns).success);
}

TEST(Planner, RecertificationConnectsCurrentBranchAfterTurn) {
  auto m=fromOccupancy(40,40,.1,{0,0},std::vector<int8_t>(1600,0));
  auto b=start();b.position_map={2,1.8};b.version={1,2,3,0,0};m.version=b.version;
  m.cells[14*40+15]=0;Goal g{{2,3},1};PlanResult p;
  p.success=true;p.version=b.version;p.version.goal_revision=1;p.created_ns=b.stamp_ns;
  p.path_map={{1,1},{2,1},{2,3}};
  EXPECT_TRUE(certify(p,b,g,m,b.stamp_ns,1000000000,1));
}
TEST(Planner, ContinuousEndpointsInSameFreeCellStillReachOptimizer) {
  auto m=field();auto b=start();b.position_map={.011,1.011};Goal g{{.023,1.027},8};
  auto p=plan(b,g,m,limits(),b.stamp_ns);ASSERT_TRUE(p.success)<<p.reason;
  EXPECT_LT((p.path_map.back()-g.position_map).norm(),1e-8);
  for(size_t i=1;i<p.path_map.size();++i)ASSERT_TRUE(segmentFree(m,p.path_map[i-1],p.path_map[i]));
}
TEST(Planner, CompletedOverBudgetResultIsNeverExecutable) {
  auto m=field();auto b=start();auto l=limits();l.budget_s=1e-9;
  auto p=plan(b,Goal{{8,1},9},m,l,b.stamp_ns,31);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.request_id,31u);
  EXPECT_NE(p.reason.find("budget exceeded"),std::string::npos);
}
