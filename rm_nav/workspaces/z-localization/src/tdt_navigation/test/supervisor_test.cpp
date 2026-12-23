#include <gtest/gtest.h>
#include "tdt_navigation/supervisor.hpp"
using namespace tdt_navigation;
static RuntimeInputs healthy() {
  RuntimeInputs i;i.now=1000000000;i.base.stamp_ns=i.now;i.cloud_stamp=i.now;i.bridge_stamp=i.now;
  i.base.position_map={1,1};i.base.velocity_map={0,0};i.base.trusted=true;i.base.version={1,2,3,0,0};
  i.map=fromOccupancy(40,40,.1,{0,0},std::vector<int8_t>(1600,0));i.map.version=i.base.version;i.map.stamp_ns=i.now;
  i.goal=Goal{{2,1},1};i.bridge_ready=true;i.orientation_version=i.base.version;
  return i;
}
TEST(Supervisor, NoRouteRetainsGoalAndRateLimitsRetry) {
  Supervisor s({50000000,200000000,100000000,500000000,1000000000,4,.1});auto i=healthy();
  auto first=s.step(i);EXPECT_TRUE(first.request_plan);EXPECT_FALSE(first.motion_allowed);
  i.completed=PlanResult{};
  auto blocked=s.step(i);EXPECT_EQ(blocked.state,NavState::BLOCKED);EXPECT_FALSE(blocked.request_plan);
  i.completed.reset();i.now+=500000000;i.base.stamp_ns=i.now;i.cloud_stamp=i.now;i.bridge_stamp=i.now;
  EXPECT_TRUE(s.step(i).request_plan);
}
TEST(Supervisor, FreshInputsAtomicFrameAndImmediateCollisionGate) {
  Supervisor s({50000000,200000000,100000000,500000000,1000000000,4,.1});auto i=healthy();
  auto request=s.step(i);EXPECT_FALSE(request.motion_allowed);
  PlanResult p;p.success=true;p.request_id=request.request_id;p.version=i.base.version;p.version.goal_revision=1;p.created_ns=i.now;p.path_map={{1,1},{2,1}};
  i.completed=p;auto moving=s.step(i);ASSERT_TRUE(moving.motion_allowed);EXPECT_EQ(moving.state,NavState::MOVING);
  i.completed.reset();i.map.version.map_revision++;
  EXPECT_TRUE(s.step(i).motion_allowed); // observation/content changes alone cannot starve planning
  i.map.cells[10*40+15]=0;
  EXPECT_FALSE(s.step(i).motion_allowed); // immediate even before retry period
  i.map.cells[10*40+15]=255;i.base.version.frame_revision++;
  EXPECT_EQ(s.step(i).state,NavState::FAULT);
  i.map.version=i.base.version;i.orientation_version=i.base.version;i.completed=p;
  EXPECT_FALSE(s.step(i).motion_allowed); // old completed plan must never resurrect
  i.cloud_stamp=i.now-200000001;EXPECT_EQ(s.step(i).state,NavState::FAULT);
  i.cloud_stamp=i.now;i.bridge_ready=false;EXPECT_EQ(s.step(i).state,NavState::FAULT);
  i.bridge_ready=true;i.goal.reset();EXPECT_FALSE(s.step(i).motion_allowed);
}
TEST(Supervisor, CompletionBeforeFaultCannotResurrect) {
  Supervisor s({50000000,200000000,100000000,500000000,1000000000,4,.1});auto i=healthy();
  auto request=s.step(i);ASSERT_TRUE(request.request_plan);
  PlanResult old;old.success=true;old.request_id=request.request_id;old.version=i.base.version;old.version.goal_revision=1;old.created_ns=i.now;old.path_map={{1,1},{2,1}};
  i.bridge_ready=false;EXPECT_EQ(s.step(i).state,NavState::FAULT);
  i.bridge_ready=true;i.completed=old;
  EXPECT_FALSE(s.step(i).motion_allowed);
}
TEST(Supervisor, ReplacementPlanStartsAtItsOwnFirstSegment) {
  Supervisor s({50000000,200000000,100000000,500000000,1000000000,4,.1});auto i=healthy();
  auto request=s.step(i);ASSERT_TRUE(request.request_plan);
  PlanResult p;p.success=true;p.request_id=request.request_id;p.version=i.base.version;p.version.goal_revision=1;
  p.created_ns=i.now;p.path_map={{1,1},{2,1}};i.completed=p;i.active_segment=9;
  EXPECT_TRUE(s.step(i).motion_allowed);
}
TEST(Supervisor, FailedReplanRetainsStillCertifiedActivePlan) {
  Supervisor s({50000000,200000000,100000000,500000000,1000000000,4,.1});auto i=healthy();
  auto req1=s.step(i);ASSERT_TRUE(req1.request_plan);
  PlanResult p;p.success=true;p.request_id=req1.request_id;p.version=i.base.version;p.version.goal_revision=1;
  p.created_ns=i.now;p.path_map={{1,1},{2,1}};i.completed=p;
  ASSERT_TRUE(s.step(i).motion_allowed);
  i.completed.reset();i.now+=500000000;i.base.stamp_ns=i.now;i.cloud_stamp=i.now;i.bridge_stamp=i.now;
  auto req2=s.step(i);ASSERT_TRUE(req2.request_plan);
  PlanResult failed;failed.success=false;failed.request_id=req2.request_id;i.completed=failed;
  auto after_fail=s.step(i);
  EXPECT_TRUE(after_fail.motion_allowed);EXPECT_EQ(after_fail.state,NavState::MOVING);
  i.completed.reset();i.map.cells[10*40+15]=0;
  auto blocked=s.step(i);
  EXPECT_FALSE(blocked.motion_allowed);EXPECT_EQ(blocked.state,NavState::BLOCKED);
}
