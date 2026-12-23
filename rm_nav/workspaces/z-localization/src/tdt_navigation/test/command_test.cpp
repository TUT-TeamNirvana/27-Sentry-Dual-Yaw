#include <gtest/gtest.h>
#include "tdt_navigation/command.hpp"
using namespace tdt_navigation;
TEST(Command, AtomicFrameExpiryFiniteAndOneMetreLimit) {
  MapVelocity v;v.stamp_ns=1000000000;v.valid=true;v.version={42,2,3,4,5};v.vx=.6;v.vy=.8;
  auto c=command(v,v.version,1.2,100000000,1000000000,7);
  EXPECT_TRUE(c.valid);EXPECT_EQ(c.sequence,7u);EXPECT_EQ(c.version.instance_id,42u);
  EXPECT_FALSE(command(v,v.version,1.2,100000000,1100000001,8).valid);
  auto wrong=v.version;wrong.frame_revision++;
  EXPECT_FALSE(command(v,wrong,1.2,100000000,1000000000,9).valid);
  v.vx=2.3;v.vy=0;EXPECT_TRUE(command(v,v.version,1.2,100000000,1000000000,10).valid);
  v.vx=2.0;v.vy=1.6;EXPECT_FALSE(command(v,v.version,1.2,100000000,1000000000,11).valid);
  v.vx=NAN;auto invalid=command(v,v.version,1.2,100000000,1000000000,12);
  EXPECT_FALSE(invalid.valid);EXPECT_EQ(invalid.vx,0);EXPECT_EQ(invalid.vy,0);
}
