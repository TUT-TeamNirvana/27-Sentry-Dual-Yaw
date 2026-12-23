#include <gtest/gtest.h>
#include "tdt_navigation/core.hpp"
using namespace tdt_navigation;
TEST(GridMap, AsymmetricImageAndOccupancySemantics) {
  auto m=fromImage(3,2,.1,{1,2},{0,255,255,255,255,0});
  EXPECT_EQ(m.cells,(std::vector<uint8_t>{255,255,0,0,255,255}));
  EXPECT_FALSE(pointFree(m,{1.01,2.11})); EXPECT_FALSE(pointFree(m,{1.21,2.01}));
  EXPECT_TRUE(pointFree(m,{1.01,2.01}));
  auto r=fromOccupancy(3,2,.05,{-1,-2},{0,100,-1,0,0,0});
  EXPECT_EQ(r.cells,(std::vector<uint8_t>{255,0,0,255,255,255}));
  EXPECT_FALSE(pointFree(r,{-1.001,-2}));
  EXPECT_FALSE(pointFree(r,{-1+3*.05,-2}));
  EXPECT_FALSE(pointFree(r,{NAN,0}));
  EXPECT_THROW(fromImage(3,2,0,{0,0},std::vector<uint8_t>(6,255)),std::invalid_argument);
  EXPECT_THROW(fromImage(3,2,.1,{0,0},{255}),std::invalid_argument);
  EXPECT_THROW(fromImage(3,2,.1,{NAN,0},std::vector<uint8_t>(6,255)),std::invalid_argument);
  EXPECT_THROW(fromImage(3,2,.1,{0,0},std::vector<uint8_t>(6,127)),std::invalid_argument);
}
TEST(GridMap, OneInflationClosesNarrowCorridorAndMapBoundary) {
  auto raw=fromOccupancy(20,20,.1,{0,0},std::vector<int8_t>(400,0));
  for(int y=0;y<20;++y) { raw.cells[y*20+7]=0;raw.cells[y*20+12]=0; }
  auto hard=buildHardGrid(raw,.25,.02);
  EXPECT_FALSE(pointFree(hard,{1,1})); EXPECT_FALSE(pointFree(hard,{.01,.01}));
  EXPECT_THROW(buildHardGrid(hard,.25,.02),std::invalid_argument);
  EXPECT_TRUE(pointFree(raw,{1,1}));
}
TEST(GridMap, ContinuousSegmentSupercoverRejectsCornerCut) {
  auto m=fromOccupancy(3,3,1,{0,0},std::vector<int8_t>(9,0));
  m.cells[1]=0;
  EXPECT_FALSE(segmentFree(m,{.5,.5},{1.5,1.5}));
  EXPECT_TRUE(segmentFree(m,{.1,.1},{.1,2.9}));
  EXPECT_FALSE(segmentFree(m,{-.1,.1},{.1,.1}));
  EXPECT_FALSE(segmentFree(m,{.1,.1},{INFINITY,.1}));
}
TEST(GridMap, NearVerticalSegmentEndingOnGridCornerDoesNotOvershoot) {
  auto m=fromOccupancy(80,80,.1,{-2,-2},std::vector<int8_t>(6400,0));
  EXPECT_TRUE(segmentFree(m,{1.0001624475022597,.71614490042097678},{1,1}));
}
TEST(GridMap, InflationMatchesCellSquareReference) {
  for(double radius:{0.,.035,.05*std::sqrt(2.),.05*std::sqrt(5.),.15,.35,.4}) {
    auto m=fromOccupancy(31,27,.05,{-1,-2},std::vector<int8_t>(31*27,0));
    for(int i=0;i<int(m.cells.size());++i)if((i*31+7)%97==0)m.cells[i]=0;
    const auto result=buildHardGrid(m,radius,.02);const double r=radius+.02;
    for(int y=0;y<27;++y)for(int x=0;x<31;++x){
      bool blocked=std::min({x+.5,y+.5,31-x-.5,27-y-.5})*.05<=r;
      for(int oy=0;oy<27;++oy)for(int ox=0;ox<31;++ox)if(m.cells[oy*31+ox]==0&&
        std::hypot(std::max(0.,std::abs(x-ox)-1.),std::max(0.,std::abs(y-oy)-1.))*.05<=r)blocked=true;
      ASSERT_EQ(result.cells[y*31+x],blocked?0:255)<<"radius="<<radius<<" xy="<<x<<","<<y;
    }
  }
}
