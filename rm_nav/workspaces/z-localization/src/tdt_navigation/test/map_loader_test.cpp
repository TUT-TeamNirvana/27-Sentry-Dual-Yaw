#include <gtest/gtest.h>
#include "tdt_navigation/map_loader.hpp"
TEST(MapLoader, ImportedMapAxesDimensionsAndStrictMetadata) {
  auto m=tdt_navigation::loadMap(MAP_FIXTURE);
  EXPECT_EQ(m.width,512u);EXPECT_EQ(m.height,352u);EXPECT_DOUBLE_EQ(m.resolution_m,.025);
  EXPECT_EQ(m.origin_map,tdt_navigation::Vec2(-.4,-.4));
  EXPECT_FALSE(m.inflated);EXPECT_FALSE(tdt_navigation::pointFree(m,{-.3,-.3}));
  EXPECT_THROW(tdt_navigation::loadMap("/nonexistent/map.yaml"),std::exception);
}
