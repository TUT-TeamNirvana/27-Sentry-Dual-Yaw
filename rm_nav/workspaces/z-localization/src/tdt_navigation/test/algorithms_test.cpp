#include <gtest/gtest.h>
#include "yastar.hpp"
#include "kinodynamicAstar.hpp"
#include "minimumSnap.hpp"
#include <chrono>

TEST(TdtAlgorithms, WallGapAndSealedWall) {
  std::vector<unsigned char> grid(120 * 80, 255);
  for (int y = 0; y < 80; ++y)
    if (y < 30 || y > 50) grid[y * 120 + 60] = 0;
  YAstar search(120, 80, 0.1f, 0.f, 0.f);
  search.setCostWeight(0.f);
  search.setMap(120, 80, grid.data());
  search.initCostMap();
  auto path = search.search({2.f, 4.f}, {10.f, 4.f});
  ASSERT_GT(path.size(), 1u);
  for (size_t i = 1; i < path.size(); ++i) {
    const int n = std::max(1, static_cast<int>(std::ceil((path[i]-path[i-1]).norm()/0.025)));
    for (int k = 0; k <= n; ++k) {
      auto p = (path[i-1] + (path[i]-path[i-1]) * (float(k)/n)).eval();
      int x = std::floor(p.x()/0.1), y = std::floor(p.y()/0.1);
      ASSERT_GE(x, 0); ASSERT_LT(x, 120); ASSERT_GE(y, 0); ASSERT_LT(y, 80);
      ASSERT_EQ(grid[y*120+x], 255);
    }
  }
  for (int y = 0; y < 80; ++y) grid[y*120+60] = 0;
  search.setMap(120, 80, grid.data());
  search.initCostMap();
  auto failed = search.search({2.f, 4.f}, {10.f, 4.f});
  // Upstream's documented failure sentinel is the start point, not an empty vector.
  ASSERT_EQ(failed.size(), 1u);
  EXPECT_GT((failed.back()-Eigen::Vector2f(10,4)).norm(), 1.f);
}

TEST(TdtAlgorithms, CorridorOptimizerActuallySolvesAndReportsFailure) {
  MinimumSnap optimizer;
  MinimumSnap::Map map = MinimumSnap::Map::Constant(80,120,255);
  optimizer.setMap(map, 0.1f, 0.f, 0.f);
  optimizer.setStrictCollision(true);
  optimizer.setTL(1.0);
  MinimumSnap::SolveInput input;
  input.setBackend(MinimumSnap::Backend::OSQPCorridor);
  input.setPath({{2,4},{4,4},{6,4}});
  input.setMaxSpeed(1.0); input.setMaxAcc(1.0);
  input.setMaxCorridorRange(1.0);
  input.setInitVel({0,0});
  auto result = optimizer.solve(input);
  ASSERT_TRUE(result.success);
  ASSERT_GT(result.path.size(), 1u);
  for (auto& p : result.path) EXPECT_TRUE(p.allFinite());
  for (size_t i=1; i<result.path.size(); ++i)
    EXPECT_FALSE(optimizer.lineInObsticle(result.path[i-1],result.path[i]));
  input.setCollisionCheckIter(0);
  EXPECT_FALSE(optimizer.solve(input).success);
  MinimumSnap::SolveInput empty;
  EXPECT_FALSE(optimizer.solve(empty).success);
}
