#include <tdt_navigation/core.hpp>
#include <yastar.hpp>
#include <minimumSnap.hpp>
int main() {
  auto m=tdt_navigation::fromOccupancy(3,2,.1,{0,0},{0,100,0,0,0,0});
  if(!tdt_navigation::pointFree(m,{.01,.01})||tdt_navigation::pointFree(m,{.11,.01}))return 1;
  YAstar search(3,2,.1,0,0);search.setMap(3,2,m.cells.data());search.setCostWeight(1);
  auto p=search.search({0,0},{.2,.1});
  MinimumSnap solver;MinimumSnap::SolveInput empty;
  return p.size()>1&&!solver.solve(empty).success?0:2;
}
