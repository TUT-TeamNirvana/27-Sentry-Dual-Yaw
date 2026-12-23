#include "yastar.hpp"
#include "minimumSnap.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <vector>

int main() {
  using Clock=std::chrono::steady_clock;
  std::vector<uint8_t> data(120*80,255);
  for(int y=0;y<80;++y)if(y<25||y>55)data[y*120+60]=0;
  std::vector<double> search_ms,optimizer_ms;
  for(int run=-1;run<100;++run) {
    YAstar search(120,80,.1,0,0);search.setCostWeight(1);search.setMap(120,80,data.data());
    auto a=Clock::now();auto raw=search.search({2,4},{10,4});
    if(raw.size()<2)return 1;
    auto points=search.simplifyPath(raw,.05);auto b=Clock::now();
    MinimumSnap snap;MinimumSnap::Map map(80,120);std::copy(data.begin(),data.end(),map.data());
    snap.setMap(map,.1,0,0);snap.setStrictCollision(true);snap.setTL(.5);snap.setDt(.05);
    MinimumSnap::SolveInput input;input.setBackend(MinimumSnap::Backend::OSQPCorridor);
    input.setPath(points);input.setInitVel({0,0});input.setMaxSpeed(1);input.setMaxAcc(1);
    input.setMaxCorridorRange(1);input.setCollisionCheckIter(8);
    auto result=snap.solve(input);auto c=Clock::now();
    if(!result.success||result.path.size()<2)return 2;
    for(size_t i=1;i<result.path.size();++i)if(snap.lineInObsticle(result.path[i-1],result.path[i]))return 3;
    if(run>=0){search_ms.push_back(std::chrono::duration<double,std::milli>(b-a).count());optimizer_ms.push_back(std::chrono::duration<double,std::milli>(c-b).count());}
  }
  std::cout<<"module,n,p50_ms,p95_ms,p99_ms,max_ms\n";
  for(auto pair:{std::make_pair("search_and_simplify",search_ms),std::make_pair("OSQPCorridor",optimizer_ms)}) {
    auto v=pair.second;std::sort(v.begin(),v.end());
    auto q=[&](double p){return v.at(size_t(std::ceil(p*v.size()))-1);};
    std::cout<<pair.first<<","<<v.size()<<","<<q(.5)<<","<<q(.95)<<","<<q(.99)<<","<<v.back()<<"\n";
  }
}
