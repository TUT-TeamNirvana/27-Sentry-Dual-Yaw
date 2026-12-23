#include "tdt_navigation/planner.hpp"
#include "yastar.hpp"
#include "minimumSnap.hpp"
#include <chrono>
#include <cmath>
namespace tdt_navigation {
bool certify(PlanResult& p,const BaseState& b,const Goal& g,const MapSnapshot& m,Time now,Time age,size_t active_segment) {
  if(!p.success||!b.trusted||!m.healthy||!b.position_map.allFinite()||!b.velocity_map.allFinite()||
     !g.position_map.allFinite()||!sameFrame(p.version,b.version)||!sameFrame(p.version,m.version)||
     p.version.goal_revision!=g.revision||!fresh(now,p.created_ns,age)||p.path_map.size()<2||
     (p.path_map.back()-g.position_map).norm()>1e-5||active_segment>=p.path_map.size()-1)return false;
  const Vec2 delta=p.path_map[active_segment+1]-p.path_map[active_segment];
  const double t=delta.squaredNorm()>0?std::clamp((b.position_map-p.path_map[active_segment]).dot(delta)/delta.squaredNorm(),0.,1.):0;
  const Vec2 connection=p.path_map[active_segment]+t*delta;
  if(!segmentFree(m,b.position_map,connection))return false;
  for(size_t i=1;i<p.path_map.size();++i)
    if(!segmentFree(m,p.path_map[i-1],p.path_map[i]))return false;
  p.version.map_revision=m.version.map_revision;return true;
}
PlanResult plan(const BaseState& b,const Goal& g,const MapSnapshot& m,const PlannerLimits& l,Time now,uint64_t request_id) {
  PlanResult p;p.created_ns=now;p.request_id=request_id;p.version=m.version;p.version.goal_revision=g.revision;
  p.reason="invalid input, limits, version or endpoints";
  for(double x:{l.max_speed,l.max_acc,l.budget_s,l.corridor_range,l.sample_dt,l.simplify_m})
    if(!std::isfinite(x)||x<=0)return p;
  if(l.max_speed>2.5||l.iterations<=0||l.iterations>100||l.result_age_ns<=0||!b.trusted||!b.velocity_map.allFinite()||
     !m.healthy||!sameFrame(b.version,m.version)||!pointFree(m,b.position_map)||!pointFree(m,g.position_map))return p;
  validateGrid(m);
  const auto begin=std::chrono::steady_clock::now();
  // All library coordinates are local to this snapshot. The final continuous
  // map-frame endpoints and every segment are checked by the integration layer.
  YAstar search(m.width,m.height,m.resolution_m,0,0);
  search.setCostWeight(1);
  search.setMap(m.width,m.height,const_cast<uint8_t*>(m.cells.data()));
  auto raw=search.search((b.position_map-m.origin_map).cast<float>(),(g.position_map-m.origin_map).cast<float>());
  if(raw.size()<2) {
    // YAstar returns one node both for no-route and for a zero-edge route
    // within one cell. Distinguish them geometrically, retaining continuous
    // endpoints for OSQPCorridor; a failed search across cells is still rejected.
    const auto start_local=(b.position_map-m.origin_map).cast<float>().eval();
    const auto goal_local=(g.position_map-m.origin_map).cast<float>().eval();
    const bool same_cell=(start_local.array()/float(m.resolution_m)).cast<int>().matrix()==
                         (goal_local.array()/float(m.resolution_m)).cast<int>().matrix();
    if(raw.size()!=1||!same_cell||!segmentFree(m,b.position_map,g.position_map)) {p.reason="T-DT search: no route";return p;}
    if((b.position_map-g.position_map).norm()<1e-8) {
      p.path_map={b.position_map,g.position_map};p.success=true;p.reason="stationary zero-edge route";return p;
    }
    raw={start_local,goal_local};
  }
  auto path=search.simplifyPath(raw,l.simplify_m);
  if(path.size()<2){p.reason="T-DT simplification: no route";return p;}
  path.front()=(b.position_map-m.origin_map).cast<float>();
  path.back()=(g.position_map-m.origin_map).cast<float>();
  MinimumSnap optimizer;MinimumSnap::Map cells(m.height,m.width);
  std::copy(m.cells.begin(),m.cells.end(),cells.data());
  optimizer.setMap(cells,m.resolution_m,0,0);optimizer.setStrictCollision(true);
  optimizer.setTL(l.budget_s);optimizer.setDt(l.sample_dt);
  MinimumSnap::SolveInput input;input.setBackend(MinimumSnap::Backend::OSQPCorridor);
  input.setPath(path);input.setInitVel(b.velocity_map.cast<float>());
  input.setMaxSpeed(l.max_speed);input.setMaxAcc(l.max_acc);
  input.setMaxCorridorRange(l.corridor_range);input.setCollisionCheckIter(l.iterations);
  auto output=optimizer.solve(input);
  double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
  if(elapsed>l.budget_s){p.reason="planning budget exceeded; completed result discarded";return p;}
  if(!output.success||output.path.size()<2){p.reason="T-DT OSQPCorridor failed: "+std::to_string(int(output.failure));return p;}
  for(const auto& v:output.path)p.path_map.push_back(v.cast<double>()+m.origin_map);
  p.path_map.front()=b.position_map;p.path_map.back()=g.position_map;
  p.success=true;
  if(!certify(p,b,g,m,now,l.result_age_ns)){p.success=false;p.reason="continuous trajectory collision/version check failed";return p;}
  p.reason="T-DT OSQPCorridor geometry certified";return p;
}
}
