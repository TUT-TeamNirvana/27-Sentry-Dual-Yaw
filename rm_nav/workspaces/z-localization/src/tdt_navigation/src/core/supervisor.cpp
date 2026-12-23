#include "tdt_navigation/supervisor.hpp"
#include <cmath>
#include <stdexcept>
namespace tdt_navigation {
Supervisor::Supervisor(SupervisorLimits l):limits_(l) {
  if(l.pose_age<=0||l.cloud_age<=0||l.bridge_age<=0||l.replan_period<=0||l.plan_age<=0||
     !std::isfinite(l.braking)||l.braking<=0||!std::isfinite(l.latency_s)||l.latency_s<0)
    throw std::invalid_argument("invalid supervisor timing/braking limits");
}
SupervisorDecision Supervisor::step(const RuntimeInputs& i) {
  SupervisorDecision d;
  auto request=[&] {
    if(!i.worker_busy&&(!last_request_||i.now-last_request_>=limits_.replan_period)) {
      if(request_counter_==UINT64_MAX)throw std::overflow_error("planning request identity exhausted");
      expected_request_=++request_counter_;last_request_=i.now;
      d.request_plan=true;d.request_id=expected_request_;
    }
  };
  const bool backwards=previous_&&i.now<previous_;previous_=i.now;
  if(backwards||!i.base.trusted||!i.base.position_map.allFinite()||!i.base.velocity_map.allFinite()||
     !fresh(i.now,i.base.stamp_ns,limits_.pose_age)||!fresh(i.now,i.cloud_stamp,limits_.cloud_age)||
     !i.map.healthy||!sameFrame(i.base.version,i.map.version)||!i.bridge_ready||
     !fresh(i.now,i.bridge_stamp,limits_.bridge_age)||!sameFrame(i.base.version,i.orientation_version)) {
    plan_.reset();expected_request_=0;last_request_=0;d.state=NavState::FAULT;d.reason="input, clock, coordinate or bridge untrusted";return d;
  }
  if(!i.goal){plan_.reset();expected_request_=0;goal_=0;d.state=NavState::READY;d.reason="no goal";return d;}
  if(goal_!=i.goal->revision){plan_.reset();expected_request_=0;last_request_=0;goal_=i.goal->revision;}
  if(!pointFree(i.map,i.goal->position_map)||!pointFree(i.map,i.base.position_map)) {
    plan_.reset();d.state=NavState::BLOCKED;d.reason="goal or base not in free space";return d;
  }
  bool adopted=false;
  if(i.completed&&expected_request_!=0&&i.completed->request_id==expected_request_) {
    auto result=*i.completed;
    if(certify(result,i.base,*i.goal,i.map,i.now,limits_.plan_age)){plan_=std::move(result);adopted=true;}
    expected_request_=0;
  }
  if(plan_&&!certify(*plan_,i.base,*i.goal,i.map,i.now,limits_.plan_age,adopted?0:i.active_segment))plan_.reset();
  double speed=i.base.velocity_map.norm();
  if(speed>0) {
    const double distance=speed*limits_.latency_s+speed*speed/(2*limits_.braking);
    const Vec2 stop=i.base.position_map+i.base.velocity_map*(distance/speed);
    if(!segmentFree(i.map,i.base.position_map,stop)) {
      plan_.reset();d.state=NavState::BLOCKED;d.reason="obstacle in stopping corridor";
      request();
      return d;
    }
  }
  d.motion_allowed=plan_.has_value();d.state=plan_?NavState::MOVING:NavState::BLOCKED;
  request();
  d.reason=plan_?"current geometry certified":"waiting for certified T-DT route";return d;
}
}
