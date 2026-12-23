#pragma once
#include "tdt_navigation/planner.hpp"
namespace tdt_navigation {
struct SupervisorLimits {Time pose_age,cloud_age,bridge_age,replan_period,plan_age;double braking,latency_s;};
struct RuntimeInputs {
  Time now=0,cloud_stamp=0,bridge_stamp=0;BaseState base;MapSnapshot map;
  std::optional<Goal> goal;std::optional<PlanResult> completed;
  bool bridge_ready=false;Version orientation_version;
  bool worker_busy=false;size_t active_segment=0;
};
struct SupervisorDecision {NavState state=NavState::WAITING;bool motion_allowed=false,request_plan=false;uint64_t request_id=0;std::string reason;};
class Supervisor {
 public:
  explicit Supervisor(SupervisorLimits);
  SupervisorDecision step(const RuntimeInputs&);
  const std::optional<PlanResult>& activePlan()const{return plan_;}
 private:
  SupervisorLimits limits_;Time previous_=0,last_request_=0;std::optional<PlanResult> plan_;uint64_t goal_=0;
  uint64_t request_counter_=0,expected_request_=0;
};
}
