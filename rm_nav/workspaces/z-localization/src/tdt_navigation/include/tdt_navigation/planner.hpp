#pragma once
#include "tdt_navigation/core.hpp"
namespace tdt_navigation {
struct PlannerLimits {
  double max_speed,max_acc,budget_s,corridor_range;int iterations;double sample_dt,simplify_m;Time result_age_ns;
};
PlanResult plan(const BaseState&,const Goal&,const MapSnapshot&,const PlannerLimits&,Time now,uint64_t request_id=0);
bool certify(PlanResult&,const BaseState&,const Goal&,const MapSnapshot&,Time now,Time max_age,size_t active_segment=0);
}
