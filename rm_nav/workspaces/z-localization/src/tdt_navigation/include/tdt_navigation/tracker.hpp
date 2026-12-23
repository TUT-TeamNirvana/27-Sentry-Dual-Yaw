#pragma once
#include "tdt_navigation/core.hpp"
namespace tdt_navigation {
struct TrackingLimits {
  double max_speed,max_acc,braking,lookahead,position_gain,position_tolerance,settled_speed,settled_s;
  double localization_error,anchor_error,measurement_error;
  Time pose_age_ns,plan_age_ns;
};
void validateTracking(const TrackingLimits&);
class Tracker {
 public:
  MapVelocity track(const PlanResult&,const BaseState&,const MapSnapshot&,const TrackingLimits&,Time now);
  size_t activeSegment() const { return segment_; }
  void reset() { last_time_=0;segment_=0;progress_=0;path_.clear();previous_.setZero(); }
 private:
  Time last_time_=0;size_t segment_=0;double progress_=0;Version version_;
  std::vector<Vec2> path_; Vec2 previous_=Vec2::Zero();
};
struct ArrivalHistory { Time since=0,last=0;Version version;uint64_t goal=0; };
bool arrived(const Goal&,const BaseState&,const TrackingLimits&,ArrivalHistory&,Time now);
}
