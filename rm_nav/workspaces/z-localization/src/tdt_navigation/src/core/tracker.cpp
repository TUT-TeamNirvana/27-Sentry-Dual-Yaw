#include "tdt_navigation/tracker.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>
namespace tdt_navigation {
void validateTracking(const TrackingLimits& l) {
  for(double x:{l.max_speed,l.max_acc,l.braking,l.lookahead,l.position_gain,l.position_tolerance,l.settled_speed,l.settled_s})
    if(!std::isfinite(x)||x<=0)throw std::invalid_argument("tracking limits must be finite and positive");
  for(double x:{l.localization_error,l.anchor_error,l.measurement_error})
    if(!std::isfinite(x)||x<0)throw std::invalid_argument("unknown or invalid error budget");
  if(l.max_speed>2.5||l.position_tolerance+l.localization_error+l.anchor_error+l.measurement_error>.10||
     l.pose_age_ns<=0||l.plan_age_ns<=0)throw std::invalid_argument("tracking speed/error/time budget violated");
}
MapVelocity Tracker::track(const PlanResult& p,const BaseState& b,const MapSnapshot& m,const TrackingLimits& l,Time now) {
  validateTracking(l);MapVelocity out;out.stamp_ns=now;out.version=b.version;
  if(!m.healthy||!sameFrame(m.version,b.version)||!p.success||!b.trusted||!sameFrame(p.version,b.version)||!fresh(now,b.stamp_ns,l.pose_age_ns)||
     !fresh(now,p.created_ns,l.plan_age_ns)||!b.position_map.allFinite()||!b.velocity_map.allFinite()||p.path_map.size()<2||
     (last_time_&&now<=last_time_)) {reset();return out;}
  for(const auto& x:p.path_map)if(!x.allFinite()){reset();return out;}
  bool changed=!sameFrame(version_,p.version)||version_.goal_revision!=p.version.goal_revision||path_.size()!=p.path_map.size();
  if(!changed)for(size_t i=0;i<path_.size();++i)if(path_[i]!=p.path_map[i]){changed=true;break;}
  if(changed){path_=p.path_map;segment_=0;progress_=0;previous_=b.velocity_map;version_=p.version;}
  const double dt=last_time_?(now-last_time_)*1e-9:0;last_time_=now;
  if(dt>l.pose_age_ns*1e-9){reset();return out;}
  // Walk forward only along the current branch, never nearest-point over the
  // whole path (which could jump to a later branch at a self intersection).
  while(segment_+1<path_.size()) {
    Vec2 d=path_[segment_+1]-path_[segment_];double len=d.norm();
    if(len<1e-9){++segment_;progress_=0;continue;}
    progress_=std::max(progress_,std::clamp((b.position_map-path_[segment_]).dot(d)/len,0.,len));
    if(progress_>=len-1e-9 && segment_+2<path_.size()){++segment_;progress_=0;continue;}
    break;
  }
  if(segment_+1>=path_.size()){out.valid=true;return out;}
  Vec2 delta=path_[segment_+1]-path_[segment_];double len=delta.norm();
  Vec2 projection=path_[segment_]+delta*(len>0?progress_/len:0.);
  double remaining=std::max(0.,len-progress_);
  for(size_t i=segment_+2;i<path_.size();++i)remaining+=(path_[i]-path_[i-1]).norm();
  Vec2 target=projection;double ahead=l.lookahead;
  for(size_t i=segment_;i+1<path_.size();++i) {
    Vec2 from=i==segment_?projection:path_[i];Vec2 diff=path_[i+1]-from;double n=diff.norm();
    if(n>ahead){target=from+diff*(ahead/n);ahead=0;break;}
    target=path_[i+1];ahead-=n;
  }
  if(!segmentFree(m,b.position_map,target)){reset();return out;}
  const double goal_distance=(path_.back()-b.position_map).norm();
  double cap=std::min(l.max_speed,std::sqrt(2*l.braking*std::max(remaining,goal_distance)));
  // Kinematic curve-ahead speed cap along the remaining path horizon.
  const double horizon=l.max_speed*l.max_speed/(2*l.braking)+l.lookahead+0.4;
  std::vector<Vec2> samples{projection};
  std::vector<double> arc{0.0};
  double walked=0.0;
  for(size_t i=segment_;i+1<path_.size()&&walked<horizon;++i) {
    Vec2 from=i==segment_?projection:path_[i];
    Vec2 diff=path_[i+1]-from;
    double n=diff.norm();
    if(n<1e-9)continue;
    double take=std::min(n,horizon-walked);
    Vec2 end=from+diff*(take/n);
    walked+=take;
    const bool is_final=(walked>=horizon-1e-9)||(i+2==path_.size());
    if(walked-arc.back()>=0.20||is_final){samples.push_back(end);arc.push_back(walked);}
  }
  const double a_lat=std::min(l.max_acc,l.braking);
  for(size_t k=1;k+1<samples.size();++k) {
    Vec2 u=samples[k]-samples[k-1],v=samples[k+1]-samples[k];
    double lu=u.norm(),lv=v.norm();
    if(lu>1e-6&&lv>1e-6) {
      double cos_a=std::clamp(u.dot(v)/(lu*lv),-1.0,1.0);
      double sin_half=std::sqrt(std::max(0.0,0.5*(1.0-cos_a)));
      if(sin_half>1e-4) {
        double kappa=2.0*sin_half/std::max(0.15,std::min(lu,lv));
        double v_corner=std::sqrt(a_lat/kappa);
        double d_k=std::max(0.0,arc[k]-0.10);
        cap=std::min(cap,std::sqrt(v_corner*v_corner+2.0*l.braking*d_k));
      }
    }
  }
  Vec2 desired=Vec2::Zero(),dir=target-b.position_map;
  if(remaining<l.lookahead) {
    desired=l.position_gain*(path_.back()-b.position_map);
  } else {
    Vec2 corr=l.position_gain*(projection-b.position_map);
    if(corr.norm()>cap)corr*=cap/corr.norm();
    const double fwd=std::sqrt(std::max(0.0,cap*cap-corr.squaredNorm()));
    if(dir.norm()>1e-9)desired=corr+fwd*dir.normalized();
    else desired=corr;
  }
  if(goal_distance<=l.position_tolerance*.5)desired.setZero();
  if(desired.norm()>cap)desired*=cap/desired.norm();
  Vec2 change=desired-previous_;
  double acc=desired.norm()<previous_.norm()?l.braking:l.max_acc;
  if(change.norm()>acc*dt && change.norm()>0)change*=acc*dt/change.norm();
  Vec2 velocity=previous_+change;
  if(velocity.norm()>l.max_speed)velocity*=l.max_speed/velocity.norm();
  const double speed=velocity.norm();
  const Vec2 stop=b.position_map+(speed>0?Vec2(velocity*(l.pose_age_ns*1e-9+speed/(2*l.braking))):Vec2::Zero());
  if(!segmentFree(m,b.position_map,stop)){reset();return out;}
  previous_=velocity;out.vx=velocity.x();out.vy=velocity.y();out.valid=true;return out;
}
bool arrived(const Goal& g,const BaseState& b,const TrackingLimits& l,ArrivalHistory& h,Time now) {
  validateTracking(l);
  if(!sameFrame(h.version,b.version)||h.goal!=g.revision||now<h.last){h={};h.version=b.version;h.goal=g.revision;}
  h.last=now;
  if(!b.trusted||!fresh(now,b.stamp_ns,l.pose_age_ns)||!b.position_map.allFinite()||!b.velocity_map.allFinite()||
     !g.position_map.allFinite()||(b.position_map-g.position_map).norm()>l.position_tolerance||b.velocity_map.norm()>l.settled_speed) {
    h.since=0;return false;
  }
  if(h.since==0)h.since=now;
  return now>=h.since && (now-h.since)*1e-9>=l.settled_s;
}
}
