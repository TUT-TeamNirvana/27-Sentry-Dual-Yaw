#include "tdt_navigation/command.hpp"
#include <cmath>
namespace tdt_navigation {
Command command(const MapVelocity& v,const Version& orientation,double yaw,Time validity,Time now,uint64_t seq) {
  Command c;c.sequence=seq;c.stamp_ns=now;c.version=v.version;
  if(!v.valid||!sameFrame(v.version,orientation)||!std::isfinite(yaw)||!std::isfinite(v.vx)||!std::isfinite(v.vy)||
     std::hypot(v.vx,v.vy)>2.5+1e-12||!fresh(now,v.stamp_ns,validity)||now>INT64_MAX-validity)return c;
  c.stamp_ns=v.stamp_ns;c.expires_ns=v.stamp_ns+validity;c.gimbal_yaw_map=yaw;c.vx=v.vx;c.vy=v.vy;c.valid=true;return c;
}
}
