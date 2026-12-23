#pragma once
#include "tdt_navigation/types.hpp"
namespace tdt_navigation {
struct Command {
  uint64_t sequence=0;Time stamp_ns=0,expires_ns=0;Version version;
  double vx=0,vy=0,gimbal_yaw_map=0;bool valid=false;
};
Command command(const MapVelocity&,const Version& orientation,double yaw,Time validity,Time now,uint64_t sequence);
}
