#include "tdt_navigation/obstacles.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace tdt_navigation {
namespace {
bool rigid(const Eigen::Isometry3d& t) {
  return t.matrix().allFinite() &&
    (t.linear().transpose()*t.linear()-Eigen::Matrix3d::Identity()).norm()<1e-6 &&
    std::abs(t.linear().determinant()-1)<1e-6 &&
    (t.matrix().row(3)-Eigen::RowVector4d(0,0,0,1)).norm()<1e-6;
}
}

ObstacleLayer::ObstacleLayer(MapSnapshot m,ObstacleLimits l):static_(std::move(m)),limits_(l) {
  validateGrid(static_);
  for(double value:{l.ground_z,l.min_height,l.max_height,l.self_radius,l.max_range,l.evidence_resolution,l.radius,l.margin,l.base_height_above_ground})
    if(!std::isfinite(value))throw std::invalid_argument("unknown obstacle geometry");
  if(static_.inflated||l.max_height<=l.min_height||l.self_radius<0||l.max_range<=l.self_radius||
     l.evidence_resolution<=0||l.radius<0||l.margin<0||l.max_age_ns<=0||l.max_evidence_cells==0||
     l.evidence_ttl_ns<0||l.base_height_above_ground<0)
    throw std::invalid_argument("invalid obstacle limits or already inflated static map");
  last_=buildHardGrid(static_,l.radius,l.margin);last_.healthy=false;
}
MapSnapshot ObstacleLayer::snapshot(Time now) const {
  auto out=last_;out.healthy=last_.healthy&&fresh(now,last_stamp_,limits_.max_age_ns);return out;
}
MapSnapshot ObstacleLayer::update(const SynchronizedCloud& c,Time now) {
  if(c.version.instance_id!=last_.version.instance_id||c.version.localization_epoch!=last_.version.localization_epoch) { occupied_odom_.clear();last_stamp_=0; }
  if(!fresh(now,c.stamp_ns,limits_.max_age_ns)||c.stamp_ns<=last_stamp_||
     !rigid(c.T_map_odom)||!rigid(c.T_odom_imu)||!c.base_odom.allFinite()) {
    last_.healthy=false;return snapshot(now);
  }
  if(!c.ray_origins_imu.empty()&&c.ray_origins_imu.size()!=c.points_imu.size()) {
    last_.healthy=false;return snapshot(now);
  }
  if(limits_.evidence_ttl_ns>0) {
    for(auto it=occupied_odom_.begin();it!=occupied_odom_.end();) {
      if(c.stamp_ns-it->second.last_seen_ns>limits_.evidence_ttl_ns)it=occupied_odom_.erase(it);
      else ++it;
    }
  }
  struct Hit { Vec3 end,origin;bool measured_ray; };
  std::vector<Hit> hits;
  for(size_t index=0;index<c.points_imu.size();++index) {
    const auto& p=c.points_imu[index];
    if(!p.allFinite()||p.norm()>limits_.max_range)continue;
    Vec3 odom=c.T_odom_imu*p;
    if((odom-c.base_odom).head<2>().norm()<limits_.self_radius)continue;
    const double h=limits_.base_height_above_ground>0
      ?(odom.z()-c.base_odom.z())+limits_.base_height_above_ground
      :(c.T_map_odom*odom).z()-limits_.ground_z;
    // Only rays in the configured collision-height band can clear obstacles.
    if(h<limits_.min_height||h>limits_.max_height)continue;
    if(!odom.allFinite() || (odom.array().abs()/limits_.evidence_resolution > double(INT64_MAX)/2).any()) {
      last_.healthy=false;return snapshot(now);
    }
    const bool measured=!c.ray_origins_imu.empty();
    Vec3 origin=Vec3::Zero();
    if(measured) {
      origin=c.T_odom_imu*c.ray_origins_imu[index];
      if(!origin.allFinite()){last_.healthy=false;return snapshot(now);}
    }
    hits.push_back({odom,origin,measured});
  }
  // Existing evidence survives occlusion and arbitrary elapsed time. Only a
  // measured ray that passes the old occupied voxel can revoke that evidence.
  for(const auto& hit:hits) {
    if(!hit.measured_ray)continue;
    const auto& end=hit.end;const auto& origin=hit.origin;
    Vec3 ray=end-origin;const double len=ray.norm();if(len<=limits_.evidence_resolution)continue;
    ray/=len;
    for(auto it=occupied_odom_.begin();it!=occupied_odom_.end();) {
      bool cleared=true;
      for(int mask=0;mask<8;++mask) {
        Vec3 corner;
        for(int k=0;k<3;++k)corner[k]=(mask&(1<<k))?it->second.hi[k]:it->second.lo[k];
        Vec3 offset=corner-origin;double distance=offset.dot(ray);
        if(!(distance>limits_.self_radius && distance<len-limits_.evidence_resolution &&
             (offset-distance*ray).norm()<limits_.evidence_resolution*.25)) {cleared=false;break;}
      }
      if(cleared)it=occupied_odom_.erase(it);
      else ++it;
    }
  }
  for(const auto& hit:hits) {
    const auto& p=hit.end;
    std::array<int64_t,3> key;
    for(int k=0;k<3;++k)key[k]=std::floor(p[k]/limits_.evidence_resolution);
    if(occupied_odom_.find(key)==occupied_odom_.end()&&occupied_odom_.size()>=limits_.max_evidence_cells) {
      last_.healthy=false;return snapshot(now); // retain evidence, never evict to free space
    }
    auto it=occupied_odom_.find(key);
    if(it==occupied_odom_.end())occupied_odom_.emplace(key,Bounds{p,p,c.stamp_ns});
    else {it->second.lo=it->second.lo.cwiseMin(p);it->second.hi=it->second.hi.cwiseMax(p);it->second.last_seen_ns=c.stamp_ns;}
  }
  MapSnapshot merged=static_;
  for(const auto& entry:occupied_odom_) {
    Vec2 p=(c.T_map_odom*((entry.second.lo+entry.second.hi)*.5)).head<2>();
    // Reproject retained odom evidence, conservatively covering its voxel extent.
    const double extent=limits_.evidence_resolution*std::sqrt(3.);
    Vec2 lo=(p-Vec2::Constant(extent)-merged.origin_map)/merged.resolution_m;
    Vec2 hi=(p+Vec2::Constant(extent)-merged.origin_map)/merged.resolution_m;
    if(!lo.allFinite()||!hi.allFinite()){last_.healthy=false;return snapshot(now);}
    auto bound=[](double v,int size){return int(std::clamp(std::floor(v),-1.,double(size)));};
    int minx=std::max(0,bound(lo.x(),merged.width)),maxx=std::min(int(merged.width)-1,bound(hi.x(),merged.width));
    int miny=std::max(0,bound(lo.y(),merged.height)),maxy=std::min(int(merged.height)-1,bound(hi.y(),merged.height));
    for(int y=miny;y<=maxy;++y)for(int x=minx;x<=maxx;++x)merged.cells[y*merged.width+x]=0;
  }
  auto out=buildHardGrid(merged,limits_.radius,limits_.margin);
  out.version=c.version;
  out.version.map_revision=last_.version.map_revision+(out.cells!=last_.cells||!sameFrame(c.version,last_.version));
  out.stamp_ns=c.stamp_ns;out.healthy=true;last_=out;last_stamp_=c.stamp_ns;
  return out;
}
}
