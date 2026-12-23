#include "tdt_navigation/core.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <opencv2/imgproc.hpp>

namespace tdt_navigation {
void validateGrid(const MapSnapshot& m) {
  if(m.width==0 || m.height==0 || uint64_t(m.width)*m.height>1000000 ||
     m.cells.size()!=uint64_t(m.width)*m.height || !std::isfinite(m.resolution_m) || m.resolution_m<=0 ||
     !m.origin_map.allFinite() || !std::all_of(m.cells.begin(),m.cells.end(),[](auto c){return c==0||c==255;}))
    throw std::invalid_argument("invalid binary map dimensions, resolution, origin or cells");
}
MapSnapshot fromImage(uint32_t w,uint32_t h,double res,Vec2 origin,const std::vector<uint8_t>& pixels) {
  MapSnapshot m; m.width=w;m.height=h;m.resolution_m=res;m.origin_map=origin;m.cells=pixels;
  validateGrid(m);
  for(uint32_t y=0;y<h;++y) std::copy_n(pixels.begin()+(h-1-y)*w,w,m.cells.begin()+y*w);
  m.healthy=true;return m;
}
MapSnapshot fromOccupancy(uint32_t w,uint32_t h,double res,Vec2 origin,const std::vector<int8_t>& data) {
  MapSnapshot m;m.width=w;m.height=h;m.resolution_m=res;m.origin_map=origin;
  m.cells.reserve(data.size());
  for(auto x:data) {
    if(x< -1 || x>100) throw std::invalid_argument("invalid OccupancyGrid value");
    m.cells.push_back(x==0?255:0);
  }
  validateGrid(m);m.healthy=true;return m;
}
MapSnapshot buildHardGrid(const MapSnapshot& raw,double radius,double margin) {
  validateGrid(raw);
  if(raw.inflated || !std::isfinite(radius)||!std::isfinite(margin)||radius<0||margin<0)
    throw std::invalid_argument("inflation requires raw map and finite nonnegative radii");
  MapSnapshot out=raw;
  const double r=radius+margin;
  if(r/raw.resolution_m>std::max(raw.width,raw.height)) {
    std::fill(out.cells.begin(),out.cells.end(),0);out.inflated=true;return out;
  }
  // The reference metric is sqrt(max(|dx|-1,0)^2 + max(|dy|-1,0)^2).
  // A one-cell square erosion followed by exact Euclidean distance gives the
  // identical set without applying a large dense kernel to every cell.
  const cv::Mat input(raw.height,raw.width,CV_8UC1,const_cast<uint8_t*>(raw.cells.data()));
  cv::Mat expanded,distances;
  cv::erode(input,expanded,cv::Mat::ones(3,3,CV_8UC1),cv::Point(-1,-1),1,cv::BORDER_CONSTANT,cv::Scalar(255));
  cv::distanceTransform(expanded,distances,cv::DIST_L2,cv::DIST_MASK_PRECISE);
  for(int y=0;y<int(raw.height);++y)for(int x=0;x<int(raw.width);++x) {
    const double d=distances.at<float>(y,x);
    // Grid-center squared distances are integers. Restore that integer before
    // thresholding to avoid FLOAT32 distance rounding changing boundary cells.
    out.cells[y*raw.width+x]=std::sqrt(std::round(d*d))*raw.resolution_m<=r?0:255;
  }
  // Exterior clearance uses the same boundary-distance rule as the reference.
  for(int y=0;y<int(raw.height);++y)for(int x=0;x<int(raw.width);++x)
    if(std::min({x+.5,y+.5,raw.width-x-.5,raw.height-y-.5})*raw.resolution_m<=r)
      out.cells[y*raw.width+x]=0;
  out.inflated=true;
  return out;
}
namespace {
bool cellFree(const MapSnapshot& m,int x,int y) {
  return x>=0 && y>=0 && x<int(m.width)&&y<int(m.height)&&m.cells[size_t(y)*m.width+x]==255;
}
bool validMetadata(const MapSnapshot& m) {
  return m.width && m.height && m.cells.size()==uint64_t(m.width)*m.height &&
    std::isfinite(m.resolution_m)&&m.resolution_m>0&&m.origin_map.allFinite();
}
}
bool pointFree(const MapSnapshot& m,const Vec2& p) {
  if(!validMetadata(m)||!p.allFinite())return false;
  const Vec2 u=(p-m.origin_map)/m.resolution_m;
  if(u.x()<0||u.y()<0||u.x()>=m.width||u.y()>=m.height)return false;
  return cellFree(m,std::floor(u.x()),std::floor(u.y()));
}
bool segmentFree(const MapSnapshot& m,const Vec2& a,const Vec2& b) {
  if(!pointFree(m,a)||!pointFree(m,b))return false;
  const Vec2 u=(a-m.origin_map)/m.resolution_m,v=(b-m.origin_map)/m.resolution_m,d=v-u;
  int x=std::floor(u.x()),y=std::floor(u.y()),ex=std::floor(v.x()),ey=std::floor(v.y());
  const int sx=(d.x()>0)-(d.x()<0),sy=(d.y()>0)-(d.y()<0);
  const double inf=std::numeric_limits<double>::infinity();
  double tx=sx?((sx>0?x+1:x)-u.x())/d.x():inf;
  double ty=sy?((sy>0?y+1:y)-u.y())/d.y():inf;
  const double dx=sx?std::abs(1/d.x()):inf,dy=sy?std::abs(1/d.y()):inf;
  for(uint64_t n=0;n<=uint64_t(m.width)+m.height+2;++n) {
    if(!cellFree(m,x,y))return false;
    if(x==ex&&y==ey)return true;
    // Do not cross an axis boundary beyond the cell containing the endpoint.
    if(x==ex)tx=inf;
    if(y==ey)ty=inf;
    if(std::abs(tx-ty)<1e-12) {
      if(!cellFree(m,x+sx,y)||!cellFree(m,x,y+sy))return false;
      x+=sx;y+=sy;tx+=dx;ty+=dy;
    } else if(tx<ty) {x+=sx;tx+=dx;} else {y+=sy;ty+=dy;}
  }
  return false;
}
}
