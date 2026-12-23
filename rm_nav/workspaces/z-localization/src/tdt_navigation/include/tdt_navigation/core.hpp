#pragma once
#include "tdt_navigation/types.hpp"
namespace tdt_navigation {
BaseState makeBaseState(const LocalizationSample&,const std::optional<JointSample>&,const SiteCalibration&);
void validateGrid(const MapSnapshot&);
MapSnapshot fromImage(uint32_t,uint32_t,double,Vec2,const std::vector<uint8_t>&);
MapSnapshot fromOccupancy(uint32_t,uint32_t,double,Vec2,const std::vector<int8_t>&);
MapSnapshot buildHardGrid(const MapSnapshot&,double radius,double margin);
bool pointFree(const MapSnapshot&,const Vec2&);
bool segmentFree(const MapSnapshot&,const Vec2&,const Vec2&);
}
