#include "tdt_navigation/map_loader.hpp"
#include <yaml-cpp/yaml.h>
#include <opencv2/imgcodecs.hpp>
#include <filesystem>
#include <stdexcept>
namespace tdt_navigation {
MapSnapshot loadMap(const std::string& metadata) {
  auto path=std::filesystem::absolute(metadata);const auto y=YAML::LoadFile(path.string());
  if(!y["already_inflated"]||y["already_inflated"].as<bool>()||!y["frame"]||y["frame"].as<std::string>()!="map")
    throw std::invalid_argument("map requires frame=map and already_inflated=false");
  auto origin=y["origin"].as<std::vector<double>>();
  if(origin.size()!=3||!std::isfinite(origin[2])||origin[2]!=0)throw std::invalid_argument("rotated/invalid map origin");
  auto im=cv::imread((path.parent_path()/y["image"].as<std::string>()).string(),cv::IMREAD_UNCHANGED);
  if(im.empty()||im.type()!=CV_8UC1||im.total()>1000000)throw std::invalid_argument("invalid binary map image");
  std::vector<uint8_t> pixels(im.data,im.data+im.total());
  return fromImage(im.cols,im.rows,y["resolution"].as<double>(),{origin[0],origin[1]},pixels);
}
}
