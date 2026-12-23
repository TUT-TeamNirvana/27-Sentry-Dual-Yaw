#ifndef RM_DETECTOR_TEST_STUB_DEBUG_LIGHTS_HPP_
#define RM_DETECTOR_TEST_STUB_DEBUG_LIGHTS_HPP_
#include <vector>
#include "auto_aim_interfaces/msg/debug_light.hpp"
namespace auto_aim_interfaces::msg
{
struct DebugLights
{
  std::vector<DebugLight> data;
};
}  // namespace auto_aim_interfaces::msg
#endif
