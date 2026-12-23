#ifndef RM_DETECTOR_TEST_STUB_DEBUG_ARMOR_HPP_
#define RM_DETECTOR_TEST_STUB_DEBUG_ARMOR_HPP_
#include <string>
namespace auto_aim_interfaces::msg
{
struct DebugArmor
{
  int center_x = 0;
  std::string type;
  float light_ratio = 0.0f;
  float center_distance = 0.0f;
  float angle = 0.0f;
};
}  // namespace auto_aim_interfaces::msg
#endif
