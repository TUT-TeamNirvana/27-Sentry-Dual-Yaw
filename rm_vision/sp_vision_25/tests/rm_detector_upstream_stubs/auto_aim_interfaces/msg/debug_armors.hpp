#ifndef RM_DETECTOR_TEST_STUB_DEBUG_ARMORS_HPP_
#define RM_DETECTOR_TEST_STUB_DEBUG_ARMORS_HPP_
#include <vector>
#include "auto_aim_interfaces/msg/debug_armor.hpp"
namespace auto_aim_interfaces::msg
{
struct DebugArmors
{
  std::vector<DebugArmor> data;
};
}  // namespace auto_aim_interfaces::msg
#endif
