#ifndef RM_DETECTOR_TEST_STUB_DEBUG_LIGHT_HPP_
#define RM_DETECTOR_TEST_STUB_DEBUG_LIGHT_HPP_
namespace auto_aim_interfaces::msg
{
struct DebugLight
{
  int center_x = 0;
  bool is_light = false;
  float ratio = 0.0f;
  float angle = 0.0f;
};
}  // namespace auto_aim_interfaces::msg
#endif
