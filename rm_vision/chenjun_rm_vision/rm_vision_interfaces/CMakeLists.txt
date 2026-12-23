cmake_minimum_required(VERSION 3.8)
project(rm_vision_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(auto_aim_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SearchArmor.msg" "msg/SearchArmors.msg" "msg/Handoff.msg"
  "msg/TrackerObservation.msg" "msg/VisionCommand.msg" "msg/GimbalFeedback.msg"
  DEPENDENCIES std_msgs builtin_interfaces auto_aim_interfaces)
ament_export_dependencies(rosidl_default_runtime)
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_package()
