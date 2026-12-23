cmake_minimum_required(VERSION 3.16.3)

project(sp_vision)

option(SP_CAMERA_ONLY "Build USB camera module without inference/industrial SDK/ROS" OFF)
if(SP_CAMERA_ONLY)
  add_subdirectory(io/usbcamera)
  return()
endif()

option(SP_RM_DETECTOR_ONLY "Build rm_detector (+usbcamera +omniperception) without OpenVINO/industrial SDK/ROS" OFF)
if(SP_RM_DETECTOR_ONLY)
  add_subdirectory(io/usbcamera)
  add_subdirectory(tasks/rm_detector)
  add_subdirectory(tasks/omniperception)
  return()
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)
message(STATUS "--------------------CMAKE_BUILD_TYPE: ${CMAKE_BUILD_TYPE}--------------------")

find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json QUIET)
find_package(Ceres QUIET)
set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake/")
find_package(OpenVINO QUIET)

include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${PROJECT_SOURCE_DIR})

add_subdirectory(tools)
add_subdirectory(io)
add_subdirectory(tasks/auto_aim)
add_subdirectory(tasks/rm_detector)
add_subdirectory(tasks/omniperception)
if(OpenVINO_FOUND AND Ceres_FOUND)
  add_subdirectory(tasks/auto_buff)
endif()

if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  set(SP_SDK_ARCH_DIR "amd64")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(SP_SDK_ARCH_DIR "arm64")
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}!")
endif()
set(SP_SDK_RPATH
  "${PROJECT_SOURCE_DIR}/io/hikrobot/lib/${SP_SDK_ARCH_DIR}"
  "${PROJECT_SOURCE_DIR}/io/mindvision/lib/${SP_SDK_ARCH_DIR}"
)

####################unified RK3588 entrypoint###################
add_executable(sp_vision_rk3588
  src/sp_vision_rk3588.cpp
  src/rk3588_main_auto_aim.cpp
  src/rk3588_omniperception.cpp
)
target_link_libraries(sp_vision_rk3588
  ${OpenCV_LIBS}
  fmt::fmt
  spdlog::spdlog
  yaml-cpp
  auto_aim_core
  rm_detector_sp_adapter
  omniperception
  tools
  io
)
target_compile_options(sp_vision_rk3588 PRIVATE -Wall -Wextra)
set_target_properties(sp_vision_rk3588 PROPERTIES BUILD_RPATH "${SP_SDK_RPATH}")

##################calibration################
add_executable(capture calibration/capture.cpp)
add_executable(calibrate_camera calibration/calibrate_camera.cpp)
add_executable(calibrate_handeye calibration/calibrate_handeye.cpp)
add_executable(calibrate_robotworld_handeye calibration/calibrate_robotworld_handeye.cpp)
add_executable(split_video calibration/split_video.cpp)

target_link_libraries(capture ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(calibrate_camera ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
target_link_libraries(calibrate_handeye ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
target_link_libraries(calibrate_robotworld_handeye ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
target_link_libraries(split_video ${OpenCV_LIBS} fmt::fmt tools)
set_target_properties(capture PROPERTIES BUILD_RPATH "${SP_SDK_RPATH}")

##################hardware tests##################
add_executable(camera_test tests/camera_test.cpp)
add_executable(cboard_test tests/cboard_test.cpp)
add_executable(multi_usbcamera_test tests/multi_usbcamera_test.cpp)
add_executable(usbcamera_test tests/usbcamera_test.cpp)
add_executable(dm_test tests/dm_test.cpp)
add_executable(rm_detector_camera_test tests/rm_detector_camera_test.cpp)
add_executable(main_camera_detector_debug tests/main_camera_detector_debug.cpp)
add_executable(omni_camera_detector_debug tests/omni_camera_detector_debug.cpp)
add_executable(gimbal_dummy_comm_test tests/gimbal_dummy_comm_test.cpp)
add_executable(planner_test tests/planner_test.cpp)
add_executable(planner_test_offline tests/planner_test_offline.cpp)
add_executable(planner_fire_thresh_test tests/planner_fire_thresh_test.cpp)
add_executable(ekf_adaptive_test tests/ekf_adaptive_test.cpp)
add_executable(auto_aim_feedback_test tests/auto_aim_feedback_test.cpp src/rk3588_main_auto_aim.cpp)

target_link_libraries(camera_test ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(cboard_test ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(multi_usbcamera_test ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(usbcamera_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
target_link_libraries(dm_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
target_link_libraries(rm_detector_camera_test ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp rm_detector_sp_adapter auto_aim_core tools io)
target_link_libraries(main_camera_detector_debug ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp rm_detector_sp_adapter auto_aim_core tools io pthread)
target_link_libraries(omni_camera_detector_debug ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp rm_detector io LibUVC::UVCStatic usb-1.0 tools pthread)
target_link_libraries(gimbal_dummy_comm_test ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp tools serial pthread)
target_link_libraries(planner_test ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp auto_aim_core tools io pthread)
target_link_libraries(planner_test_offline ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp auto_aim_core tools pthread)
target_link_libraries(planner_fire_thresh_test fmt::fmt spdlog::spdlog yaml-cpp auto_aim_core tools pthread)
target_link_libraries(ekf_adaptive_test fmt::fmt spdlog::spdlog yaml-cpp auto_aim_core tools pthread)
target_link_libraries(auto_aim_feedback_test ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp rm_detector_sp_adapter auto_aim_core tools io pthread)
target_compile_options(main_camera_detector_debug PRIVATE -Wall -Wextra)
target_compile_options(omni_camera_detector_debug PRIVATE -Wall -Wextra)
target_compile_options(gimbal_dummy_comm_test PRIVATE -Wall -Wextra)
target_compile_options(planner_test PRIVATE -Wall -Wextra)
target_compile_options(planner_test_offline PRIVATE -Wall -Wextra)
target_compile_options(planner_fire_thresh_test PRIVATE -Wall -Wextra)
target_compile_options(ekf_adaptive_test PRIVATE -Wall -Wextra)
target_compile_options(auto_aim_feedback_test PRIVATE -Wall -Wextra)
set_target_properties(camera_test multi_usbcamera_test rm_detector_camera_test main_camera_detector_debug omni_camera_detector_debug planner_test auto_aim_feedback_test PROPERTIES BUILD_RPATH "${SP_SDK_RPATH}")

if(OpenVINO_FOUND AND nlohmann_json_FOUND)
  ####################src###################
  add_executable(standard src/standard.cpp)
  add_executable(mt_standard src/mt_standard.cpp)
  add_executable(standard_mpc src/standard_mpc.cpp)
  add_executable(auto_aim_debug_mpc src/auto_aim_debug_mpc.cpp)
  add_executable(mt_auto_aim_debug src/mt_auto_aim_debug.cpp)
  add_executable(uav_debug src/uav_debug.cpp)

  target_link_libraries(standard ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)
  target_link_libraries(mt_standard ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)
  target_link_libraries(standard_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)
  target_link_libraries(auto_aim_debug_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)
  target_link_libraries(mt_auto_aim_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)
  target_link_libraries(uav_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

  if(Ceres_FOUND)
    add_executable(auto_buff_debug src/auto_buff_debug.cpp)
    add_executable(auto_buff_debug_mpc src/auto_buff_debug_mpc.cpp)
    add_executable(uav src/uav.cpp)
    add_executable(auto_buff_test tests/auto_buff_test.cpp)

    target_link_libraries(auto_buff_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_buff tools io ${CERES_LIBRARIES})
    target_link_libraries(auto_buff_debug_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_buff tools io ${CERES_LIBRARIES})
    target_link_libraries(uav ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
    target_link_libraries(auto_buff_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_buff tools io)
  endif()

  ##################tests##################
  add_executable(auto_aim_test tests/auto_aim_test.cpp)
  add_executable(camera_detect_test tests/camera_detect_test.cpp)
  add_executable(camera_thread_test tests/camera_thread_test.cpp)
  add_executable(fire_test tests/fire_test.cpp)
  add_executable(detector_video_test tests/detector_video_test.cpp)
  add_executable(gimbal_response_test tests/gimbal_response_test.cpp)
  add_executable(usbcamera_detect_test tests/usbcamera_detect_test.cpp)
  add_executable(handeye_test tests/handeye_test.cpp)
  add_executable(minimum_vision_system tests/minimum_vision_system.cpp)
  add_executable(gimbal_test tests/gimbal_test.cpp)

  target_link_libraries(auto_aim_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)
  target_link_libraries(camera_detect_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools auto_aim io)
  target_link_libraries(camera_thread_test ${OpenCV_LIBS} fmt::fmt auto_aim tools io)
  target_link_libraries(fire_test ${OpenCV_LIBS} fmt::fmt tools io)
  target_link_libraries(detector_video_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools auto_aim)
  target_link_libraries(gimbal_response_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
  target_link_libraries(usbcamera_detect_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)
  target_link_libraries(handeye_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)
  target_link_libraries(minimum_vision_system ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)
  target_link_libraries(gimbal_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

  # 检查 ROS 环境
  find_package(ament_cmake QUIET)
  find_package(rclcpp QUIET)
  find_package(std_msgs QUIET)
  find_package(rosidl_typesupport_cpp QUIET)
  find_package(sp_msgs QUIET)
  # 只有在找到 ROS 环境时才会添加 sentry 和 publish_test
  if(ament_cmake_FOUND AND rclcpp_FOUND AND std_msgs_FOUND AND rosidl_typesupport_cpp_FOUND AND sp_msgs_FOUND)
      add_executable(sentry src/sentry.cpp)
      add_executable(sentry_bp src/sentry_bp.cpp)
      add_executable(sentry_debug src/sentry_debug.cpp)
      add_executable(sentry_multithread src/sentry_multithread.cpp)
      add_executable(publish_test tests/publish_test.cpp)
      add_executable(subscribe_test tests/subscribe_test.cpp)
      add_executable(topic_loop_test tests/topic_loop_test.cpp)

      target_link_libraries(sentry ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
      target_link_libraries(sentry_bp ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
      target_link_libraries(sentry_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
      target_link_libraries(sentry_multithread ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
      target_link_libraries(publish_test ${OpenCV_LIBS} fmt::fmt tools io auto_aim)
      target_link_libraries(subscribe_test ${OpenCV_LIBS} fmt::fmt tools io)
      target_link_libraries(topic_loop_test ${OpenCV_LIBS} fmt::fmt tools io)
  else()
      message(STATUS "ROS2 environment not found, skipping ROS2-related code.")
  endif()
else()
  message(STATUS "OpenVINO or nlohmann_json not found: built RK3588 unified targets (sp_vision_rk3588, omniperception, calibration, hardware tests).")
endif()
