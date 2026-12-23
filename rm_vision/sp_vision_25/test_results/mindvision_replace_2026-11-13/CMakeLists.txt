cmake_minimum_required(VERSION 3.16)
project(mindvision_replacement_check LANGUAGES CXX C)
set(CMAKE_CXX_STANDARD 17)
get_filename_component(SP_SOURCE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
include_directories("${SP_SOURCE_ROOT}" ${OpenCV_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR})
add_subdirectory("${SP_SOURCE_ROOT}/io" io-production)
target_link_libraries(io fmt::fmt spdlog::spdlog)
add_executable(mindvision_default_check
  "${SP_SOURCE_ROOT}/test_results/mindvision_tongji_2026-11-13/official_chain.cpp"
  "${SP_SOURCE_ROOT}/test_results/mindvision_tongji_2026-11-13/sdk_trace.cpp"
  "${SP_SOURCE_ROOT}/tools/logger.cpp"
  "${SP_SOURCE_ROOT}/io/camera.cpp"
  "${SP_SOURCE_ROOT}/io/mindvision/mindvision.cpp"
  "${SP_SOURCE_ROOT}/io/hikrobot/hikrobot.cpp")
# Use the actual production io target's SDK linkage, without compiling unrelated IMU code.
get_target_property(SP_IO_LINKS io LINK_LIBRARIES)
list(FILTER SP_IO_LINKS INCLUDE REGEX "/mindvision/lib/.*/libMVSDK.so$")
list(LENGTH SP_IO_LINKS SP_SDK_COUNT)
if(NOT SP_SDK_COUNT EQUAL 1)
  message(FATAL_ERROR "Expected one explicit production MVSDK library")
endif()
get_target_property(SP_IO_LINK_DIRS io LINK_DIRECTORIES)
target_include_directories(mindvision_default_check PRIVATE
  "${SP_SOURCE_ROOT}/io/mindvision/include" "${SP_SOURCE_ROOT}/io/hikrobot/include")
target_link_directories(mindvision_default_check PRIVATE ${SP_IO_LINK_DIRS})
target_link_libraries(mindvision_default_check PRIVATE ${SP_IO_LINKS} MvCameraControl
  ${OpenCV_LIBS} yaml-cpp fmt::fmt spdlog::spdlog usb-1.0 pthread)
target_link_options(mindvision_default_check PRIVATE
  "-Wl,--wrap=CameraGetImageBuffer,--wrap=CameraImageProcess,--wrap=CameraReleaseImageBuffer")
