cmake_minimum_required(VERSION 3.16)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

if(TARGET yaml-cpp::yaml-cpp)
  set(AUTO_AIM_YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(AUTO_AIM_YAML_TARGET yaml-cpp)
endif()

add_subdirectory(planner/tinympc)

# Core estimation/solving/planning library without OpenVINO dependency.
add_library(auto_aim_core STATIC
    armor.cpp
    solver.cpp
    target.cpp
    tracker.cpp
    aimer.cpp
    shooter.cpp
    voter.cpp
    planner/planner.cpp
)
target_compile_features(auto_aim_core PUBLIC cxx_std_17)
target_include_directories(auto_aim_core PUBLIC ${PROJECT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
if(TARGET Eigen3::Eigen)
  target_link_libraries(auto_aim_core PUBLIC io tinympcstatic ${OpenCV_LIBS} ${AUTO_AIM_YAML_TARGET} Eigen3::Eigen)
else()
  target_include_directories(auto_aim_core PUBLIC ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(auto_aim_core PUBLIC io tinympcstatic ${OpenCV_LIBS} ${AUTO_AIM_YAML_TARGET})
endif()

set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake")
find_package(OpenVINO QUIET COMPONENTS Runtime)

if(OpenVINO_FOUND)
  add_library(auto_aim OBJECT
      armor.cpp
      classifier.cpp
      detector.cpp
      solver.cpp
      aimer.cpp
      target.cpp
      tracker.cpp
      voter.cpp
      shooter.cpp
      yolo.cpp
      yolos/yolov5.cpp
      yolos/yolov8.cpp
      yolos/yolo11.cpp
      multithread/commandgener.cpp
      multithread/mt_detector.cpp
      planner/planner.cpp
  )
  target_link_libraries(auto_aim io openvino::runtime tinympcstatic)
else()
  message(STATUS "OpenVINO not found: built auto_aim_core (without YOLO/OpenVINO auto_aim target).")
endif()
