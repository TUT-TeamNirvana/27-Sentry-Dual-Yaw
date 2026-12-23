# May be included from the full project or from SP_RM_DETECTOR_ONLY at the root.
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d dnn)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)

if(TARGET yaml-cpp::yaml-cpp)
  set(OMNI_YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(OMNI_YAML_TARGET yaml-cpp)
endif()

if(SP_RM_DETECTOR_ONLY)
  add_library(omniperception STATIC
    decider.cpp
    perceptron.cpp
    ${PROJECT_SOURCE_DIR}/tools/logger.cpp
  )
  target_compile_features(omniperception PUBLIC cxx_std_17)
  target_compile_definitions(omniperception PUBLIC SP_OMNIPERCEPTION_RM_DETECTOR_ONLY=1)
  target_include_directories(omniperception PUBLIC ${PROJECT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
  if(TARGET Eigen3::Eigen)
    target_link_libraries(omniperception PUBLIC
      rm_detector_sp_adapter
      sp_usb_camera
      ${OpenCV_LIBS}
      fmt::fmt
      spdlog::spdlog
      ${OMNI_YAML_TARGET}
      Eigen3::Eigen
      Threads::Threads
    )
  else()
    target_include_directories(omniperception PUBLIC ${EIGEN3_INCLUDE_DIR})
    target_link_libraries(omniperception PUBLIC
      rm_detector_sp_adapter
      sp_usb_camera
      ${OpenCV_LIBS}
      fmt::fmt
      spdlog::spdlog
      ${OMNI_YAML_TARGET}
      Threads::Threads
    )
  endif()
  target_compile_options(omniperception PRIVATE -Wall -Wextra)

  add_executable(omniperception_rm_detector_test
    ${PROJECT_SOURCE_DIR}/tests/omniperception_rm_detector_test.cpp
    ${PROJECT_SOURCE_DIR}/tools/exiter.cpp
  )
  target_link_libraries(omniperception_rm_detector_test PRIVATE omniperception)
  target_compile_options(omniperception_rm_detector_test PRIVATE -Wall -Wextra)
  return()
endif()

set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake")
find_package(OpenVINO QUIET COMPONENTS Runtime)

if(OpenVINO_FOUND)
  add_library(omniperception OBJECT
    decider.cpp
    perceptron.cpp
  )
  target_link_libraries(omniperception
    rm_detector_sp_adapter
    openvino::runtime
    Threads::Threads
  )
else()
  add_library(omniperception STATIC
    decider.cpp
    perceptron.cpp
  )
  target_compile_features(omniperception PUBLIC cxx_std_17)
  target_compile_definitions(omniperception PUBLIC SP_OMNIPERCEPTION_RM_DETECTOR_ONLY=1)
  target_include_directories(omniperception PUBLIC ${PROJECT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
  if(TARGET Eigen3::Eigen)
    target_link_libraries(omniperception PUBLIC
      rm_detector_sp_adapter
      auto_aim_core
      sp_usb_camera
      tools
      ${OpenCV_LIBS}
      fmt::fmt
      spdlog::spdlog
      ${OMNI_YAML_TARGET}
      Eigen3::Eigen
      Threads::Threads
    )
  else()
    target_include_directories(omniperception PUBLIC ${EIGEN3_INCLUDE_DIR})
    target_link_libraries(omniperception PUBLIC
      rm_detector_sp_adapter
      auto_aim_core
      sp_usb_camera
      tools
      ${OpenCV_LIBS}
      fmt::fmt
      spdlog::spdlog
      ${OMNI_YAML_TARGET}
      Threads::Threads
    )
  endif()
  target_compile_options(omniperception PRIVATE -Wall -Wextra)

  add_executable(omniperception_rm_detector_test
    ${PROJECT_SOURCE_DIR}/tests/omniperception_rm_detector_test.cpp
  )
  target_link_libraries(omniperception_rm_detector_test PRIVATE omniperception tools)
  target_compile_options(omniperception_rm_detector_test PRIVATE -Wall -Wextra)
endif()
