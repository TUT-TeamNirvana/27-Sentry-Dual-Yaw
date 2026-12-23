# May be included from the full project or from SP_RM_DETECTOR_ONLY at the root.
find_package(OpenCV REQUIRED COMPONENTS core imgproc dnn)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)

if(TARGET yaml-cpp::yaml-cpp)
  set(RM_DETECTOR_YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(RM_DETECTOR_YAML_TARGET yaml-cpp)
endif()

add_library(rm_detector STATIC
  detector.cpp
  number_classifier.cpp
  config.cpp
)
target_compile_features(rm_detector PUBLIC cxx_std_17)
target_include_directories(rm_detector PUBLIC ${PROJECT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rm_detector PUBLIC ${OpenCV_LIBS} ${RM_DETECTOR_YAML_TARGET})
target_compile_options(rm_detector PRIVATE -Wall -Wextra)

# Adapter converting rm_detector::Armor -> sp_vision_25 auto_aim::Armor
# (no OpenVINO dependency).
add_library(rm_detector_sp_adapter STATIC
  sp_adapter.cpp
)
target_compile_features(rm_detector_sp_adapter PUBLIC cxx_std_17)
target_include_directories(rm_detector_sp_adapter PUBLIC ${PROJECT_SOURCE_DIR})
if(TARGET Eigen3::Eigen)
  target_link_libraries(rm_detector_sp_adapter PUBLIC rm_detector Eigen3::Eigen)
else()
  target_include_directories(rm_detector_sp_adapter PUBLIC ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(rm_detector_sp_adapter PUBLIC rm_detector)
endif()
target_compile_options(rm_detector_sp_adapter PRIVATE -Wall -Wextra)

if(SP_RM_DETECTOR_ONLY)
  # Standalone mode does not build tasks/auto_aim, so compile armor.cpp alone (no OpenVINO).
  add_library(sp_armor_standalone STATIC ${PROJECT_SOURCE_DIR}/tasks/auto_aim/armor.cpp)
  target_compile_features(sp_armor_standalone PUBLIC cxx_std_17)
  target_include_directories(sp_armor_standalone PUBLIC ${PROJECT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
  if(TARGET Eigen3::Eigen)
    target_link_libraries(sp_armor_standalone PUBLIC ${OpenCV_LIBS} Eigen3::Eigen)
  else()
    target_include_directories(sp_armor_standalone PUBLIC ${EIGEN3_INCLUDE_DIR})
    target_link_libraries(sp_armor_standalone PUBLIC ${OpenCV_LIBS})
  endif()
  target_link_libraries(rm_detector_sp_adapter PUBLIC sp_armor_standalone)

  find_package(OpenCV REQUIRED COMPONENTS highgui videoio imgcodecs)

  add_executable(rm_detector_video_test ${PROJECT_SOURCE_DIR}/tests/rm_detector_video_test.cpp)
  target_link_libraries(rm_detector_video_test PRIVATE rm_detector_sp_adapter ${OpenCV_LIBS})
  target_compile_options(rm_detector_video_test PRIVATE -Wall -Wextra)

  if(TARGET sp_usb_camera)
    add_executable(rm_detector_usbcamera_test ${PROJECT_SOURCE_DIR}/tests/rm_detector_usbcamera_test.cpp)
    target_link_libraries(rm_detector_usbcamera_test PRIVATE rm_detector_sp_adapter sp_usb_camera ${OpenCV_LIBS})
    target_compile_options(rm_detector_usbcamera_test PRIVATE -Wall -Wextra)
  endif()

  add_executable(rm_detector_equivalence_test ${PROJECT_SOURCE_DIR}/tests/rm_detector_equivalence_test.cpp)
  target_link_libraries(rm_detector_equivalence_test PRIVATE rm_detector_sp_adapter ${OpenCV_LIBS})
  target_compile_options(rm_detector_equivalence_test PRIVATE -Wall -Wextra)

  add_executable(rm_detector_dataset_eval ${PROJECT_SOURCE_DIR}/tests/rm_detector_dataset_eval.cpp)
  target_link_libraries(rm_detector_dataset_eval PRIVATE rm_detector_sp_adapter ${OpenCV_LIBS})
  target_compile_options(rm_detector_dataset_eval PRIVATE -Wall -Wextra)

  # Optional: if sibling rm_vision upstream sources are present, compile them into
  # rm_detector_equivalence_test using lightweight debug-msg stubs for true A/B comparison.
  set(RM_UPSTREAM_ARMOR_DETECTOR_DIR
    "${PROJECT_SOURCE_DIR}/../rm_vision/vendor/rm_auto_aim/armor_detector"
    CACHE PATH "Optional path to upstream rm_auto_aim/armor_detector for A/B equivalence test")
  if(EXISTS "${RM_UPSTREAM_ARMOR_DETECTOR_DIR}/src/detector.cpp" AND
     EXISTS "${RM_UPSTREAM_ARMOR_DETECTOR_DIR}/src/number_classifier.cpp")
    add_library(rm_upstream_detector_ref STATIC
      "${RM_UPSTREAM_ARMOR_DETECTOR_DIR}/src/detector.cpp"
      "${RM_UPSTREAM_ARMOR_DETECTOR_DIR}/src/number_classifier.cpp"
    )
    target_compile_features(rm_upstream_detector_ref PUBLIC cxx_std_17)
    target_include_directories(rm_upstream_detector_ref PUBLIC
      "${RM_UPSTREAM_ARMOR_DETECTOR_DIR}/include"
      "${PROJECT_SOURCE_DIR}/tests/rm_detector_upstream_stubs"
      ${OpenCV_INCLUDE_DIRS}
    )
    target_link_libraries(rm_upstream_detector_ref PUBLIC ${OpenCV_LIBS})
    target_link_libraries(rm_detector_equivalence_test PRIVATE rm_upstream_detector_ref)
    target_compile_definitions(rm_detector_equivalence_test PRIVATE RM_DETECTOR_HAS_UPSTREAM_REF=1)
    target_link_libraries(rm_detector_dataset_eval PRIVATE rm_upstream_detector_ref)
    target_compile_definitions(rm_detector_dataset_eval PRIVATE RM_DETECTOR_HAS_UPSTREAM_REF=1)
    message(STATUS "rm_detector_equivalence_test: upstream A/B reference ENABLED (${RM_UPSTREAM_ARMOR_DETECTOR_DIR})")
  else()
    message(STATUS "rm_detector_equivalence_test: upstream A/B reference not found, running standalone checks only")
  endif()
endif()
