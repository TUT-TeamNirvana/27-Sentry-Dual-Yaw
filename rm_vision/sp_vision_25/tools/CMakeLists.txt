cmake_minimum_required(VERSION 3.16)

find_package(nlohmann_json QUIET)

set(TOOLS_SRCS
    exiter.cpp
    extended_kalman_filter.cpp
    ransac_sine_fitter.cpp
    img_tools.cpp
    math_tools.cpp
    trajectory.cpp
    recorder.cpp
    logger.cpp
    pid.cpp
    crc.cpp
)

if(nlohmann_json_FOUND)
  list(APPEND TOOLS_SRCS plotter.cpp)
endif()

add_library(tools OBJECT ${TOOLS_SRCS})
