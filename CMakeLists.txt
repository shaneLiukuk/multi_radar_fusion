cmake_minimum_required(VERSION 3.16)
project(radar_perception)

set(CMAKE_VERBOSE_MAKEFILE on)
set(CMAKE_BUILD_TYPE Release)

set(RADAR_INCLUDE_DIRS "${PROJECT_SOURCE_DIR}/")
message("RADAR_INCLUDE_DIRS: << " ${RADAR_INCLUDE_DIRS})

# 底软
# set(RADAR_THIRD_PARTY "${PROJECT_SOURCE_DIR}/third_party") 
set(RADAR_THIRD_PARTY "${CMAKE_SOURCE_DIR}/3rd_libs") 
message("CMAKE_SOURCE_DIR: << " ${CMAKE_SOURCE_DIR})
message("RADAR_THIRD_PARTY: << " ${RADAR_THIRD_PARTY})

include_directories(${RADAR_INCLUDE_DIRS})
include_directories(${RADAR_INCLUDE_DIRS}/radar_fusion/common)
include_directories(${RADAR_INCLUDE_DIRS}/radar_fusion)

add_subdirectory(radar_fusion)
