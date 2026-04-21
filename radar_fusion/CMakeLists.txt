cmake_minimum_required(VERSION 3.10)
project(radar_fusion_lib VERSION 1.0.0 LANGUAGES CXX)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON) # 静态库通常需要 PIC 以便被动态库链接


link_directories(
  # ${RADAR_THIRD_PARTY}/lib
  ${RADAR_THIRD_PARTY}/yaml-cpp-0.8.0/lib
)
# ==========================================
# 库定义
# ==========================================

# 源文件列表
set(SOURCES
    radar_fusion_component.cc
    obstacle_radar_fusion.cc
    common/yaml_reader.cc
)

# 头文件列表 (用于 IDE 展示)
set(HEADERS
    radar_fusion_component.h
    obstacle_radar_fusion.h
    common/inner_messages.h
    common/message_buffer.h
    common/radar_object.h
)

# 创建静态库
add_library(${PROJECT_NAME} SHARED ${SOURCES} ${HEADERS})


target_include_directories(${PROJECT_NAME} PUBLIC ${RADAR_THIRD_PARTY}/include) 
target_include_directories(${PROJECT_NAME} PUBLIC ${RADAR_THIRD_PARTY}/apa_common) 

# Eigen
target_include_directories(${PROJECT_NAME} PUBLIC ${RADAR_THIRD_PARTY}/eigen-3.4.0/include/eigen3/Eigen) 
target_include_directories(${PROJECT_NAME} PUBLIC ${RADAR_THIRD_PARTY}/eigen-3.4.0/include)
target_include_directories(${PROJECT_NAME} PUBLIC ${RADAR_THIRD_PARTY}/eigen-3.4.0/include/eigen3)

target_include_directories(${PROJECT_NAME} PUBLIC ${RADAR_THIRD_PARTY}/yaml-cpp-0.8.0/yaml-cpp) 
target_include_directories(${PROJECT_NAME} PUBLIC ${RADAR_THIRD_PARTY}/yaml-cpp-0.8.0/include) 
target_include_directories(${PROJECT_NAME} PUBLIC ${RADAR_THIRD_PARTY}/yaml-cpp-0.8.0/include/yaml-cpp) 



# ==========================================
# 包含路径配置
# ==========================================

target_include_directories(${PROJECT_NAME} PUBLIC
    # 当前项目根目录
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
    # common 子目录
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/common>
)

target_link_libraries(${PROJECT_NAME}
  yaml-cpp
)

# ==========================================
# 输出信息
# ==========================================
message(STATUS "Build SHARED Library: ${PROJECT_NAME}")
message(STATUS "Eigen3 Found: ${EIGEN3_INCLUDE_DIR}")