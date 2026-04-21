#pragma once

#include <map>
#include <memory>
#include <string>
#include <chrono>
#include <cmath>
#include <cfloat>      // DBL_MAX
#include <algorithm>   // std::max
#include <Eigen/Dense> // Eigen::Vector2d
// 1. 系统时间相关头文件（核心依赖）
#include <sys/time.h>   // 定义 struct timeval
#include <time.h>       // 定义 struct timespec、clock_gettime()、CLOCK_MONOTONIC
// 2. C++ 标准类型头文件（替代C风格的<stdint.h>）
#include <cstdint>      // 定义 uint64_t（无符号64位整数）
// 3. 可选：兼容部分Linux发行版的clock_gettime()（建议添加）
#include <unistd.h>

#include "common/radar_object.h"
#include "common/inner_messages.h"
#include "common/yaml_reader.h"

namespace calmcar {
namespace radar {
class RadarFusion {
 public:
  using Ptr = std::shared_ptr<RadarFusion>;
  RadarFusion(std::string config_path);
  ~RadarFusion();

  bool Init();
  bool Process(std::map<std::string, std::shared_ptr<SensorFrameMessage const>> frames,
               calmcar::radar::RadarObjects* objects);
  std::string Name() const { return "RadarFusion"; }

 private:
  void FuseRadar(const std::shared_ptr<const calmcar::radar::RadarObjects> input_objects,
                 calmcar::radar::RadarObjects* fused_objects, bool is_main_sensor);
  double GetRadarObjDis2D(const calmcar::radar::RadarObjectInfo radar_object1,
                          const calmcar::radar::RadarObjectInfo radar_object2);
  double GetRadarObjSpeed2D(const calmcar::radar::RadarObjectInfo radar_object1,
                            const calmcar::radar::RadarObjectInfo radar_object2);
  bool ReadParameters(std::string conf_path);

  int GetTimeOfDay(struct timeval *tv, void * /*tzv*/);
  uint64_t PlatformGetMs();

 private:
  bool is_main_sensor_ = false;
  std::map<std::string, std::shared_ptr<const SensorFrameMessage>> sensor_frames_;
  double lowspeed_threshold_;
  double lowspeed_distance_threshold_;
  double highspeed_distance_threshold_;
  double lowspeed_speed_threshold_;
  double highspeed_speed_threshold_;
  double size_lowspeed_threshold_;
  double lowspeed_size_length_threshold_;
  double lowspeed_size_wideth_threshold_;
  double lowspeed_size_height_threshold_;
  double highspeed_size_length_threshold_;
  double highspeed_size_wideth_threshold_;
  double highspeed_size_height_threshold_;
  double min_distance_;
  double delta_distance_;
  double delta_speed_;
  size_t single_radar_max_id_;
  double match_min_distance_thresh_;

 public:
};
}  // namespace radar
}  // namespace calmcar