#pragma once

// #include <Eigen/Core>
#include <memory>
#include <string>
#include <vector>

#include "radar_object.h"

class SensorFrameMessage {
 public:
  SensorFrameMessage() = default;
  ~SensorFrameMessage() = default;

  SensorFrameMessage* New() const { return new SensorFrameMessage; }

 public:
  std::string sensor_name_ = "";
  double timestamp_ = 0.0;
  uint32_t seq_num_ = 0;
  std::shared_ptr<const calmcar::radar::RadarObjects> frame_;
};