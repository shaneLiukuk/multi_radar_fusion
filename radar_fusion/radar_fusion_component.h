#pragma once

#include <cstdint>
#include <vector>
#include <map>
#include <memory>
#include <string>
#include <list>

#include "obstacle_radar_fusion.h"
#include "common/inner_messages.h"
#include "common/radar_object.h"
#include "calmcar_data.h"

class RadarFusionInput {
 public:
  // calmcar::radar::RadarObjects front_radar_objects;
  // calmcar::radar::RadarObjects rear_left_radar_objects;
  // calmcar::radar::RadarObjects rear_right_radar_objects;
  // calmcar::radar::GlobalPoseEstimation localization;
  // calmcar::radar::GlobalPoseBuffer global_pose_buffer;
  // calmcar::radar::CarInfoH car_info_h;
  // calmcar::radar::PerceptionCommand perception_command;
  // calmcar::radar::ImuInfo imu_info;
  calmcar::LRRObjects front_radar_objects;
  calmcar::SRRObjects rear_left_radar_objects;
  calmcar::SRRObjects rear_right_radar_objects;
  calmcar::GlobalPoseEstimation localization;
  calmcar::GlobalPoseBuffer global_pose_buffer;
  calmcar::CarInfoH car_info_h;
  calmcar::PerceptionCommand perception_command;
  calmcar::IMUInfo imu_info;

};

class RadarFusionOutput {
 public:
  // IDL
  // RadarFusionObjects
  // calmcar::radar::RadarObjects fused_objects;  
  // calmcar::radar::WorkingStatus work_status;
  calmcar::LRRObjects fused_objects;
  calmcar::WorkingStatus work_status;

};

class InterRadarFusionInput {
 public:
  calmcar::radar::RadarObjects front_radar_objects;
  calmcar::radar::RadarObjects rear_left_radar_objects;
  calmcar::radar::RadarObjects rear_right_radar_objects;
  calmcar::radar::GlobalPoseEstimation localization;
  calmcar::radar::GlobalPoseBuffer global_pose_buffer;
  calmcar::radar::CarInfoH car_info_h;
  calmcar::radar::PerceptionCommand perception_command;
  calmcar::radar::ImuInfo imu_info;
};

class RadarFusionComponent {
 public:
  RadarFusionComponent();
  ~RadarFusionComponent();
  // 底软调用接口
  bool Init(const std::string& config_path);
  bool Proc(const RadarFusionInput& input, RadarFusionOutput* output);

 private:
  std::shared_ptr<calmcar::radar::RadarFusion> radar_fusion_;
  std::list<calmcar::radar::GlobalPoseEstimation> global_pose_buffer_;
  uint8_t counter_ = 1;
  InterRadarFusionInput input_message_;

  private:
  /**
 * @brief 车辆坐标系转全局坐标系（对应MATLAB的local2global）
 * @param car_pose 本车在全局坐标系下的位姿
 * @param point_x  待转换点在车辆坐标系下的x坐标
 * @param point_y  待转换点在车辆坐标系下的y坐标
 * @param global_x 输出：转换后的全局x坐标
 * @param global_y 输出：转换后的全局y坐标
 */
void local2global(const calmcar::radar::GlobalPoseEstimation& car_pose, 
                  float point_x, float point_y,
                  float& global_x, float& global_y);

/**
 * @brief 全局坐标系转车辆坐标系（对应MATLAB的global2local）
 * @param car_pose 本车在全局坐标系下的位姿
 * @param point_x  待转换点在全局坐标系下的x坐标
 * @param point_y  待转换点在全局坐标系下的y坐标
 * @param local_x  输出：转换后的车辆坐标系x坐标
 * @param local_y  输出：转换后的车辆坐标系y坐标
 */
void global2local(const calmcar::radar::GlobalPoseEstimation& car_pose,
                  float point_x, float point_y,
                  float& local_x, float& local_y);

bool QueryNearestLocalization(const double& timestamp, calmcar::radar::GlobalPoseEstimation& localization);

bool msg2Radar(const RadarFusionInput &input);
bool radar2Msg(const calmcar::radar::RadarObjects& fused_objects, RadarFusionOutput* output);
void updateFrontRadarObject(calmcar::LRRObjects &lrr_objs_msg);
void updateRearLeftRadarObject(calmcar::SRRObjects &srr_onjs_msg);
void updateRearRightRadarObject(calmcar::SRRObjects &srr_onjs_msg);
void srrobjects_map(calmcar::radar::RadarObjects &objects, calmcar::SRRObjects &srr_onjs_msg);

private:
void stop();
void SubRunRadar();
bool OnceProcess(const RadarFusionInput& input, RadarFusionOutput& output);

std::atomic<bool> is_running_;
std::thread recinfo_thread_;

RadarFusionInput real_input_;
RadarFusionOutput real_output_;

std::mutex data_mutex_;
bool has_input_;
bool has_output_;



// // 1. 局部转全局
// float global_x, global_y;
// local2global(tc.car_pose, tc.local_x, tc.local_y, global_x, global_y);

// // 2. 全局转局部（验证互逆性）
// float local_x_back, local_y_back;
// global2local(tc.car_pose, global_x, global_y, local_x_back, local_y_back);

// std::cout << "【" << tc.desc << "】" << std::endl;
// std::cout << "  本车全局坐标：x=" << tc.car_pose.x << ", y=" << tc.car_pose.y << ", heading=" << tc.car_pose.heading << " rad" << std::endl;
// std::cout << "  原始局部坐标：x=" << tc.local_x << ", y=" << tc.local_y << std::endl;
// std::cout << "  转换后全局坐标：x=" << global_x << ", y=" << global_y << std::endl;
// std::cout << "  全局转回局部坐标：x=" << local_x_back << ", y=" << local_y_back << std::endl;
// std::cout << "  转换误差：Δx=" << std::scientific << err_x << ", Δy=" << err_y << std::fixed << std::endl;
// std::cout << "----------------------------------------" << std::endl << std::endl;
};