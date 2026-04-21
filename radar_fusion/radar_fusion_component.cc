#include "radar_fusion_component.h"

RadarFusionComponent::RadarFusionComponent()  : has_input_(false), has_output_(false), is_running_(false) {
}

RadarFusionComponent::~RadarFusionComponent()
{
  stop();
}

void RadarFusionComponent::stop()
{
  is_running_ = false;

  if (recinfo_thread_.joinable())
  {
    recinfo_thread_.join();
  }
  printf("RadarFusionComponent thread is Stop.\n");
}

bool RadarFusionComponent::Init(const std::string &config_path)
{
  printf("RadarFusionComponent::Init start\n");
  radar_fusion_ = std::make_shared<calmcar::radar::RadarFusion>(config_path);
  if (!radar_fusion_)
  {
    return false;
  }

  is_running_ = true;
  recinfo_thread_ = std::thread{std::mem_fn(&RadarFusionComponent::SubRunRadar), this};
  printf("RadarFusionComponent Thread is running.\n");

  return radar_fusion_->Init();
}

bool RadarFusionComponent::Proc(const RadarFusionInput &input, RadarFusionOutput *output)
{
  if (output == nullptr) {
    return false;
  }

  {
    std::lock_guard<std::mutex> lock(data_mutex_);

    real_input_ = input; 
    has_input_ = true;   
  
    if (has_output_)
    {
      *output = real_output_;
    }
    else
    {
      // 3. 没有新结果，设置默认状态
      output->work_status.processing_status = 0; 
      output->work_status.counter = counter_; 
      // output.work_status.version = MAJOR_VERSION * 10000 +
      //                                             MINOR_VERSION * 100 +
      //                                             PATCH_VERSION;
    }
  }
  return true;
}

void RadarFusionComponent::SubRunRadar()
{
  printf("Start RadarFusionComponent::SubRunRadar.\n");
  auto wake_time = std::chrono::steady_clock::now();
  while (is_running_)
  {
    // heart beat
    counter_ = counter_ + 1;
    if (counter_ > 255)
    {
      counter_ = 1;
    }

    bool is_update = false;
    RadarFusionInput local_input;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (has_input_)
      {
        local_input = real_input_;
        is_update = true;
        has_input_ = false;
      }
    }
    if (is_update)
    {
      // lantecy total
      struct timeval timeStart, timeEnd;
      gettimeofday(&timeStart, NULL);

      RadarFusionOutput local_output;
      OnceProcess(local_input, local_output); 

      gettimeofday(&timeEnd, NULL);
      double lantecy_time = ((timeEnd.tv_sec - timeStart.tv_sec) +
                        (double)(timeEnd.tv_usec - timeStart.tv_usec) / 1000000) *
                        1000;
      // copy output
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        real_output_ = local_output;
        has_output_ = true;
      }

      printf("[SubRunRadar Total Lantecy]: %.2lf ms\n", lantecy_time);
    }
    // period
    wake_time += std::chrono::milliseconds(100); // 100ms
    std::this_thread::sleep_until(wake_time);
  }
  printf("Stop RadarFusionComponent::SubRunRadar.\n");
}

bool RadarFusionComponent::OnceProcess(const RadarFusionInput &input, RadarFusionOutput &output)
{
  if (!msg2Radar(input))
  {
    printf("msg2Radar failed\n");
    return false; // 代替 continue
  }

  // 维护 GlobalPose Buffer
  for (size_t i = 0; i < input_message_.global_pose_buffer.counter; i++)
  {
    global_pose_buffer_.push_back(input_message_.global_pose_buffer.global_pose[i]);
    if (global_pose_buffer_.size() > 100)
    {
      global_pose_buffer_.pop_front();
    }
  }

  // 8855 -> Global
  // TODO(Shane.Liu 2026-02-09): 记录上一帧时间戳，与新接收的数据对比时间，丢弃已处理的数据帧

  std::map<std::string, std::shared_ptr<SensorFrameMessage const>> sensor_frames;

  // 构建前雷达消息
  auto front_msg = std::make_shared<SensorFrameMessage>();
  front_msg->sensor_name_ = "front";
  front_msg->timestamp_ = static_cast<double>(input_message_.front_radar_objects.time_stamp) * 1e-6;
  front_msg->frame_ = std::make_shared<calmcar::radar::RadarObjects>(input_message_.front_radar_objects);
  sensor_frames["front"] = front_msg;

  // 构建左后雷达消息
  auto rear_left_msg = std::make_shared<SensorFrameMessage>();
  rear_left_msg->sensor_name_ = "rear_left";
  rear_left_msg->timestamp_ = static_cast<double>(input_message_.rear_left_radar_objects.time_stamp) * 1e-6;
  rear_left_msg->frame_ = std::make_shared<calmcar::radar::RadarObjects>(input_message_.rear_left_radar_objects);
  sensor_frames["rear_left"] = rear_left_msg;

  // 构建右后雷达消息
  auto rear_right_msg = std::make_shared<SensorFrameMessage>();
  rear_right_msg->sensor_name_ = "rear_right";
  rear_right_msg->timestamp_ = static_cast<double>(input_message_.rear_right_radar_objects.time_stamp) * 1e-6;
  rear_right_msg->frame_ = std::make_shared<calmcar::radar::RadarObjects>(input_message_.rear_right_radar_objects);
  sensor_frames["rear_right"] = rear_right_msg;

  // Process Obj
  // todo:Output convert to GlobalPose
  calmcar::radar::RadarObjects fused_objects;
  if (!radar_fusion_->Process(sensor_frames, &fused_objects))
  {
    printf("RadarFusionComponent::Failed radar_fusion Process.\n");
    return false;
  }
  // copy 2 msg
  if (!radar2Msg(fused_objects, output))
  {
    printf("RadarFusionComponent::Failed radar2Msg.\n");
    return false;
  }
  return true;
}

void RadarFusionComponent::local2global(const calmcar::radar::GlobalPoseEstimation &car_pose,
                                        float point_x, float point_y,
                                        float &global_x, float &global_y)
{
  float rho = sqrtf(point_x * point_x + point_y * point_y); // 距离（单精度浮点）
  if (rho != 0)
  {
    float theta = acosf(point_x / rho); // 局部坐标系下的角度
    if (point_y < 0)
    {
      theta = -theta;
    }
    // 旋转（航向角补偿）
    point_x = rho * cosf(theta - car_pose.heading);
    point_y = rho * sinf(theta - car_pose.heading);
  }
  // 平移（加上本车全局坐标）
  global_x = point_x + car_pose.x;
  global_y = point_y + car_pose.y;
}

/**
 * @brief 全局坐标系转车辆坐标系（对应MATLAB的global2local）
 * @param car_pose 本车在全局坐标系下的位姿
 * @param point_x  待转换点在全局坐标系下的x坐标
 * @param point_y  待转换点在全局坐标系下的y坐标
 * @param local_x  输出：转换后的车辆坐标系x坐标
 * @param local_y  输出：转换后的车辆坐标系y坐标
 */
void RadarFusionComponent::global2local(const calmcar::radar::GlobalPoseEstimation &car_pose,
                                        float point_x, float point_y,
                                        float &local_x, float &local_y)
{
  // 计算相对偏移
  float dx = point_x - car_pose.x;
  float dy = point_y - car_pose.y;
  float len = sqrtf(dx * dx + dy * dy);

  float theta = 0.0f;
  if (len > 1e-6)
  { // 避免除零（极小值判断）
    theta = acosf(dx / len);
  }

  // 角度修正（y轴偏移为负时角度取反）
  if (point_y < car_pose.y)
  {
    theta = -theta;
  }

  // 旋转（航向角补偿）
  float alpha = theta + car_pose.heading;
  local_x = len * cosf(alpha);
  local_y = len * sinf(alpha);
}

bool RadarFusionComponent::QueryNearestLocalization(const double &timestamp, calmcar::radar::GlobalPoseEstimation &localization)
{
  if (global_pose_buffer_.empty())
  {
    std::cout << "QueryNearestLocalization: Localization message NOT received." << std::endl;
    return false;
  }
  // 减少时间戳以补偿传感器数据传输和处理延迟（现设为0.0，后续可调整）
  double stamp = timestamp - 0.0;
  double loc_ts;
  auto it = global_pose_buffer_.begin();
  for (; it != global_pose_buffer_.end(); ++it)
  {
    localization = *it;
    loc_ts = localization.time_stamp * 1e-6; // ms -> s
    if (loc_ts < stamp) {
      continue;
    } else {
      break;
    }
  }
  // 若遍历完毕仍未找到时间戳>=stamp的目标，取最后一个（即最近一帧）
  if (it == global_pose_buffer_.end() && !global_pose_buffer_.empty()) {
    localization = global_pose_buffer_.back();
  }
  return true;
}

bool RadarFusionComponent::radar2Msg(const calmcar::radar::RadarObjects &fused_objects, RadarFusionOutput *output)
{
  // 空指针安全检查
  if (!output) {
    return false;
  }

  auto &res_obj = fused_objects;
  auto &fused_obj = output->fused_objects;
  fused_obj.time_stamp = res_obj.time_stamp;
  fused_obj.time_stamp_can = res_obj.time_stamp_can;
  fused_obj.counter = res_obj.counter;
  fused_obj.object_cnt = res_obj.object_cnt;

  // 确保目标数组容量足够，避免越界访问
  if (res_obj.object_cnt > fused_obj.radar_object_set.capacity()) {
    fused_obj.radar_object_set.resize(res_obj.object_cnt);
  }

  // 使用 memcpy 批量复制所有雷达目标字段（性能优化，避免逐字段赋值）
  // 注意：雷达目标对象为 POD 类型，无虚函数和动态分配，可安全使用 memcpy
  static_assert(sizeof(calmcar::radar::RadarObjectInfo) == sizeof(fused_obj.radar_object_set[0]),
                "RadarObjectInfo size mismatch");
  for (uint8_t i = 0; i < res_obj.object_cnt; ++i) {
    std::memcpy(&fused_obj.radar_object_set[i],
                &res_obj.radar_object_set[i],
                sizeof(calmcar::radar::RadarObjectInfo));
  }

  // for (int i = 0; i < res_obj.object_cnt; ++i)
  // {
  //   fused_obj.radar_object_set[i].width = res_obj.radar_object_set[i].width;
  //   fused_obj.radar_object_set[i].length = res_obj.radar_object_set[i].length;
  //   fused_obj.radar_object_set[i].height = res_obj.radar_object_set[i].height;
  //   fused_obj.radar_object_set[i].rcs = res_obj.radar_object_set[i].rcs;

  //   fused_obj.radar_object_set[i].rel_vel_x = res_obj.radar_object_set[i].rel_vel_x;
  //   fused_obj.radar_object_set[i].rel_vel_y = res_obj.radar_object_set[i].rel_vel_y;
  //   fused_obj.radar_object_set[i].abs_vel_x_var = res_obj.radar_object_set[i].abs_vel_x_var;
  //   fused_obj.radar_object_set[i].abs_vel_y_var = res_obj.radar_object_set[i].abs_vel_y_var;
  //   fused_obj.radar_object_set[i].abs_vel_x = res_obj.radar_object_set[i].abs_vel_x;
  //   fused_obj.radar_object_set[i].abs_vel_y = res_obj.radar_object_set[i].abs_vel_y;
  //   fused_obj.radar_object_set[i].abs_accel_x_var = res_obj.radar_object_set[i].abs_accel_x_var;
  //   fused_obj.radar_object_set[i].abs_accel_y_var = res_obj.radar_object_set[i].abs_accel_y_var;
  //   fused_obj.radar_object_set[i].abs_accel_x = res_obj.radar_object_set[i].abs_accel_x;
  //   fused_obj.radar_object_set[i].abs_accel_y = res_obj.radar_object_set[i].abs_accel_y;
  //   fused_obj.radar_object_set[i].dist_x_var = res_obj.radar_object_set[i].dist_x_var;
  //   fused_obj.radar_object_set[i].dist_y_var = res_obj.radar_object_set[i].dist_y_var;
  //   fused_obj.radar_object_set[i].dis_x = res_obj.radar_object_set[i].dis_x;
  //   fused_obj.radar_object_set[i].dis_y = res_obj.radar_object_set[i].dis_y;
  //   fused_obj.radar_object_set[i].global_dis_x = res_obj.radar_object_set[i].global_dis_x;
  //   fused_obj.radar_object_set[i].global_dis_y = res_obj.radar_object_set[i].global_dis_y;
  //   fused_obj.radar_object_set[i].orin_angle = res_obj.radar_object_set[i].orin_angle;
  //   fused_obj.radar_object_set[i].obstacle_prob = res_obj.radar_object_set[i].obstacle_prob;
  //   fused_obj.radar_object_set[i].ret_0 = res_obj.radar_object_set[i].ret_0;

  //   fused_obj.radar_object_set[i].id = res_obj.radar_object_set[i].id;
  //   fused_obj.radar_object_set[i].type = res_obj.radar_object_set[i].type;
  //   fused_obj.radar_object_set[i].moving_sts = res_obj.radar_object_set[i].moving_sts;
  //   fused_obj.radar_object_set[i].measured_st = res_obj.radar_object_set[i].measured_st;
  //   fused_obj.radar_object_set[i].exist_prob = res_obj.radar_object_set[i].exist_prob;
  //   fused_obj.radar_object_set[i].obj_confidence = res_obj.radar_object_set[i].obj_confidence;
  //   fused_obj.radar_object_set[i].dyn_prob = res_obj.radar_object_set[i].dyn_prob;
  //   fused_obj.radar_object_set[i].target_source = res_obj.radar_object_set[i].target_source;
  //   fused_obj.radar_object_set[i].obj_valid = res_obj.radar_object_set[i].obj_valid;
  //   fused_obj.radar_object_set[i].ret_1 = res_obj.radar_object_set[i].ret_1;
  //   fused_obj.radar_object_set[i].ret_2 = res_obj.radar_object_set[i].ret_2;
  // }

  return true;
}

bool RadarFusionComponent::msg2Radar(const RadarFusionInput &input)
{
  // Glb Buffer
  for (size_t i = 0; i < 10; ++i)
  {
    std::memcpy(&input_message_.global_pose_buffer.global_pose[i],
                &input.global_pose_buffer.global_pose[i],
                sizeof(calmcar::GlobalPoseEstimation));
  }
  input_message_.global_pose_buffer.counter = input.global_pose_buffer.counter;
  // PerceptionCmd
  input_message_.perception_command.time_stamp = input.perception_command.time_stamp;
  input_message_.perception_command.system_command = input.perception_command.system_command;
  input_message_.perception_command.system_reset = input.perception_command.system_reset;
  // CarInfo
  input_message_.car_info_h.time_stamp = input.car_info_h.time_stamp;
  input_message_.car_info_h.time_stamp_can = input.car_info_h.time_stamp_can;
  input_message_.car_info_h.velocity = input.car_info_h.vehicle_speed.vehicle_speed;
  // IMUINFO
  input_message_.imu_info.time_stamp = input.imu_info.time_stamp;
  input_message_.imu_info.time_stamp_ins = input.imu_info.time_stamp_ins;
  input_message_.imu_info.accel_x = input.imu_info.acce_x;
  input_message_.imu_info.accel_y = input.imu_info.acce_y;
  input_message_.imu_info.accel_z = input.imu_info.acce_z;
  input_message_.imu_info.gyro_x = input.imu_info.gyro_x;
  input_message_.imu_info.gyro_y = input.imu_info.gyro_y;
  input_message_.imu_info.gyro_z = input.imu_info.gyro_z;
  input_message_.imu_info.heading = input.imu_info.heading;
  input_message_.imu_info.pitch = input.imu_info.pitch;
  input_message_.imu_info.roll = input.imu_info.roll;
  // Glb
  input_message_.localization.time_stamp = input.localization.time_stamp;
  input_message_.localization.time_stamp_can = input.localization.time_stamp_can;
  input_message_.localization.heading = input.localization.heading;
  input_message_.localization.pitch = input.localization.pitch;
  input_message_.localization.roll = input.localization.roll;
  input_message_.localization.x = input.localization.x;
  input_message_.localization.y = input.localization.y;
  input_message_.localization.z = input.localization.z;

  return true;
}

/**
 * @brief 将前向雷达原始消息更新至内部数据结构
 * @note [DEPRECATED] 当前未使用，数据转换通过 msg2Radar 实现
 */
void RadarFusionComponent::updateFrontRadarObject(calmcar::LRRObjects &lrr_objs_msg)
{
  auto &front_obj = input_message_.front_radar_objects;

  front_obj.time_stamp = lrr_objs_msg.time_stamp;
  front_obj.time_stamp_can = lrr_objs_msg.time_stamp_can;
  front_obj.counter = lrr_objs_msg.counter;
  front_obj.object_cnt = lrr_objs_msg.object_cnt;

  front_obj.radar_object_set.reserve(front_obj.object_cnt);
  // 遍历所有64个雷达对象
  for (int i = 0; i < front_obj.object_cnt; ++i)
  {
    front_obj.radar_object_set[i].width = lrr_objs_msg.radar_object_set[i].width;
    front_obj.radar_object_set[i].length = lrr_objs_msg.radar_object_set[i].length;
    front_obj.radar_object_set[i].height = lrr_objs_msg.radar_object_set[i].height;
    front_obj.radar_object_set[i].rcs = lrr_objs_msg.radar_object_set[i].rcs;

    front_obj.radar_object_set[i].rel_vel_x = lrr_objs_msg.radar_object_set[i].rel_vel_x;
    front_obj.radar_object_set[i].rel_vel_y = lrr_objs_msg.radar_object_set[i].rel_vel_y;
    front_obj.radar_object_set[i].abs_vel_x_var = lrr_objs_msg.radar_object_set[i].abs_vel_x_var;
    front_obj.radar_object_set[i].abs_vel_y_var = lrr_objs_msg.radar_object_set[i].abs_vel_y_var;
    front_obj.radar_object_set[i].abs_vel_x = lrr_objs_msg.radar_object_set[i].abs_vel_x;
    front_obj.radar_object_set[i].abs_vel_y = lrr_objs_msg.radar_object_set[i].abs_vel_y;
    front_obj.radar_object_set[i].abs_accel_x_var = lrr_objs_msg.radar_object_set[i].abs_accel_x_var;
    front_obj.radar_object_set[i].abs_accel_y_var = lrr_objs_msg.radar_object_set[i].abs_accel_y_var;
    front_obj.radar_object_set[i].abs_accel_x = lrr_objs_msg.radar_object_set[i].abs_accel_x;
    front_obj.radar_object_set[i].abs_accel_y = lrr_objs_msg.radar_object_set[i].abs_accel_y;
    front_obj.radar_object_set[i].dist_x_var = lrr_objs_msg.radar_object_set[i].dist_x_var;
    front_obj.radar_object_set[i].dist_y_var = lrr_objs_msg.radar_object_set[i].dist_y_var;
    front_obj.radar_object_set[i].dis_x = lrr_objs_msg.radar_object_set[i].dis_x;
    front_obj.radar_object_set[i].dis_y = lrr_objs_msg.radar_object_set[i].dis_y;
    front_obj.radar_object_set[i].global_dis_x = lrr_objs_msg.radar_object_set[i].global_dis_x;
    front_obj.radar_object_set[i].global_dis_y = lrr_objs_msg.radar_object_set[i].global_dis_y;
    front_obj.radar_object_set[i].orin_angle = lrr_objs_msg.radar_object_set[i].orin_angle;
    front_obj.radar_object_set[i].obstacle_prob = lrr_objs_msg.radar_object_set[i].obstacle_prob;
    front_obj.radar_object_set[i].ret_0 = lrr_objs_msg.radar_object_set[i].ret_0;

    front_obj.radar_object_set[i].id = lrr_objs_msg.radar_object_set[i].id;
    front_obj.radar_object_set[i].type = lrr_objs_msg.radar_object_set[i].type;
    front_obj.radar_object_set[i].moving_sts = lrr_objs_msg.radar_object_set[i].moving_sts;
    front_obj.radar_object_set[i].measured_st = lrr_objs_msg.radar_object_set[i].measured_st;
    front_obj.radar_object_set[i].exist_prob = lrr_objs_msg.radar_object_set[i].exist_prob;
    front_obj.radar_object_set[i].obj_confidence = lrr_objs_msg.radar_object_set[i].obj_confidence;
    front_obj.radar_object_set[i].dyn_prob = lrr_objs_msg.radar_object_set[i].dyn_prob;
    front_obj.radar_object_set[i].target_source = lrr_objs_msg.radar_object_set[i].target_source;
    front_obj.radar_object_set[i].obj_valid = lrr_objs_msg.radar_object_set[i].obj_valid;
    front_obj.radar_object_set[i].ret_1 = lrr_objs_msg.radar_object_set[i].ret_1;
    front_obj.radar_object_set[i].ret_2 = lrr_objs_msg.radar_object_set[i].ret_2;
  }
}

/**
 * @brief 将左后雷达原始消息更新至内部数据结构
 * @note [DEPRECATED] 当前未使用，数据转换通过 msg2Radar 实现
 */
void RadarFusionComponent::updateRearLeftRadarObject(calmcar::SRRObjects &srr_onjs_msg)
{
  srrobjects_map(input_message_.rear_left_radar_objects, srr_onjs_msg);
}

/**
 * @brief 将右后雷达原始消息更新至内部数据结构
 * @note [DEPRECATED] 当前未使用，数据转换通过 msg2Radar 实现
 */
void RadarFusionComponent::updateRearRightRadarObject(calmcar::SRRObjects &srr_onjs_msg)
{
  srrobjects_map(input_message_.rear_right_radar_objects, srr_onjs_msg);
}

void RadarFusionComponent::srrobjects_map(calmcar::radar::RadarObjects &objects, calmcar::SRRObjects &srr_onjs_msg)
{
  objects.time_stamp = srr_onjs_msg.time_stamp;
  objects.time_stamp_can = srr_onjs_msg.time_stamp_can;
  objects.counter = srr_onjs_msg.counter;
  objects.object_cnt = srr_onjs_msg.object_cnt;

  objects.radar_object_set.reserve(objects.object_cnt);
  for (int i = 0; i < objects.object_cnt; ++i)
  {
    objects.radar_object_set[i].width = srr_onjs_msg.radar_object_set[i].width;
    objects.radar_object_set[i].length = srr_onjs_msg.radar_object_set[i].length;
    objects.radar_object_set[i].height = srr_onjs_msg.radar_object_set[i].height;
    objects.radar_object_set[i].rcs = srr_onjs_msg.radar_object_set[i].rcs;

    objects.radar_object_set[i].rel_vel_x = srr_onjs_msg.radar_object_set[i].rel_vel_x;
    objects.radar_object_set[i].rel_vel_y = srr_onjs_msg.radar_object_set[i].rel_vel_y;
    objects.radar_object_set[i].abs_vel_x_var = srr_onjs_msg.radar_object_set[i].abs_vel_x_var;
    objects.radar_object_set[i].abs_vel_y_var = srr_onjs_msg.radar_object_set[i].abs_vel_y_var;
    objects.radar_object_set[i].abs_vel_x = srr_onjs_msg.radar_object_set[i].abs_vel_x;
    objects.radar_object_set[i].abs_vel_y = srr_onjs_msg.radar_object_set[i].abs_vel_y;
    objects.radar_object_set[i].abs_accel_x_var = srr_onjs_msg.radar_object_set[i].abs_accel_x_var;
    objects.radar_object_set[i].abs_accel_y_var = srr_onjs_msg.radar_object_set[i].abs_accel_y_var;
    objects.radar_object_set[i].abs_accel_x = srr_onjs_msg.radar_object_set[i].abs_accel_x;
    objects.radar_object_set[i].abs_accel_y = srr_onjs_msg.radar_object_set[i].abs_accel_y;
    objects.radar_object_set[i].dist_x_var = srr_onjs_msg.radar_object_set[i].dist_x_var;
    objects.radar_object_set[i].dist_y_var = srr_onjs_msg.radar_object_set[i].dist_y_var;
    objects.radar_object_set[i].dis_x = srr_onjs_msg.radar_object_set[i].dis_x;
    objects.radar_object_set[i].dis_y = srr_onjs_msg.radar_object_set[i].dis_y;
    objects.radar_object_set[i].global_dis_x = srr_onjs_msg.radar_object_set[i].global_dis_x;
    objects.radar_object_set[i].global_dis_y = srr_onjs_msg.radar_object_set[i].global_dis_y;
    objects.radar_object_set[i].orin_angle = srr_onjs_msg.radar_object_set[i].orin_angle;
    objects.radar_object_set[i].obstacle_prob = srr_onjs_msg.radar_object_set[i].obstacle_prob;
    objects.radar_object_set[i].ret_0 = srr_onjs_msg.radar_object_set[i].ret_0;

    objects.radar_object_set[i].id = srr_onjs_msg.radar_object_set[i].id;
    objects.radar_object_set[i].type = srr_onjs_msg.radar_object_set[i].type;
    objects.radar_object_set[i].moving_sts = srr_onjs_msg.radar_object_set[i].moving_sts;
    objects.radar_object_set[i].measured_st = srr_onjs_msg.radar_object_set[i].measured_st;
    objects.radar_object_set[i].exist_prob = srr_onjs_msg.radar_object_set[i].exist_prob;
    objects.radar_object_set[i].obj_confidence = srr_onjs_msg.radar_object_set[i].obj_confidence;
    objects.radar_object_set[i].dyn_prob = srr_onjs_msg.radar_object_set[i].dyn_prob;
    objects.radar_object_set[i].target_source = srr_onjs_msg.radar_object_set[i].target_source;
    objects.radar_object_set[i].obj_valid = srr_onjs_msg.radar_object_set[i].obj_valid;
    objects.radar_object_set[i].ret_1 = srr_onjs_msg.radar_object_set[i].ret_1;
    objects.radar_object_set[i].ret_2 = srr_onjs_msg.radar_object_set[i].ret_2;
  }
}