#pragma once
#include <cstdint>
#include <iostream>
#include <vector>

namespace calmcar {
namespace radar {

struct GlobalPoseEstimation {
  uint64_t time_stamp;      // ms
  uint64_t time_stamp_can;  // ms
  double x;                 // m
  double y;                 // m
  double z;                 // m
  double heading;           // rad
  double pitch;             // rad
  double roll;              // rad
};

typedef struct {
  uint8_t counter;
  GlobalPoseEstimation global_pose[10];
} GlobalPoseBuffer;

struct CarInfoH {
  uint64_t time_stamp;      // ms
  uint64_t time_stamp_can;  // ms
  double velocity;          // km/h
};

struct ImuInfo {
  uint64_t time_stamp;      // ms
  uint64_t time_stamp_ins;  // ms
  double accel_x;           // m/s^2
  double accel_y;           // m/s^2
  double accel_z;           // m/s^2
  double gyro_x;            // rad/s
  double gyro_y;            // rad/s
  double gyro_z;            // rad/s
  double heading;
  double pitch;
  double roll;
};

struct WorkingStatus {
  uint64_t time_stamp;
  uint8_t counter;
  uint32_t version; // eg.2603301028
  uint8_t processing_status; // 0-开启 1-初始化中 2-运行中 3-配置错误 4-长时间未接收到需要的信号 255-resetting
  uint8_t processing_status2;
  uint8_t processing_status3;
  uint8_t processing_status4;
  uint8_t processing_status5;
};

struct PerceptionCommand {
  uint64_t time_stamp;  // ms
   // "0x00:default
  // 0x01:system on
  // 0x05:start searching parallel&vertical slot&oblique slot
  // 0x06:start parking controling
  // 0x07:start parking out system on
  // 0x08:start parallel forward left parking out
  // 0x09:start parallel forward right parking out
  // 0x0a:start perpendicular forward left parking out
  // 0x0b:start perpendicular forward right parking out
  // 0x0c:start perpendicular backward left parking out
  // 0x0d:start perpendicular backward right parking out
  // 0x0e:start oblique forward left parking out
  // 0x0f:start oblique forward right parking out
  // 0x10:start oblique backward left parking out
  // 0x11:start oblique backward right parking out
  // 0x12:start parking out control
  // 0x13:Straight in and out
  // 0x14:search paused
  // 0x15:self_choose_parking_in （上汽J6B使用）
  // 0x16:Perpendicular Straight forward out
  // 0x17: oblique Straight forward out
  // 0x18: Perpendicular Straight backword out
  // 0x20: Start TBA controlling
  // 0x21:head in parking（上汽J6B新增）
  // 0x22: Head left offset
  // 0x23: Head right offset
  // 0x24: left offset
  // 0x25: right offset
  // 0x26: start parallel left backward parking out
  // 0x27: start parallel right backward parking out
  // 0x41:crusing+searching（给fusion用）
  // 0x42:crusing
  // 0x43:crusing end
  // 0x44.searching in mapping 不推荐库位
  // 0x50:一键贴边
  // 0x51:一键左贴边
  // 0x52:一键右贴边
  // 0x54:start OCE parking
  // 0x55: EAPM active
  // 0x60：居中（新增）
  // 0x61：左偏置（新增）
  // 0x62：右偏置（新增）
  uint8_t system_command;
  uint8_t system_reset;
};

class GlobalPose {
 public:
  double x;
  double y;
  double z;
  double roll;
  double pitch;
  double yaw;
  double velocity_x;
  double velocity_y;
  double velocity_z;

 public:
  GlobalPose() { reset(); }

  ~GlobalPose() = default;

  // 重置所有成员为 0
  void reset() {
    x = 0.0;
    y = 0.0;
    z = 0.0;
    roll = 0.0;
    pitch = 0.0;
    yaw = 0.0;
    velocity_x = 0.0;
    velocity_y = 0.0;
    velocity_z = 0.0;
  }

  // 打印当前状态
  void Print() const {
    std::cout << "GlobalPose:" << std::endl;
    std::cout << "  Position  : (" << x << ", " << y << ", " << z << ")\n";
    std::cout << "  Orientation: (roll=" << roll << ", pitch=" << pitch << ", yaw=" << yaw << ")\n";
    std::cout << "  Velocity  : (" << velocity_x << ", " << velocity_y << ", " << velocity_z << ")\n";
  }
};

// std::list<GlobalPose> poses;
// poses.emplace_back();

class RadarObjectInfo {
 public:
  uint8_t id;
  uint8_t type;

  float width;
  float length;
  float height;
  float rcs;

  uint8_t moving_sts;
  uint8_t measured_st;

  float rel_vel_x;
  float rel_vel_y;

  float abs_vel_x_var;
  float abs_vel_y_var;
  float abs_vel_x;
  float abs_vel_y;

  float abs_accel_x_var;
  float abs_accel_y_var;
  float abs_accel_x;
  float abs_accel_y;

  float dist_x_var;
  float dist_y_var;
  float dis_x;
  float dis_y;
  float global_dis_x;
  float global_dis_y;

  float orin_angle;

  uint8_t exist_prob;
  uint8_t obj_confidence;
  uint8_t dyn_prob;
  uint8_t target_source;

  float obstacle_prob;

  uint8_t obj_valid;

  float ret_0;
  uint8_t ret_1;
  uint8_t ret_2;

 public:
  RadarObjectInfo() { reset(); }

  void reset() {
    id = 0;
    type = 0;

    width = length = height = 0.0f;
    rcs = 0.0f;

    moving_sts = 0;
    measured_st = 0;

    rel_vel_x = rel_vel_y = 0.0f;

    abs_vel_x_var = abs_vel_y_var = 0.0f;
    abs_vel_x = abs_vel_y = 0.0f;

    abs_accel_x_var = abs_accel_y_var = 0.0f;
    abs_accel_x = abs_accel_y = 0.0f;

    dist_x_var = dist_y_var = 0.0f;
    dis_x = dis_y = 0.0f;
    global_dis_x = global_dis_y = 0.0f;

    orin_angle = 0.0f;

    exist_prob = 0;
    obj_confidence = 0;
    dyn_prob = 0;
    target_source = 0;  // 0 unknown 1 front 2 rear-left 3 rear-right 4 front-left 5 front-right 6 fusion

    obstacle_prob = 0.0f;

    obj_valid = 0;

    ret_0 = 0.0f;
    ret_1 = 0;
    ret_2 = 0;
  }

  void print() const {
    std::cout << "Object ID: " << static_cast<int>(id) << ", Pos(" << dis_x << ", " << dis_y << ")"
              << ", Vel(" << abs_vel_x << ", " << abs_vel_y << ")"
              << ", Valid=" << static_cast<int>(obj_valid) << std::endl;
  }
};

class RadarObjects {
 public:
  uint64_t time_stamp;
  uint64_t time_stamp_can;

  uint8_t counter;
  uint8_t object_cnt;

  std::vector<RadarObjectInfo> radar_object_set;

 public:
  RadarObjects() {
    reset();
    radar_object_set.reserve(64);  // 预留最多64个目标
  }

  void reset() {
    time_stamp = 0;
    time_stamp_can = 0;
    counter = 0;
    object_cnt = 0;

    radar_object_set.clear();
  }

  uint8_t size() const { return static_cast<uint8_t>(radar_object_set.size()); }

  // 添加目标
  void addObject(const RadarObjectInfo &obj) {
    if (radar_object_set.size() >= 64) return;

    radar_object_set.push_back(obj);
    object_cnt = size();
  }

  // 打印全部目标
  void printAll() const {
    std::cout << "RadarObjects Count: " << radar_object_set.size() << std::endl;

    for (const auto &obj : radar_object_set) {
      obj.print();
    }
  }
};

}  // namespace radar
}  // namespace calmcar
