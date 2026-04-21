#include "obstacle_radar_fusion.h"

namespace calmcar {
namespace radar {

RadarFusion::RadarFusion(std::string config_path) {
  ReadParameters(config_path);
}

RadarFusion::~RadarFusion() {
  // Destructor implementation (if needed)
}

bool RadarFusion::Init() {
  // Initialization logic (if needed)
  return true;
}

bool RadarFusion::ReadParameters(std::string conf_path) {
  YAML::Node all_param_node;
  bool tmp = LoadFile(conf_path, all_param_node);
  if (!tmp) return false;

  YAML::Node param_node;
  if (!YamlSubNode(all_param_node, "RadarFusion", param_node)) {
    return false;
  }

  // ========== 速度阈值 ==========
  YamlRead(param_node, "lowspeed_threshold", lowspeed_threshold_, 5.0);
  YamlRead(param_node, "lowspeed_distance_threshold", lowspeed_distance_threshold_, 3.0);
  YamlRead(param_node, "highspeed_distance_threshold", highspeed_distance_threshold_, 8.0);
  YamlRead(param_node, "lowspeed_speed_threshold", lowspeed_speed_threshold_, 1.0);
  YamlRead(param_node, "highspeed_speed_threshold", highspeed_speed_threshold_, 2.0);

  // ========== 尺寸阈值 ==========
  YamlRead(param_node, "size_lowspeed_threshold", size_lowspeed_threshold_, 0.5);
  YamlRead(param_node, "lowspeed_size_length_threshold", lowspeed_size_length_threshold_, 5.0);
  YamlRead(param_node, "lowspeed_size_wideth_threshold", lowspeed_size_wideth_threshold_, 2.0);
  YamlRead(param_node, "lowspeed_size_height_threshold", lowspeed_size_height_threshold_, 3.0);
  YamlRead(param_node, "highspeed_size_length_threshold", highspeed_size_length_threshold_, 6.0);
  YamlRead(param_node, "highspeed_size_wideth_threshold", highspeed_size_wideth_threshold_, 2.5);
  YamlRead(param_node, "highspeed_size_height_threshold", highspeed_size_height_threshold_, 4.0);

  // ========== 匹配阈值 ==========
  YamlRead(param_node, "min_distance", min_distance_, 0.5);
  YamlRead(param_node, "delta_distance", delta_distance_, 10.0);
  YamlRead(param_node, "delta_speed", delta_speed_, 5.0);
  YamlRead(param_node, "single_radar_max_id", single_radar_max_id_, 64);
  YamlRead(param_node, "match_min_distance_thresh", match_min_distance_thresh_, 1.5);

  return true;
}


bool RadarFusion::Process(
    std::map<std::string, std::shared_ptr<SensorFrameMessage const>> sensor_frames,
    calmcar::radar::RadarObjects* objects) {
  auto start_time = std::chrono::steady_clock::now();

  // TODO(Shane.Liu 2026-02-02): 保证首先处理主雷达数据
  // 1) change different radar id to different section
  // ChangeObjectId(single_radar_max_id_);
  // 2) build fusion output
  sensor_frames_ = sensor_frames;
  calmcar::radar::RadarObjects fused_objects;

  for (const auto& frame_pair : sensor_frames_) {
    const std::string& sensor_name = frame_pair.first;
    const auto& sensor_frame = frame_pair.second;
    const std::shared_ptr<const calmcar::radar::RadarObjects> current_objects = sensor_frame->frame_;
    if (current_objects == nullptr || current_objects->size() == 0) {
      continue;
    }
    // 3) radar fusion algorithm
    if (fused_objects.size() == 0) {
      bool is_main_sensor = true;
      FuseRadar(current_objects, &fused_objects, is_main_sensor);
    } else {
      bool is_main_sensor = false;
      FuseRadar(current_objects, &fused_objects, is_main_sensor);
    }
  }
  // 4) add yaw / polygon
  // 5) fill output // optional road map filter
  // 6) Add Version Num.Tmp
  fused_objects.time_stamp = PlatformGetMs();
  fused_objects.time_stamp_can = 2603170956; // version number
  if (objects) {
    *objects = fused_objects;
  }

  auto end_time = std::chrono::steady_clock::now();
  auto time_diff =
      std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();

  return true;
}

void RadarFusion::FuseRadar(const std::shared_ptr<const calmcar::radar::RadarObjects> input_objects,
                            calmcar::radar::RadarObjects* fused_objects, bool is_main_sensor) {
  // 初始化融合门控距离（只在外层设置一次，循环内不再覆盖）
  delta_distance_ = 10.0;  // m
  // Radar fusion logic to be implemented
  for (size_t i = 0; i < input_objects->radar_object_set.size(); ++i) {
    const calmcar::radar::RadarObjectInfo& obj = input_objects->radar_object_set[i];
    // filter
    double obj_vx = obj.abs_vel_x;
    double obj_vy = obj.abs_vel_y;
    double obj_speed = std::sqrt(obj_vx*obj_vx + obj_vy*obj_vy);
    bool is_asso = false;
    for (size_t j = 0; j < fused_objects->radar_object_set.size(); ++j) {
      const calmcar::radar::RadarObjectInfo& fused_obj = fused_objects->radar_object_set[j];
      delta_distance_ = GetRadarObjDis2D(obj, fused_obj);
      // decide is replace or not
      double dist_gate = (obj_speed < lowspeed_threshold_) ? lowspeed_distance_threshold_
                                                           : highspeed_distance_threshold_;
      if (delta_distance_ >= dist_gate) {
        continue;
      }
      // judge velocity
      delta_speed_ = GetRadarObjSpeed2D(obj, fused_obj);
      bool is_replace = false;
      bool is_low_speed =
          (obj_speed < lowspeed_threshold_ && delta_distance_ < lowspeed_distance_threshold_) &&
          (delta_speed_ < lowspeed_speed_threshold_);
      bool is_high_speed = (obj_speed >= lowspeed_threshold_) &&
                           (delta_distance_ < highspeed_distance_threshold_) &&
                           (delta_speed_ < highspeed_speed_threshold_);
      bool is_distance_normal = delta_distance_ < match_min_distance_thresh_;
      if (is_low_speed || is_high_speed || is_distance_normal) {
        is_asso = true;
        // 非主雷达：如果 fused_obj 属于主雷达 id 段，则不替换
        if (!is_main_sensor) {
          size_t down_id_value = 0;
          size_t up_id_value = 1 * single_radar_max_id_;
          size_t id = fused_obj.id;
          if ((id >= down_id_value) && (id < up_id_value)) {
            is_replace = false;
            break;
          }
        }
        // exist_prob 更高者优先；相等时用 rcs
        // obj_probexist > fus_probexist + eps → is_replace = true
        // fus_probexist > obj_probexist + eps → is_replace = false
        double fus_probexist = fused_obj.exist_prob;
        double obj_probexist = obj.exist_prob;
        double delta_probexist = fus_probexist - obj_probexist;  // 被减对象很重要
        if (delta_probexist > 0.00001) {
          is_replace = false;
        } else if (delta_probexist > -0.00001) {
          double fus_rcs = fused_obj.rcs;
          double obj_rcs = obj.rcs;
          if (fus_rcs > obj_rcs) {
            is_replace = false;
          } else {
            is_replace = true;
          }
        } else {
          is_replace = true;
        }
      }
      // ================================================
      // 融合决策：替换 or 保持
      // 只有在满足门控条件(is_low_speed/is_high_speed/is_distance_normal)时才进入此处
      // 之后按 exist_prob 优先 + RCS 作为 tiebreaker 决定是否替换
      // ================================================
      if (is_replace) {
        // 新目标更优：替换已融合目标
        fused_objects->radar_object_set[j] = obj;
        break;  // 融合成功，退出 j 循环，不再尝试匹配其他已融合目标（防止”一对多”）
      }
      // else: 当前 fused_obj 更优，继续保持 is_asso=true 但不替换
      // 由于 is_asso 已为 true，外层循环会跳过 addObject()，因此需要继续尝试其他 fused_obj
      // 注意：此情况不能 break，否则会导致本应融合的目标被误丢弃
    }
    // j 循环结束：要么找到更优目标并 break，要么遍历完所有 fused_obj 均未找到更优

    // ================================================
    // 目标分发：新增目标 or 丢弃
    // ================================================
    if (false == is_asso) {
      // 未关联到任何已融合目标，作为新目标加入结果集
      if (false == is_main_sensor) {
        // 非主雷达只保留车辆坐标系下 x<0（后方/侧方）的目标，x>0（前方）目标丢弃
        if (obj.dis_x > 0) {
          continue;
        }
      }
      fused_objects->addObject(obj);
    }
  }
}

double RadarFusion::GetRadarObjDis2D(const calmcar::radar::RadarObjectInfo radar_object1,
                                     const calmcar::radar::RadarObjectInfo radar_object2) {
  double dis_result = DBL_MAX;
  Eigen::Vector2d dis_vector(abs(radar_object1.dis_x - radar_object2.dis_x),
                             abs(radar_object1.dis_y - radar_object2.dis_y));
  dis_result = dis_vector.norm();
  return dis_result;
}

double RadarFusion::GetRadarObjSpeed2D(const calmcar::radar::RadarObjectInfo radar_object1,
                                       const calmcar::radar::RadarObjectInfo radar_object2) {
  double speed_result = DBL_MAX;
  Eigen::Vector2d speed_vector(abs(radar_object1.rel_vel_x - radar_object2.rel_vel_x),
                               abs(radar_object1.rel_vel_y - radar_object2.rel_vel_y));
  speed_result = speed_vector.norm();
  return speed_result;
}

int RadarFusion::GetTimeOfDay(struct timeval* tv, void* /*tzv*/) {
  struct timespec ts;
  // CLOCK_MONOTONIC：Linux下单调时钟，不受系统时间修改影响
  clock_gettime(CLOCK_MONOTONIC, &ts);
  tv->tv_sec = ts.tv_sec;
  // 优化：用整数1000替代浮点1e3，避免浮点运算
  tv->tv_usec = ts.tv_nsec / 1000;  // 纳秒转微秒
  return 0;
}

uint64_t RadarFusion::PlatformGetMs() {
  timeval tv;
  GetTimeOfDay(&tv, nullptr);  // C++推荐用nullptr替代NULL
  uint64_t return_val = 0;
  // 优化：整数运算更高效，且避免浮点精度问题
  return_val = static_cast<uint64_t>(tv.tv_sec) * 1000 + (tv.tv_usec / 1000);
  return return_val;
}
}  // namespace radar
}  // namespace calmcar