# RadarFusion 技术说明文档

| 版本 | 日期 | 作者 | 变更记录 |
|------|------|------|----------|
| 1.0.0 | 2026-04-21 | Claude | 初始版本 |

---

## 1. 概述

### 1.1 模块定位

`RadarFusion` 是 Calmcar 感知系统中的雷达目标融合模块，负责将前向雷达（LRR）和左/右后向雷达（SRR）的原始目标进行融合，输出稳定的全局障碍物列表。

### 1.2 设计特点：无状态融合

本模块采用**无状态（Stateless）简单融合方案**：

- **无 Global Tracks**：每一帧 `Proc` 调用时，融合结果均从零开始构建，不依赖上一帧结果
- **无 Track 预测/老化**：不需要复杂的预测（Prediction）和老化（Pruning）逻辑
- **时间同步宽松**：3路雷达采样时刻差异在 50ms 以内时，空间去重门限（如 2.0m）足以覆盖位移偏差
- **优先级融合**：通过 `is_main_sensor` 标志定义主/从雷达优先级，解决多雷达视角重叠导致的"目标翻倍"问题

这种方案适合算力受限场景，逻辑简单，不易出现"丢目标"或"ID跳变"问题。

### 1.3 输入输出

| 类型 | 名称 | 描述 |
|------|------|------|
| **输入** | `RadarFusionInput` | 包含前向 LRR 目标、后左 SRR 目标、后右 SRR 目标、本车位姿（GlobalPose）、车速、IMU、感知命令等 |
| **输出** | `RadarFusionOutput` | 包含融合后的目标集（`fused_objects`）及工作状态（`work_status`） |

---

## 2. 系统架构

```
外部输入（RadarFusionInput）
       │
       ▼
RadarFusionComponent::Proc()
       │
       ├── 数据接收线程（SubRunRadar）──► OnceProcess()
       │                                       │
       │                                  msg2Radar()
       │                                       │
       │                                  RadarFusion::Process()
       │                                       │
       │                            ┌──────────┴──────────┐
       │                            │                     │
       │                     FuseRadar()            FuseRadar()
       │                   (is_main=true)        (is_main=false)
       │                     前雷达优先              后雷达融合
       │                            │                     │
       │                            └──────────┬──────────┘
       │                                     │
       │                              radar2Msg()
       │                                       │
       ▼                                       ▼
外部输出（RadarFusionOutput）◄────── Proc() 返回
```

---

## 3. 核心接口（不得修改签名）

### 3.1 RadarFusionComponent 组件接口

```cpp
// 初始化接口 - 组件级别的初始化
// @param config_path YAML配置文件路径
// @return true=成功 false=失败
bool Init(const std::string& config_path);

// 处理接口 - 外部数据驱动时调用（100ms周期）
// @param input 外部输入的原始雷达数据及车辆状态
// @param output 融合后的输出结果
// @return true=成功 false=失败
bool Proc(const RadarFusionInput& input, RadarFusionOutput* output);
```

### 3.2 RadarFusion 核心算法接口

```cpp
// 融合处理入口
// @param sensor_frames 各雷达传感器当前的帧数据（key: "front" | "rear_left" | "rear_right"）
// @param objects 输出：融合后的目标集
// @return true=成功 false=失败
bool Process(std::map<std::string, std::shared_ptr<SensorFrameMessage const>> sensor_frames,
             calmcar::radar::RadarObjects* objects);
```

---

## 4. 数据流与关键流程

### 4.1 数据接收与处理流程

1. **数据到达**：`Proc()` 将输入数据存入 `real_input_`，设置 `has_input_ = true`
2. **后台线程**：`SubRunRadar()` 以 100ms 为周期，检查 `has_input_`
3. **数据转换**：`msg2Radar()` 将输入从总线格式转换为内部 `RadarObjects` 格式
4. **GlobalPose 维护**：将本车历史位姿（最多100帧）存入 `global_pose_buffer_`
5. **传感器帧构建**：将三个雷达的数据分别封装为 `SensorFrameMessage`
6. **融合处理**：`RadarFusion::Process()` 执行融合算法
7. **结果输出**：`radar2Msg()` 将融合结果拷贝到输出结构

### 4.2 融合算法（FuseRadar）核心逻辑

**原则**：主雷达（第一个到达的传感器帧）直接作为初始融合结果；从雷达在此基础上进行匹配、替换或新增。

```
输入：当前雷达目标 A[0..n-1]，已融合目标集 F[0..m-1]
输出：更新后的融合目标集 F'

for each obj in A:
    is_asso = false
    for each fused_obj in F:
        计算距离 d(obj, fused_obj)
        距离门控过滤：d >= dist_gate ? continue

        计算速度差 dv(obj, fused_obj)

        // 三种门控条件（满足任一即关联）
        - 低速门控: speed < lowspeed_threshold && d < lowspeed_distance_threshold && dv < lowspeed_speed_threshold
        - 高速门控: speed >= lowspeed_threshold && d < highspeed_distance_threshold && dv < highspeed_speed_threshold
        - 正常距离门控: d < match_min_distance_thresh

        if 任一条件满足:
            is_asso = true

            // 非主雷达不能替换主雷达ID段的目标（ID ∈ [0, single_radar_max_id)）
            if !is_main_sensor && fused_obj.id in [0, single_radar_max_id):
                break  // 保持fused_obj，不替换

            // 优先级：exist_prob 高者优先；相同则 RCS 高者优先
            if obj.exist_prob > fused_obj.exist_prob + eps:
                F[j] = obj; break  // 替换
            else if abs(obj.exist_prob - fused_obj.exist_prob) <= eps:
                if obj.rcs > fused_obj.rcs:
                    F[j] = obj; break  // 替换
                else:
                    break  // 保持fused_obj

    if !is_asso:
        // 未匹配到任何已融合目标，作为新目标加入
        if !is_main_sensor && obj.dis_x > 0:
            continue  // 非主雷达只保留 x<0（后方/侧方）目标
        F.addObject(obj)
```

### 4.3 坐标系转换

模块支持车辆坐标系与全局坐标系之间的互相转换：

- **local2global**：将车辆坐标系下的 (point_x, point_y) 转换到以 car_pose 为原点的全局坐标
- **global2local**：将全局坐标 (point_x, point_y) 转换到车辆坐标系

转换公式（极坐标方式）：

```
ρ = sqrt(x² + y²)
θ = acos(x / ρ)（y<0时取负）
global_x = ρ * cos(θ - heading) + car_pose.x
global_y = ρ * sin(θ - heading) + car_pose.y
```

---

## 5. 融合门控参数说明

所有参数通过 `config/radar_fusion_config.yaml` 配置。

### 5.1 速度阈值

| 参数名 | 默认值 | 单位 | 说明 |
|--------|--------|------|------|
| `lowspeed_threshold` | 5.0 | km/h | 低速判定阈值，低于此值视为低速目标 |
| `lowspeed_distance_threshold` | 3.0 | m | 低速目标距离门控 |
| `highspeed_distance_threshold` | 8.0 | m | 高速目标距离门控 |
| `lowspeed_speed_threshold` | 1.0 | m/s | 低速目标速度差异门控 |
| `highspeed_speed_threshold` | 2.0 | m/s | 高速目标速度差异门控 |

### 5.2 尺寸阈值（预留，当前融合逻辑未使用）

| 参数名 | 默认值 | 单位 | 说明 |
|--------|--------|------|------|
| `size_lowspeed_threshold` | 0.5 | m | 低速尺寸门控基础阈值 |
| `lowspeed_size_length_threshold` | 5.0 | m | 低速目标长度上限 |
| `lowspeed_size_wideth_threshold` | 2.0 | m | 低速目标宽度上限 |
| `lowspeed_size_height_threshold` | 3.0 | m | 低速目标高度上限 |
| `highspeed_size_length_threshold` | 6.0 | m | 高速目标长度上限 |
| `highspeed_size_wideth_threshold` | 2.5 | m | 高速目标宽度上限 |
| `highspeed_size_height_threshold` | 4.0 | m | 高速目标高度上限 |

### 5.3 匹配阈值

| 参数名 | 默认值 | 单位 | 说明 |
|--------|--------|------|------|
| `min_distance` | 0.5 | m | 最小融合距离（直接融合不控速） |
| `delta_distance` | 10.0 | m | 融合距离基础阈值 |
| `delta_speed` | 5.0 | m/s | 融合速度基础阈值 |
| `single_radar_max_id` | 64 | - | 主雷达 ID 范围 [0, 64)，用于保护主雷达目标不被从雷达替换 |
| `match_min_distance_thresh` | 1.5 | m | 正常距离门控阈值，低于此值直接融合 |

---

## 6. 类与数据结构

### 6.1 RadarObjectInfo（单目标）

| 字段 | 类型 | 说明 |
|------|------|------|
| `id` | uint8_t | 目标 ID |
| `type` | uint8_t | 目标类型 |
| `width/length/height` | float | 目标尺寸（m） |
| `rcs` | float | 雷达散射截面（dBsm） |
| `rel_vel_x/rel_vel_y` | float | 相对速度（m/s） |
| `abs_vel_x/abs_vel_y` | float | 绝对速度（m/s） |
| `abs_vel_x_var/abs_vel_y_var` | float | 绝对速度方差 |
| `abs_accel_x/abs_accel_y` | float | 绝对加速度（m/s²） |
| `dis_x/dis_y` | float | 车辆坐标系下的位置（m） |
| `global_dis_x/global_dis_y` | float | 全局坐标系下的位置（m） |
| `exist_prob` | uint8_t | 存在概率 [0, 255] |
| `obj_confidence` | uint8_t | 目标置信度 |
| `dyn_prob` | uint8_t | 动态概率 |
| `target_source` | uint8_t | 目标来源：0=未知 1=前 2=左后 3=右后 4=左前 5=右前 6=融合 |
| `obstacle_prob` | float | 障碍物概率 |
| `obj_valid` | uint8_t | 有效标志 |

### 6.2 RadarObjects（目标集）

| 字段 | 类型 | 说明 |
|------|------|------|
| `time_stamp` | uint64_t | 时间戳（ms） |
| `radar_object_set` | vector<RadarObjectInfo> | 目标列表（最大64个） |

### 6.3 GlobalPoseEstimation（本车位姿）

| 字段 | 类型 | 说明 |
|------|------|------|
| `x/y/z` | double | 全局位置（m） |
| `heading/pitch/roll` | double | 欧拉角（rad） |
| `time_stamp` | uint64_t | 时间戳（ms） |
| `time_stamp_can` | uint64_t | CAN 时间戳（ms） |

---

## 7. 线程模型

```
┌──────────────────────────────────────────────────────┐
│                  主线程（调用 Proc）                   │
│  Proc() 写入 real_input_，设置 has_input_=true        │
│  Proc() 读取 real_output_（如有）                     │
└─────────────────────┬────────────────────────────────┘
                      │ 通过 data_mutex_ 通信
                      ▼
┌──────────────────────────────────────────────────────┐
│            后台线程（SubRunRadar）                     │
│  100ms 周期：                                        │
│    1. 尝试获取 has_input_（加锁）                     │
│    2. 若获得，复制 real_input_ → local_input_        │
│    3. 调用 OnceProcess(local_input, local_output_)   │
│    4. 将结果写入 real_output_，设置 has_output_=true │
└──────────────────────────────────────────────────────┘
```

**线程安全措施**：
- `data_mutex_` 保护 `real_input_` / `real_output_` / `has_input_` / `has_output_`
- `std::atomic<bool> is_running_` 控制后台线程退出
- `std::atomic<uint8_t> counter_` 作为心跳计数

---

## 8. 文件结构

```
radar_fusion/
├── config/
│   └── radar_fusion_config.yaml      # 融合参数配置
├── common/
│   ├── radar_define.h                 # 全局位姿/IMU/命令等结构体（C风格typedef）
│   ├── radar_object.h                 # RadarObjectInfo、RadarObjects 类
│   ├── inner_messages.h               # RadarFusionInput、Output 定义
│   ├── message_buffer.h              # 消息缓冲区模板类（未使用，仅作参考）
│   └── yaml_reader.h/cc              # YAML 文件加载工具
├── radar_fusion_component.h/cc       # 组件封装：Init/Proc、线程、数据转换
├── obstacle_radar_fusion.h/cc        # 融合算法核心：FuseRadar、Process
└── CMakeLists.txt
```

---

## 9. 已知限制与 TODO

| 序号 | 描述 | 优先级 |
|------|------|--------|
| 1 | 主雷达优先处理顺序依赖 map 遍历顺序（未保证"首先处理主雷达"） | 高 |
| 2 | 记录上一帧时间戳，丢弃已处理的数据帧（`OnceProcess` 第139行 TODO） | 中 |
| 3 | `ChangeObjectId(single_radar_max_id_)` 未实现（不同雷达 ID 段未做重映射） | 中 |
| 4 | add yaw / polygon（第84行 TODO） | 中 |
| 5 | optional road map filter（第85行 TODO） | 低 |
| 6 | 尺寸门控阈值（`size_lowspeed_threshold` 等）已配置但融合逻辑未使用 | 中 |
| 7 | `updateFrontRadarObject` 等函数标记为 DEPRECATED，保留但不再使用 | 低 |

---

## 10. 编译与依赖

### 10.1 第三方依赖

| 库 | 版本 | 用途 |
|----|------|------|
| Eigen | 3.4.0 | 向量/矩阵运算（`GetRadarObjDis2D` 等） |
| yaml-cpp | 0.8.0 | YAML 配置文件解析 |

### 10.2 编译方式

```bash
# 假设 RADAR_THIRD_PARTY 已设置
mkdir build && cd build
cmake ..
make
```

### 10.3 C++ 标准

要求 C++14 及以上（使用了 `std::make_shared`、`std::mutex` 等）。

---

## 11. 调用示例

```cpp
#include "radar_fusion_component.h"

RadarFusionComponent fusion;
if (!fusion.Init("/path/to/radar_fusion_config.yaml")) {
    // init failed
    return;
}

// 外部以 100ms 周期调用
while (running) {
    RadarFusionInput input;
    RadarFusionOutput output;
    // ... 填充 input

    if (fusion.Proc(input, &output)) {
        // output.fused_objects 包含融合结果
    }
}
```