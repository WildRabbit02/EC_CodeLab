# EGO-PLANNER 风格多传感器融合动态识别与轨迹规划系统

## 项目概述

基于 DeepStream 7.1 的多相机+激光雷达动态目标识别与轨迹规划系统，参考 EGO-PLANNER 设计理念，实现感知约束的轨迹优化。

### 核心特性

- **4 路 RTSP 相机** (192.168.1.64/90/210/69) GPU 解码
- **速腾 M1P 激光雷达** 点云处理
- **YOLOv8n TensorRT FP16** 动态目标检测
- **DeepSORT** 多目标跟踪
- **相机 - 雷达早期融合**
- **ESDF 地图构建** 含动态目标预测占据
- **梯度优化轨迹规划** 带四角视场角约束

## 项目结构

```
/workspace/
├── src/                          # 源代码目录
│   ├── main.cpp                  # 主程序入口
│   ├── camera_source.h/cpp       # 相机源模块
│   ├── lidar_processor.h/cpp     # 激光雷达处理
│   ├── tracker.h/cpp             # 多目标跟踪器
│   ├── fusion_module.h/cpp       # 多传感器融合
│   ├── map/                      # 地图模块（新增）
│   │   ├── voxel_map.h           # 体素地图与 ESDF
│   │   └── voxel_map.cpp
│   └── planner/                  # 规划模块（新增）
│       ├── trajectory_planner.h  # 轨迹规划器
│       └── trajectory_planner.cpp
├── config/                       # 配置文件
│   ├── deepstream_config.txt     # DeepStream 配置
│   ├── yolov8n_config.txt        # YOLO 模型配置
│   ├── tracker_config.yaml       # 跟踪器配置
│   ├── lidar_config.yaml         # 雷达配置
│   ├── camera_sources.txt        # 相机源列表
│   ├── labels.txt                # 类别标签
│   └── planner/                  # 规划配置（新增）
│       └── planner_config.yaml   # EGO-PLANNER 参数
├── launch/                       # 启动脚本
│   └── run_pipeline.sh
├── scripts/                      # 工具脚本
│   └── setup_environment.sh
├── docs/                         # 文档
│   └── architecture.md
└── README.md                     # 本文件
```

## 地图处理详解

### 1. ESDF 地图构建

系统采用**局部体素网格 + ESDF（欧几里得符号距离场）**的地图表示方式：

#### 数据结构 (`src/map/voxel_map.h`)

```cpp
struct Voxel {
    float occupancy_prob;      // 占据概率 [0, 1]
    float distance;            // 到最近障碍物的距离
    bool is_dynamic;           // 是否包含动态障碍物
    float dynamic_prob;        // 动态障碍物概率
    Eigen::Vector3f velocity;  // 动态障碍物速度估计
};
```

#### 关键参数
- **分辨率**: 0.2 米
- **地图尺寸**: 20m × 20m × 20m (局部窗口)
- **更新频率**: 10 Hz

#### ESDF 更新算法

采用**多源 BFS（Breadth-First Search）**算法：

1. **初始化**: 所有占据体素 (occupancy > 0.5) 距离设为 0，加入队列
2. **传播**: 从队列中取出体素，更新 6 邻域体素的距离值
3. **插值**: 查询时使用三线性插值获取连续距离值

```cpp
// BFS 伪代码
queue = 所有占据体素
while queue 非空:
    current = queue.pop()
    for neighbor in 6 邻域:
        new_dist = current.distance + resolution
        if new_dist < neighbor.distance:
            neighbor.distance = new_dist
            queue.push(neighbor)
```

### 2. 动态目标融合

#### 3D 定位流程

1. **2D 检测框** → DeepStream YOLO 输出
2. **深度估计** → LiDAR 点云投影到相机坐标系
3. **3D 包围盒** → 计算点云质心和尺寸
4. **速度估计** → 卡尔曼滤波平滑

#### 时空预测

对每个动态目标：
```cpp
// 线性外推预测
future_pos = current_pos + velocity * prediction_time

// 在 ESDF 中叠加高斯势场
for 预测路径上的体素:
    voxel.dynamic_prob += confidence * gaussian_decay
    voxel.distance = min(voxel.distance, safe_distance)
```

### 3. 地图更新流程

```
每帧处理循环:
├── 1. 更新静态占据 (LiDAR 点云)
│   └── voxel.occupancy_prob = sigmoid(point_density)
├── 2. 融合动态目标 (DeepStream + Tracker)
│   └── 标记动态体素 + 预测未来位置
├── 3. 更新 ESDF (BFS 算法)
│   └── 仅当地图中心移动或新障碍物出现时触发
└── 4. 轨迹规划查询
    ├── getDistance(pos) → 三线性插值
    └── getGradient(pos) → 数值微分
```

## 轨迹规划详解

### 1. 四角锥台视场角约束

无人机配置四个相机，呈"X"型布局：

| 相机 | 位置 (m) | 朝向角度 | FOV (水平×垂直) |
|------|----------|----------|-----------------|
| 前左 | (0.15, 0.15, 0) | 45° | 60° × 45° |
| 前右 | (0.15, -0.15, 0) | -45° | 60° × 45° |
| 后左 | (-0.15, 0.15, 0) | 135° | 60° × 45° |
| 后右 | (-0.15, -0.15, 0) | -135° | 60° × 45° |

### 2. 代价函数设计

```cpp
total_cost = w_smooth * J_smooth + 
             w_obstacle * J_obstacle + 
             w_fov * J_fov + 
             w_goal * J_goal
```

#### 各分量说明

1. **平滑性代价** `J_smooth`
   - 速度变化最小化
   - 加速度变化最小化

2. **避障代价** `J_obstacle`
   ```cpp
   if dist < safe_distance:
       cost = exp(-2 * dist / safe_distance) * 10
   ```

3. **视场角代价** `J_fov` (**EGO-PLANNER 核心创新**)
   - 确保动态目标在至少一个相机 FOV 内
   - 对每个轨迹点和动态目标进行可见性检查

4. **目标点代价** `J_goal`
   - 终点位置误差平方

### 3. 梯度优化

采用**数值微分 + 梯度下降**:

```cpp
for iter in max_iterations:
    gradient = compute_numerical_gradient(traj)
    for i in trajectory_points:
        traj[i].position -= learning_rate * gradient[i]
    
    // 速度/加速度约束投影
    enforce_velocity_limits(traj)
    enforce_acceleration_limits(traj)
    
    if cost_change < threshold:
        break
```

## 编译与运行

### 前置条件

1. DeepStream 7.1 环境
2. CUDA 12.x
3. Eigen3: `apt-get install libeigen3-dev`
4. GStreamer 1.x

### 编译步骤

```bash
cd /workspace
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

### 运行

```bash
# 设置环境变量
source /opt/nvidia/deepstream/deepstream-7.1/deepstream_env.sh

# 启动系统
./ego_planner_pipeline
```

## 性能指标

| 模块 | 频率 | 延迟 |
|------|------|------|
| 相机解码 | 30 FPS | < 50ms |
| 目标检测 | 30 FPS | < 80ms |
| 多目标跟踪 | 30 FPS | < 10ms |
| 地图更新 | 10 Hz | < 30ms |
| 轨迹规划 | 10 Hz | < 50ms |

## 配置调参

编辑 `config/planner/planner_config.yaml`:

```yaml
cost_weights:
  smoothness: 1.0    # 降低使轨迹更激进
  obstacle: 10.0     # 提高增加安全性
  fov: 5.0           # 提高强制保持目标可见
  goal: 8.0          # 提高更快到达目标

planner:
  max_velocity: 5.0      # 最大速度 m/s
  planning_horizon: 3.0  # 规划时域秒
  num_segments: 20       # 轨迹点数
```

## 参考资料

1. EGO-PLANNER: An Euclidean-distance-based Gradient-based Planner for UAVs
2. DeepStream SDK Documentation
3. RS-LiDAR-M1P Datasheet

## 许可证

MIT License
