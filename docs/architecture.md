# System Architecture Documentation

## Overview

本系统参考 EGO-PLANNER 的设计理念，构建了一个基于 DeepStream 7.1 的多传感器融合动态目标识别系统。

## 系统组件

### 1. 相机模块 (Camera Module)

**功能**: 处理4路RTSP视频流
- Camera 0: rtsp://192.168.1.64:554/stream1
- Camera 1: rtsp://192.168.1.90:554/stream1
- Camera 2: rtsp://192.168.1.210:554/stream1
- Camera 3: rtsp://192.168.1.69:554/stream1

**技术栈**:
- GStreamer uridecodebin 解码
- NVDEC GPU硬件解码
- CUDA内存零拷贝

### 2. 激光雷达模块 (LiDAR Module)

**设备**: RoboSense RS-LiDAR-M1P
- 128线激光雷达
- 水平视场角：120°
- 测距范围：0.5-150米
- 点云频率：10Hz

**处理流程**:
1. 点云采集
2. 距离滤波
3. 地面分割
4. 离群点去除
5. 体素下采样

### 3. 检测模块 (Detection Module)

**模型**: YOLOv8n TensorRT Engine
- 输入尺寸：640x640
- 检测类别：80类COCO
- 推理框架：TensorRT FP16
- batch size：4

### 4. 跟踪模块 (Tracking Module)

**算法**: DeepSORT
- ReID模型：OSNet_x0_25
- 卡尔曼滤波预测
- 匈牙利算法匹配
- 轨迹管理（max_age=30, min_hits=3）

### 5. 融合模块 (Fusion Module)

**融合策略**: Early Fusion
- 外参标定：LiDAR到相机的坐标变换
- 内参标定：相机投影矩阵
- 点云投影：3D点投影到2D图像平面
- ROI关联：检测框内的点云关联

## 数据流

```
RTSP Cameras ──┐
               ├──> Stream Muxer ──> YOLO Detector ──> Tracker ──┐
RS-LiDAR-M1P ──> LiDAR Processor ────────────────────────────────┼──> Fusion ──> Output
                                                                  │
               └──────────────────────────────────────────────────┘
```

## 性能优化

### GPU利用率优化
1. 使用NVBUF_CUDA内存类型
2. 零拷贝数据传输
3. 批处理推理（batch_size=4）
4. TensorRT FP16量化

### 延迟优化
1. 异步数据处理
2. 流水线并行
3. 智能帧丢弃策略
4. RTSP缓冲优化

## 配置文件说明

| 文件 | 用途 |
|------|------|
| deepstream_config.txt | DeepStream主配置 |
| yolov8n_config.txt | YOLO模型配置 |
| tracker_config.yaml | DeepSORT跟踪器配置 |
| lidar_config.yaml | 激光雷达参数配置 |
| camera_sources.txt | 相机源配置 |
| labels.txt | COCO类别标签 |

## 部署指南

### 环境要求
- Ubuntu 20.04/22.04
- NVIDIA GPU (支持CUDA)
- DeepStream 7.1
- CUDA 12.x
- TensorRT 10.x

### 编译步骤
```bash
cd /workspace
mkdir build && cd build
cmake ..
make -j$(nproc)
```

### 运行步骤
```bash
./launch/run_pipeline.sh
```

## 故障排除

### 常见问题

1. **RTSP连接失败**
   - 检查网络连接
   - 验证RTSP URL格式
   - 调整缓冲大小

2. **GPU内存不足**
   - 降低batch size
   - 减少输入分辨率
   - 启用FP16模式

3. **跟踪丢失**
   - 调整max_age参数
   - 降低min_confidence阈值
   - 检查ReID模型质量

## 参考资料

- [EGO-PLANNER GitHub](https://github.com/ZJU-FAST-Lab/EGO-Planner)
- [NVIDIA DeepStream SDK](https://developer.nvidia.com/deepstream-sdk)
- [RoboSense RS-LiDAR-M1P](https://www.robosense.ai/)
- [YOLOv8 Documentation](https://docs.ultralytics.com/)
