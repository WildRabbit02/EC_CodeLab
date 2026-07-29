# Dynamic Object Detection and Tracking System

## Project Overview
本项目参考 EGO-PLANNER 的设计理念，构建一个多传感器融合的动态目标识别系统。系统包含：
- **4个RTSP相机**：192.168.1.64, 192.168.1.90, 192.168.1.210, 192.168.1.69
- **1个速腾M1P激光雷达**：RS-LiDAR-M1P
- **DeepStream 7.1**：基于GStreamer的GPU加速视频分析框架
- **动态目标检测与跟踪**：实时识别和跟踪动态物体

## 系统架构

```
┌─────────────────────────────────────────────────────────────┐
│                    DeepStream Pipeline                       │
├─────────────────────────────────────────────────────────────┤
│  RTSP Sources (4x)    │   LiDAR Source    │   Tracker       │
│  ┌─────┐ ┌─────┐      │   ┌──────────┐    │  ┌──────────┐  │
│  │Cam1 │ │Cam2 │      │   │ RS-M1P   │    │  │ DeepSORT │  │
│  └─────┘ └─────┘      │   └──────────┘    │  └──────────┘  │
│  ┌─────┐ ┌─────┐      │        │          │       │        │
│  │Cam3 │ │Cam4 │      │        ▼          │       ▼        │
│  └─────┘ └─────┘      │   Point Cloud     │  Fusion Module │
│       │               │   Processing      │                │
│       ▼               │                   │                │
│  YOLOv8/v10 Detector  │◄──────────────────┘                │
│       │               │                                     │
│       ▼               │                                     │
│  TensorRT Engine      │                                     │
└─────────────────────────────────────────────────────────────┘
```

## 目录结构

```
/workspace
├── config/                 # 配置文件
│   ├── deepstream_config.txt
│   ├── camera_sources.txt
│   ├── lidar_config.yaml
│   └── tracker_config.yaml
├── src/                    # 源代码
│   ├── main.cpp
│   ├── camera_source.cpp
│   ├── lidar_processor.cpp
│   ├── tracker.cpp
│   └── fusion_module.cpp
├── launch/                 # 启动脚本
│   ├── run_pipeline.sh
│   └── docker-compose.yaml
├── scripts/                # 辅助脚本
│   ├── setup_environment.sh
│   └── calibrate_cameras.py
├── models/                 # 模型文件
│   └── yolov8n.onnx
├── docs/                   # 文档
│   └── architecture.md
└── README.md
```

## 硬件要求

- NVIDIA GPU (支持CUDA)
- 4个网络摄像头（RTSP流）
- 速腾M1P激光雷达
- 至少16GB RAM
- Ubuntu 20.04/22.04

## 软件依赖

- DeepStream 7.1
- CUDA 12.x
- TensorRT 10.x
- GStreamer 1.20+
- OpenCV 4.x
- PCL (Point Cloud Library)

## 快速开始

### 1. 环境配置

```bash
cd /workspace
chmod +x scripts/setup_environment.sh
./scripts/setup_environment.sh
```

### 2. 配置相机和雷达

编辑 `config/camera_sources.txt` 和 `config/lidar_config.yaml`

### 3. 启动系统

```bash
./launch/run_pipeline.sh
```

## 核心功能

1. **多相机同步采集**：同时处理4路RTSP视频流
2. **激光雷达点云处理**：解析速融M1P点云数据
3. **动态目标检测**：使用YOLO系列模型进行实时检测
4. **多目标跟踪**：DeepSORT算法跟踪动态物体
5. **传感器融合**：相机和雷达数据融合提高检测精度

## 性能指标

- 帧率：≥30 FPS (4路1080p视频流)
- 检测延迟：<100ms
- 跟踪精度：>90% IoU
- GPU利用率：优化至80%+

## 参考资料

- [EGO-PLANNER](https://github.com/ZJU-FAST-Lab/EGO-Planner)
- [NVIDIA DeepStream](https://developer.nvidia.com/deepstream-sdk)
- [RS-LiDAR-M1P Documentation](https://www.robosense.ai/)

## License

MIT License
