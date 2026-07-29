#!/bin/bash

# DeepStream 7.1 Multi-Camera Dynamic Object Detection Pipeline
# Reference: EGO-PLANNER Design Philosophy

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(dirname "$SCRIPT_DIR")"
CONFIG_DIR="$WORKSPACE_DIR/config"
MODEL_DIR="$WORKSPACE_DIR/models"
SRC_DIR="$WORKSPACE_DIR/src"

echo "=========================================="
echo "DeepStream Multi-Camera Detection System"
echo "=========================================="
echo ""

# Check if DeepStream is installed
if [ ! -d "/opt/nvidia/deepstream" ]; then
    echo "Error: DeepStream not found at /opt/nvidia/deepstream"
    echo "Please install DeepStream 7.1 first"
    exit 1
fi

# Source DeepStream environment
source /opt/nvidia/deepstream/deepstream-7.1/deepstream_env.sh 2>/dev/null || \
source /opt/nvidia/deepstream/deepstream/deepstream_env.sh 2>/dev/null || {
    echo "Warning: Could not source deepstream_env.sh"
}

# Check configuration files
echo "Checking configuration files..."
for config in deepstream_config.txt yolov8n_config.txt tracker_config.yaml lidar_config.yaml camera_sources.txt labels.txt; do
    if [ ! -f "$CONFIG_DIR/$config" ]; then
        echo "Error: Configuration file $config not found"
        exit 1
    fi
done
echo "All configuration files found"
echo ""

# Check model files
echo "Checking model files..."
if [ ! -f "$MODEL_DIR/yolov8n.engine" ]; then
    echo "Warning: TensorRT engine not found. Please convert YOLOv8 ONNX model to TensorRT engine."
    echo "You can use the following command:"
    echo "  trtexec --onnx=$MODEL_DIR/yolov8n.onnx --saveEngine=$MODEL_DIR/yolov8n.engine --fp16"
    echo ""
fi

# Set NVIDIA GPU
export CUDA_VISIBLE_DEVICES=0

# Run DeepStream pipeline
echo "Starting DeepStream pipeline..."
echo "Camera sources:"
echo "  - Camera 0: rtsp://192.168.1.64:554/stream1"
echo "  - Camera 1: rtsp://192.168.1.90:554/stream1"
echo "  - Camera 2: rtsp://192.168.1.210:554/stream1"
echo "  - Camera 3: rtsp://192.168.1.69:554/stream1"
echo ""
echo "LiDAR: RS-LiDAR-M1P"
echo ""

# Build if needed
if [ -f "$SRC_DIR/CMakeLists.txt" ]; then
    BUILD_DIR="$WORKSPACE_DIR/build"
    mkdir -p "$BUILD_DIR"
    cd "$BUILD_DIR"
    cmake ..
    make -j$(nproc)
    cd "$WORKSPACE_DIR"
fi

# Run the application
if [ -f "$WORKSPACE_DIR/build/deepstream_app" ]; then
    exec "$WORKSPACE_DIR/build/deepstream_app" "$CONFIG_DIR/deepstream_config.txt"
else
    # Fallback to deepstream-app
    exec deepstream-app -c "$CONFIG_DIR/deepstream_config.txt"
fi
