#!/bin/bash

# Environment Setup Script for DeepStream Dynamic Detection System
# This script prepares the development environment

set -e

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "=========================================="
echo "Setting up DeepStream Development Environment"
echo "=========================================="

# Check if running as root
if [ "$EUID" -ne 0 ]; then 
    echo "Please run as root"
    exit 1
fi

# Install required packages
echo "Installing required packages..."
apt-get update
apt-get install -y \
    cmake \
    build-essential \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-base \
    gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-bad \
    gstreamer1.0-plugins-ugly \
    gstreamer1.0-libav \
    libyaml-cpp-dev \
    libopencv-dev \
    libeigen3-dev \
    libpcl-dev \
    pcl-tools \
    python3-pip \
    git

# Install Python dependencies
pip3 install --upgrade pip
pip3 install \
    numpy \
    opencv-python \
    pyyaml \
    onnx \
    tensorrt \
    pycuda

# Create necessary directories
echo "Creating directories..."
mkdir -p "$WORKSPACE_DIR/build"
mkdir -p "$WORKSPACE_DIR/models"
mkdir -p "$WORKSPACE_DIR/output"

# Download YOLOv8n ONNX model (if not exists)
if [ ! -f "$WORKSPACE_DIR/models/yolov8n.onnx" ]; then
    echo "Downloading YOLOv8n ONNX model..."
    # Note: In production, download from official source
    # wget https://github.com/ultralytics/assets/releases/download/v0.0.0/yolov8n.onnx -O "$WORKSPACE_DIR/models/yolov8n.onnx"
    echo "Please download yolov8n.onnx manually and place it in $WORKSPACE_DIR/models/"
fi

# Convert ONNX to TensorRT engine
echo "Converting ONNX to TensorRT engine..."
if [ -f "$WORKSPACE_DIR/models/yolov8n.onnx" ] && [ ! -f "$WORKSPACE_DIR/models/yolov8n.engine" ]; then
    trtexec --onnx="$WORKSPACE_DIR/models/yolov8n.onnx" \
            --saveEngine="$WORKSPACE_DIR/models/yolov8n.engine" \
            --fp16 \
            --minShapes=images:1x3x640x640 \
            --optShapes=images:4x3x640x640 \
            --maxShapes=images:8x3x640x640
fi

# Set environment variables
echo "Setting environment variables..."
cat >> ~/.bashrc << 'ENVEOF'

# DeepStream Environment
export DEEPSTREAM_ROOT=/opt/nvidia/deepstream/deepstream-7.1
export LD_LIBRARY_PATH=$DEEPSTREAM_ROOT/lib:$LD_LIBRARY_PATH
export PATH=$DEEPSTREAM_ROOT/bin:$PATH

# CUDA Environment
export CUDA_HOME=/usr/local/cuda
export LD_LIBRARY_PATH=$CUDA_HOME/lib64:$LD_LIBRARY_PATH
export PATH=$CUDA_HOME/bin:$PATH

# Workspace
export WORKSPACE_DIR=/workspace
ENVEOF

source ~/.bashrc

echo ""
echo "=========================================="
echo "Setup Complete!"
echo "=========================================="
echo ""
echo "Next steps:"
echo "1. Download YOLOv8n ONNX model to $WORKSPACE_DIR/models/"
echo "2. Convert to TensorRT: trtexec --onnx=models/yolov8n.onnx --saveEngine=models/yolov8n.engine --fp16"
echo "3. Run pipeline: ./launch/run_pipeline.sh"
echo ""
