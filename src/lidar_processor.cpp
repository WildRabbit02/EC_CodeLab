/**
 * @file lidar_processor.cpp
 * @brief RS-LiDAR-M1P Point Cloud Processor Implementation
 */

#include "lidar_processor.h"
#include <iostream>
#include <fstream>
#include <yaml-cpp/yaml.h>

LidarProcessor::LidarProcessor() : initialized_(false) {
    config_.min_range = 0.5f;
    config_.max_range = 150.0f;
    config_.vertical_channels = 128;
    config_.ground_removal = true;
    config_.outlier_removal = true;
    config_.voxel_leaf_size = 0.1f;
}

LidarProcessor::~LidarProcessor() {
    processed_points_.clear();
}

bool LidarProcessor::initialize(const std::string& config_path) {
    try {
        YAML::Node config = YAML::LoadFile(config_path);
        
        if (config["lidar"]) {
            auto lidar_config = config["lidar"];
            
            if (lidar_config["scanning"]) {
                auto scanning = lidar_config["scanning"];
                config_.min_range = scanning["min_range"].as<float>();
                config_.max_range = scanning["max_range"].as<float>();
                config_.vertical_channels = scanning["vertical_channels"].as<int>();
            }
            
            if (lidar_config["processing"]) {
                auto processing = lidar_config["processing"];
                config_.ground_removal = processing["ground_removal"].as<bool>();
                config_.outlier_removal = processing["outlier_removal"].as<bool>();
                
                if (processing["voxel_filter"]) {
                    config_.voxel_leaf_size = processing["voxel_filter"]["leaf_size"].as<float>();
                }
            }
        }
        
        initialized_ = true;
        std::cout << "LiDAR processor initialized successfully" << std::endl;
        return true;
    } catch (const std::exception& e) {
        std::cerr << "Failed to initialize LiDAR processor: " << e.what() << std::endl;
        return false;
    }
}

void LidarProcessor::processPointCloud(const std::vector<float>& points) {
    if (!initialized_) {
        std::cerr << "LiDAR processor not initialized" << std::endl;
        return;
    }
    
    processed_points_.clear();
    
    // Filter points by range
    for (size_t i = 0; i < points.size(); i += 3) {
        float x = points[i];
        float y = points[i + 1];
        float z = points[i + 2];
        
        float distance = std::sqrt(x * x + y * y + z * z);
        
        if (distance >= config_.min_range && distance <= config_.max_range) {
            processed_points_.push_back(x);
            processed_points_.push_back(y);
            processed_points_.push_back(z);
        }
    }
    
    // TODO: Implement ground removal and outlier removal
    // TODO: Implement voxel grid filtering
}

std::vector<float> LidarProcessor::getProcessedPoints() const {
    return processed_points_;
}
