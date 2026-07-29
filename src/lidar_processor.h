/**
 * @file lidar_processor.h
 * @brief RS-LiDAR-M1P Point Cloud Processor Header
 */

#ifndef LIDAR_PROCESSOR_H
#define LIDAR_PROCESSOR_H

#include <string>
#include <vector>
#include <memory>

class LidarProcessor {
public:
    LidarProcessor();
    ~LidarProcessor();
    
    bool initialize(const std::string& config_path);
    void processPointCloud(const std::vector<float>& points);
    std::vector<float> getProcessedPoints() const;
    
private:
    struct Config {
        float min_range;
        float max_range;
        int vertical_channels;
        bool ground_removal;
        bool outlier_removal;
        float voxel_leaf_size;
    };
    
    Config config_;
    std::vector<float> processed_points_;
    bool initialized_;
};

#endif // LIDAR_PROCESSOR_H
