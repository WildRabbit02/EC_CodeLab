/**
 * @file fusion_module.h
 * @brief Camera-LiDAR Fusion Module Header
 */

#ifndef FUSION_MODULE_H
#define FUSION_MODULE_H

#include <vector>
#include <memory>
#include "tracker.h"

struct FusedObject {
    int track_id;
    float x, y, z;      // 3D position
    float w, h, l;      // dimensions
    float velocity_x, velocity_y, velocity_z;
    int class_id;
    std::string class_name;
    float confidence;
    int camera_source_id;
};

class FusionModule {
public:
    FusionModule();
    ~FusionModule();
    
    bool initialize();
    std::vector<FusedObject> fuse(
        const std::vector<Track>& camera_tracks,
        const std::vector<float>& lidar_points);
    
private:
    bool calibrated_;
    
    // Extrinsic parameters (LiDAR to Camera)
    float rotation_matrix_[3][3];
    float translation_vector_[3];
    
    // Intrinsic parameters (Camera)
    float camera_matrix_[3][3];
    float distortion_coeffs_[5];
    
    bool projectLiDARToCamera(
        float x, float y, float z,
        float& u, float& v,
        int camera_id);
        
    bool associateCameraLiDAR(
        const std::vector<Track>& camera_tracks,
        const std::vector<float>& lidar_points,
        std::vector<std::pair<int, int>>& associations);
};

#endif // FUSION_MODULE_H
