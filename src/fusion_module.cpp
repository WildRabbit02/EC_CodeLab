/**
 * @file fusion_module.cpp
 * @brief Camera-LiDAR Fusion Module Implementation
 */

#include "fusion_module.h"
#include <iostream>
#include <cmath>

FusionModule::FusionModule() : calibrated_(false) {
    // Initialize rotation matrix (identity)
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            rotation_matrix_[i][j] = (i == j) ? 1.0f : 0.0f;
        }
    }
    
    // Initialize translation vector (zero)
    for (int i = 0; i < 3; i++) {
        translation_vector_[i] = 0.0f;
    }
    
    // Initialize camera intrinsic matrix (default values)
    camera_matrix_[0][0] = 1920.0f;  // fx
    camera_matrix_[1][1] = 1920.0f;  // fy
    camera_matrix_[0][2] = 960.0f;   // cx
    camera_matrix_[1][2] = 540.0f;   // cy
    camera_matrix_[2][2] = 1.0f;
    
    // Initialize distortion coefficients (zero)
    for (int i = 0; i < 5; i++) {
        distortion_coeffs_[i] = 0.0f;
    }
}

FusionModule::~FusionModule() {}

bool FusionModule::initialize() {
    std::cout << "Fusion module initialized" << std::endl;
    calibrated_ = true;
    return true;
}

bool FusionModule::projectLiDARToCamera(
    float x, float y, float z,
    float& u, float& v,
    int camera_id) {
    
    if (!calibrated_) {
        return false;
    }
    
    // Transform LiDAR point to camera coordinate system
    float x_cam = rotation_matrix_[0][0] * x + rotation_matrix_[0][1] * y + 
                  rotation_matrix_[0][2] * z + translation_vector_[0];
    float y_cam = rotation_matrix_[1][0] * x + rotation_matrix_[1][1] * y + 
                  rotation_matrix_[1][2] * z + translation_vector_[1];
    float z_cam = rotation_matrix_[2][0] * x + rotation_matrix_[2][1] * y + 
                  rotation_matrix_[2][2] * z + translation_vector_[2];
    
    // Check if point is in front of camera
    if (z_cam <= 0) {
        return false;
    }
    
    // Project to image plane
    u = camera_matrix_[0][0] * x_cam / z_cam + camera_matrix_[0][2];
    v = camera_matrix_[1][1] * y_cam / z_cam + camera_matrix_[1][2];
    
    return true;
}

bool FusionModule::associateCameraLiDAR(
    const std::vector<Track>& camera_tracks,
    const std::vector<float>& lidar_points,
    std::vector<std::pair<int, int>>& associations) {
    
    associations.clear();
    
    // For each camera track, find corresponding LiDAR points
    for (size_t i = 0; i < camera_tracks.size(); i++) {
        const auto& track = camera_tracks[i];
        
        // Project LiDAR points to camera image
        for (size_t j = 0; j < lidar_points.size(); j += 3) {
            float x = lidar_points[j];
            float y = lidar_points[j + 1];
            float z = lidar_points[j + 2];
            
            float u, v;
            if (projectLiDARToCamera(x, y, z, u, v, 0)) {
                // Check if projected point falls within bounding box
                float bx = track.detection.x;
                float by = track.detection.y;
                float bw = track.detection.w;
                float bh = track.detection.h;
                
                if (u >= bx && u <= bx + bw && v >= by && v <= by + bh) {
                    associations.push_back(std::make_pair(i, j / 3));
                    break;  // One LiDAR point per track
                }
            }
        }
    }
    
    return !associations.empty();
}

std::vector<FusedObject> FusionModule::fuse(
    const std::vector<Track>& camera_tracks,
    const std::vector<float>& lidar_points) {
    
    std::vector<FusedObject> fused_objects;
    std::vector<std::pair<int, int>> associations;
    
    // Associate camera tracks with LiDAR points
    if (!associateCameraLiDAR(camera_tracks, lidar_points, associations)) {
        // If no association, create objects from camera tracks only
        for (const auto& track : camera_tracks) {
            FusedObject obj;
            obj.track_id = track.track_id;
            obj.x = obj.y = obj.z = 0.0f;  // Unknown depth
            obj.w = track.detection.w;
            obj.h = track.detection.h;
            obj.l = 1.0f;  // Default depth
            obj.velocity_x = obj.velocity_y = obj.velocity_z = 0.0f;
            obj.class_id = track.detection.class_id;
            obj.class_name = track.detection.class_name;
            obj.confidence = track.detection.confidence;
            obj.camera_source_id = 0;
            fused_objects.push_back(obj);
        }
        return fused_objects;
    }
    
    // Create fused objects
    for (const auto& assoc : associations) {
        int track_idx = assoc.first;
        int lidar_idx = assoc.second;
        
        const auto& track = camera_tracks[track_idx];
        
        FusedObject obj;
        obj.track_id = track.track_id;
        obj.x = lidar_points[lidar_idx * 3];
        obj.y = lidar_points[lidar_idx * 3 + 1];
        obj.z = lidar_points[lidar_idx * 3 + 2];
        obj.w = track.detection.w;
        obj.h = track.detection.h;
        obj.l = std::sqrt(obj.x * obj.x + obj.y * obj.y + obj.z * obj.z) * 0.1f;
        obj.velocity_x = obj.velocity_y = obj.velocity_z = 0.0f;
        obj.class_id = track.detection.class_id;
        obj.class_name = track.detection.class_name;
        obj.confidence = track.detection.confidence;
        obj.camera_source_id = 0;
        
        fused_objects.push_back(obj);
    }
    
    return fused_objects;
}
