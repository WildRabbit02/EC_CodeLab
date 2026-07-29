/**
 * @file tracker.cpp
 * @brief Multi-Object Tracker (DeepSORT) Implementation
 */

#include "tracker.h"
#include <iostream>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>

Tracker::Tracker() : next_track_id_(0), initialized_(false) {
    config_.reid_model = "osnet_x0_25";
    config_.embedding_size = 512;
    config_.matching_threshold = 0.3f;
    config_.min_confidence = 0.3f;
    config_.max_age = 30;
    config_.min_hits = 3;
    config_.iou_threshold = 0.7f;
    config_.budget = 100;
}

Tracker::~Tracker() {
    tracks_.clear();
}

bool Tracker::initialize(const std::string& config_path) {
    try {
        YAML::Node config = YAML::LoadFile(config_path);
        
        if (config["tracker"]["deepsort"]) {
            auto deepsort = config["tracker"]["deepsort"];
            config_.reid_model = deepsort["reid_model"].as<std::string>();
            config_.embedding_size = deepsort["embedding_size"].as<int>();
            config_.matching_threshold = deepsort["matching_threshold"].as<float>();
            config_.min_confidence = deepsort["min_confidence"].as<float>();
            config_.max_age = deepsort["max_age"].as<int>();
            config_.min_hits = deepsort["min_hits"].as<int>();
            config_.iou_threshold = deepsort["iou_threshold"].as<float>();
            config_.budget = deepsort["budget"].as<int>();
        }
        
        initialized_ = true;
        std::cout << "Tracker initialized successfully" << std::endl;
        return true;
    } catch (const std::exception& e) {
        std::cerr << "Failed to initialize tracker: " << e.what() << std::endl;
        return false;
    }
}

float Tracker::computeIoU(const Detection& d1, const Detection& d2) {
    float x1 = std::max(d1.x, d2.x);
    float y1 = std::max(d1.y, d2.y);
    float x2 = std::min(d1.x + d1.w, d2.x + d2.w);
    float y2 = std::min(d1.y + d1.h, d2.y + d2.h);
    
    float intersection = std::max(0.0f, x2 - x1) * std::max(0.0f, y2 - y1);
    float area1 = d1.w * d1.h;
    float area2 = d2.w * d2.h;
    float union_area = area1 + area2 - intersection;
    
    return union_area > 0 ? intersection / union_area : 0.0f;
}

std::vector<std::vector<float>> Tracker::computeCostMatrix(
    const std::vector<Track>& tracks,
    const std::vector<Detection>& detections) {
    
    std::vector<std::vector<float>> cost_matrix(tracks.size(), 
                                                 std::vector<float>(detections.size(), 0.0f));
    
    for (size_t i = 0; i < tracks.size(); i++) {
        for (size_t j = 0; j < detections.size(); j++) {
            float iou = computeIoU(tracks[i].detection, detections[j]);
            cost_matrix[i][j] = 1.0f - iou;  // Convert similarity to cost
        }
    }
    
    return cost_matrix;
}

std::vector<Track> Tracker::update(const std::vector<Detection>& detections) {
    if (!initialized_) {
        std::cerr << "Tracker not initialized" << std::endl;
        return tracks_;
    }
    
    // Filter low confidence detections
    std::vector<Detection> filtered_detections;
    for (const auto& det : detections) {
        if (det.confidence >= config_.min_confidence) {
            filtered_detections.push_back(det);
        }
    }
    
    // Update existing tracks using Kalman filter prediction
    for (auto& track : tracks_) {
        track.age++;
        // TODO: Implement Kalman filter prediction
    }
    
    // Associate detections with tracks using Hungarian algorithm
    // TODO: Implement full DeepSORT association
    
    // Create new tracks for unmatched detections
    for (const auto& det : filtered_detections) {
        bool matched = false;
        for (const auto& track : tracks_) {
            if (computeIoU(track.detection, det) > config_.iou_threshold) {
                matched = true;
                break;
            }
        }
        
        if (!matched) {
            Track new_track;
            new_track.track_id = next_track_id_++;
            new_track.detection = det;
            new_track.age = 1;
            new_track.hits = 1;
            tracks_.push_back(new_track);
        }
    }
    
    // Remove lost tracks
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
            [this](const Track& track) {
                return track.age > config_.max_age;
            }),
        tracks_.end()
    );
    
    return tracks_;
}

void Tracker::reset() {
    tracks_.clear();
    next_track_id_ = 0;
}
