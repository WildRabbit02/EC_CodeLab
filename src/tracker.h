/**
 * @file tracker.h
 * @brief Multi-Object Tracker (DeepSORT) Header
 */

#ifndef TRACKER_H
#define TRACKER_H

#include <string>
#include <vector>
#include <memory>

struct Detection {
    float x, y, w, h;  // bounding box
    float confidence;
    int class_id;
    std::string class_name;
};

struct Track {
    int track_id;
    Detection detection;
    int age;
    int hits;
    std::vector<float> embedding;
};

class Tracker {
public:
    Tracker();
    ~Tracker();
    
    bool initialize(const std::string& config_path);
    std::vector<Track> update(const std::vector<Detection>& detections);
    void reset();
    
private:
    struct Config {
        std::string reid_model;
        int embedding_size;
        float matching_threshold;
        float min_confidence;
        int max_age;
        int min_hits;
        float iou_threshold;
        int budget;
    };
    
    Config config_;
    std::vector<Track> tracks_;
    int next_track_id_;
    bool initialized_;
    
    float computeIoU(const Detection& d1, const Detection& d2);
    std::vector<std::vector<float>> computeCostMatrix(
        const std::vector<Track>& tracks,
        const std::vector<Detection>& detections);
};

#endif // TRACKER_H
