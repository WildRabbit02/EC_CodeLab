/**
 * @file camera_source.cpp
 * @brief RTSP Camera Source Handler Implementation
 */

#include "camera_source.h"
#include <iostream>

CameraSource::CameraSource() : source_(nullptr), running_(false), source_id_(-1) {}

CameraSource::~CameraSource() {
    stop();
}

bool CameraSource::initialize(const std::string& rtsp_url, int source_id) {
    rtsp_url_ = rtsp_url;
    source_id_ = source_id;
    
    // Create uridecodebin element
    source_ = gst_element_factory_make("uridecodebin", ("source-%d", source_id));
    if (!source_) {
        std::cerr << "Failed to create uridecodebin for source " << source_id << std::endl;
        return false;
    }
    
    g_object_set(G_OBJECT(source_), "uri", rtsp_url_.c_str(), NULL);
    
    std::cout << "Camera source " << source_id_ << " initialized: " << rtsp_url_ << std::endl;
    return true;
}

void CameraSource::start() {
    if (source_ && !running_) {
        gst_element_set_state(source_, GST_STATE_PLAYING);
        running_ = true;
        std::cout << "Camera source " << source_id_ << " started" << std::endl;
    }
}

void CameraSource::stop() {
    if (source_ && running_) {
        gst_element_set_state(source_, GST_STATE_NULL);
        running_ = false;
        std::cout << "Camera source " << source_id_ << " stopped" << std::endl;
    }
}

bool CameraSource::isRunning() const {
    return running_;
}
