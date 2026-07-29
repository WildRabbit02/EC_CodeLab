/**
 * @file camera_source.h
 * @brief RTSP Camera Source Handler Header
 */

#ifndef CAMERA_SOURCE_H
#define CAMERA_SOURCE_H

#include <string>
#include <vector>
#include <gst/gst.h>

class CameraSource {
public:
    CameraSource();
    ~CameraSource();
    
    bool initialize(const std::string& rtsp_url, int source_id);
    void start();
    void stop();
    bool isRunning() const;
    
private:
    std::string rtsp_url_;
    int source_id_;
    GstElement* source_;
    bool running_;
};

#endif // CAMERA_SOURCE_H
