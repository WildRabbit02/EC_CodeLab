/**
 * @file main.cpp
 * @brief DeepStream 7.1 Multi-Camera Dynamic Object Detection & EGO-PLANNER Trajectory Planning
 *        Reference: EGO-PLANNER Design Philosophy
 * 
 * This application processes 4 RTSP camera streams and RS-LiDAR-M1P data
 * for real-time dynamic object detection, tracking, and perception-constrained
 * trajectory planning using GPU acceleration.
 * 
 * Features:
 * - 4x RTSP cameras (192.168.1.64/90/210/69) with GPU decoding
 * - RS-LiDAR-M1P point cloud processing
 * - YOLOv8n TensorRT FP16 dynamic object detection
 * - DeepSORT multi-object tracking
 * - Camera-LiDAR early fusion
 * - ESDF map building with dynamic object prediction
 * - Gradient-based trajectory optimization with FOV constraints
 */

#include <gst/gst.h>
#include <glib.h>
#include <iostream>
#include <memory>
#include <vector>
#include <string>
#include <thread>
#include <chrono>

#include "camera_source.h"
#include "lidar_processor.h"
#include "tracker.h"
#include "fusion_module.h"
#include "map/voxel_map.h"
#include "planner/trajectory_planner.h"

using namespace ego_planner;

// Camera RTSP URLs
const std::vector<std::string> CAMERA_URLS = {
    "rtsp://192.168.1.64:554/stream1",
    "rtsp://192.168.1.90:554/stream1",
    "rtsp://192.168.1.210:554/stream1",
    "rtsp://192.168.1.69:554/stream1"
};

// Application context
typedef struct {
    GstElement *pipeline;
    GstElement *streammux;
    GstElement *tiler;
    GstElement *primary_gie;
    GstElement *tracker;
    GstElement *osd;
    GstElement *sink;
    
    GMainLoop *loop;
    gpointer user_data;
    
    // LiDAR processor
    std::shared_ptr<LidarProcessor> lidar_processor;
    
    // Tracker
    std::shared_ptr<Tracker> tracker;
    
    // Fusion module
    std::shared_ptr<FusionModule> fusion_module;
    
    // EGO-PLANNER components
    std::shared_ptr<VoxelMap> voxel_map;
    std::shared_ptr<TrajectoryPlanner> trajectory_planner;
    
    // Planning thread
    std::thread planning_thread;
    bool planning_running;
    
    // Current state
    Eigen::Vector3f current_position;
    Eigen::Vector3f current_velocity;
    float current_yaw;
    Eigen::Vector3f goal_position;
} AppCtx;

// Global application context pointer for planning thread
static AppCtx* g_app_ctx = nullptr;

// Message bus callback
static gboolean bus_call_message(GstBus *bus, GstMessage *msg, gpointer user_data) {
    AppCtx *app_ctx = (AppCtx *)user_data;
    
    switch (GST_MESSAGE_TYPE(msg)) {
        case GST_MESSAGE_ERROR: {
            GError *err;
            gchar *debug_info;
            gst_message_parse_error(msg, &err, &debug_info);
            g_printerr("Error received from element %s: %s\n", GST_OBJECT_NAME(msg->src), err->message);
            g_printerr("Debugging information: %s\n", debug_info ? debug_info : "none");
            g_clear_error(&err);
            g_free(debug_info);
            g_main_loop_quit(app_ctx->loop);
            break;
        }
        case GST_MESSAGE_EOS:
            g_print("End of Stream\n");
            g_main_loop_quit(app_ctx->loop);
            break;
        case GST_MESSAGE_STATE_CHANGED:
            if (GST_MESSAGE_SRC(msg) == GST_OBJECT(app_ctx->pipeline)) {
                GstState old_state, new_state, pending_state;
                gst_message_parse_state_changed(msg, &old_state, &new_state, &pending_state);
                g_print("Pipeline state changed from %s to %s:\n",
                        gst_element_state_get_name(old_state),
                        gst_element_state_get_name(new_state));
            }
            break;
        default:
            break;
    }
    return TRUE;
}

// Planning loop (runs in separate thread)
void planning_loop(AppCtx* app_ctx) {
    const double replan_interval = 0.1;  // 10 Hz
    auto last_replan_time = std::chrono::steady_clock::now();
    
    while (app_ctx->planning_running) {
        auto current_time = std::chrono::steady_clock::now();
        std::chrono::duration<double> elapsed = current_time - last_replan_time;
        
        if (elapsed.count() >= replan_interval) {
            // Update map center to current position
            app_ctx->voxel_map->setMapCenter(app_ctx->current_position);
            
            // Prepare start state [pos_x, pos_y, pos_z, vel_x, vel_y, vel_z]
            Eigen::VectorXf start_state(6);
            start_state << app_ctx->current_position.x(), 
                           app_ctx->current_position.y(), 
                           app_ctx->current_position.z(),
                           app_ctx->current_velocity.x(),
                           app_ctx->current_velocity.y(),
                           app_ctx->current_velocity.z();
            
            // Plan trajectory
            std::vector<TrajectoryPoint> trajectory;
            bool success = app_ctx->trajectory_planner->plan(start_state, 
                                                             app_ctx->goal_position,
                                                             trajectory);
            
            if (success && !trajectory.empty()) {
                g_print("[Planning] Trajectory planned with %zu points\n", trajectory.size());
                
                // Send first trajectory point as control command
                // In real system, this would be sent to flight controller
                const auto& first_point = trajectory[1];  // Skip current position
                g_print("[Control] Target: (%.2f, %.2f, %.2f), Vel: (%.2f, %.2f, %.2f)\n",
                        first_point.position.x(), first_point.position.y(), first_point.position.z(),
                        first_point.velocity.x(), first_point.velocity.y(), first_point.velocity.z());
            } else {
                g_print("[Planning] Planning failed!\n");
            }
            
            last_replan_time = current_time;
        }
        
        // Sleep to maintain frequency
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

// Create the pipeline
static GstElement* create_pipeline(AppCtx *app_ctx) {
    GstElement *pipeline = gst_pipeline_new("deepstream-pipeline");
    if (!pipeline) {
        g_printerr("Failed to create pipeline\n");
        return NULL;
    }
    
    // Create streammux element
    app_ctx->streammux = gst_element_factory_make("nvstreammux", "stream-muxer");
    if (!app_ctx->streammux) {
        g_printerr("Failed to create nvstreammux\n");
        return NULL;
    }
    g_object_set(G_OBJECT(app_ctx->streammux),
                 "width", 1920,
                 "height", 1080,
                 "batch-size", 4,
                 "batched-push-timeout", 40000,
                 "live-source", TRUE,
                 NULL);
    gst_bin_add(GST_BIN(pipeline), app_ctx->streammux);
    
    // Create source elements for each camera
    for (size_t i = 0; i < CAMERA_URLS.size(); i++) {
        GstElement *source = gst_element_factory_make("uridecodebin", ("source-%zu", i));
        if (!source) {
            g_printerr("Failed to create uridecodebin\n");
            return NULL;
        }
        g_object_set(G_OBJECT(source), "uri", CAMERA_URLS[i].c_str(), NULL);
        
        GstPad *sinkpad = gst_element_get_request_pad(app_ctx->streammux, "sink_%u");
        GstPad *srcpad = gst_element_get_static_pad(source, "src");
        
        gst_pad_link(srcpad, sinkpad);
        gst_object_unref(srcpad);
        gst_object_unref(sinkpad);
        
        gst_bin_add(GST_BIN(pipeline), source);
    }
    
    // Create primary GIE (YOLO detector)
    app_ctx->primary_gie = gst_element_factory_make("nvinfer", "primary-nvinference-engine");
    if (!app_ctx->primary_gie) {
        g_printerr("Failed to create nvinfer\n");
        return NULL;
    }
    g_object_set(G_OBJECT(app_ctx->primary_gie),
                 "config-file-path", "/workspace/config/yolov8n_config.txt",
                 "batch-size", 4,
                 "interval", 0,
                 NULL);
    gst_bin_add(GST_BIN(pipeline), app_ctx->primary_gie);
    
    // Create tracker
    app_ctx->tracker = gst_element_factory_make("nvtracker", "tracker");
    if (!app_ctx->tracker) {
        g_printerr("Failed to create nvtracker\n");
        return NULL;
    }
    g_object_set(G_OBJECT(app_ctx->tracker),
                 "ll-config-file", "/workspace/config/tracker_config.yaml",
                 "tracker-width", 640,
                 "tracker-height", 640,
                 NULL);
    gst_bin_add(GST_BIN(pipeline), app_ctx->tracker);
    
    // Create OSD
    app_ctx->osd = gst_element_factory_make("nvdsosd", "nvds-osd");
    if (!app_ctx->osd) {
        g_printerr("Failed to create nvdsosd\n");
        return NULL;
    }
    gst_bin_add(GST_BIN(pipeline), app_ctx->osd);
    
    // Create tiler for 4 cameras
    app_ctx->tiler = gst_element_factory_make("nvtiler", "nvtiler");
    if (!app_ctx->tiler) {
        g_printerr("Failed to create nvtiler\n");
        return NULL;
    }
    g_object_set(G_OBJECT(app_ctx->tiler),
                 "rows", 2,
                 "columns", 2,
                 "width", 1280,
                 "height", 720,
                 NULL);
    gst_bin_add(GST_BIN(pipeline), app_ctx->tiler);
    
    // Create video sink
    app_ctx->sink = gst_element_factory_make("nvoverlaysink", "nvvideo-renderer");
    if (!app_ctx->sink) {
        g_printerr("Failed to create nvoverlaysink\n");
        return NULL;
    }
    g_object_set(G_OBJECT(app_ctx->sink),
                 "sync", FALSE,
                 "qos", FALSE,
                 NULL);
    gst_bin_add(GST_BIN(pipeline), app_ctx->sink);
    
    // Link elements
    if (!gst_element_link_many(app_ctx->streammux, app_ctx->primary_gie, 
                               app_ctx->tracker, app_ctx->osd, app_ctx->tiler, 
                               app_ctx->sink, NULL)) {
        g_printerr("Failed to link elements\n");
        return NULL;
    }
    
    return pipeline;
}

int main(int argc, char *argv[]) {
    GMainLoop *loop;
    AppCtx app_ctx = {0};
    
    // Initialize GStreamer
    gst_init(&argc, &argv);
    
    // Initialize application context
    loop = g_main_loop_new(NULL, FALSE);
    app_ctx.loop = loop;
    
    // Set global pointer for planning thread
    g_app_ctx = &app_ctx;
    
    // Initialize LiDAR processor
    app_ctx.lidar_processor = std::make_shared<LidarProcessor>();
    if (!app_ctx.lidar_processor->initialize("/workspace/config/lidar_config.yaml")) {
        g_printerr("Failed to initialize LiDAR processor\n");
        return -1;
    }
    
    // Initialize tracker
    app_ctx.tracker = std::make_shared<Tracker>();
    if (!app_ctx.tracker->initialize("/workspace/config/tracker_config.yaml")) {
        g_printerr("Failed to initialize tracker\n");
        return -1;
    }
    
    // Initialize fusion module
    app_ctx.fusion_module = std::make_shared<FusionModule>();
    if (!app_ctx.fusion_module->initialize()) {
        g_printerr("Failed to initialize fusion module\n");
        return -1;
    }
    
    // Initialize EGO-PLANNER components
    g_print("[Main] Initializing EGO-PLANNER modules...\n");
    
    // Create voxel map
    app_ctx.voxel_map = std::make_shared<VoxelMap>(0.2f, 20.0f);
    
    // Create trajectory planner
    app_ctx.trajectory_planner = std::make_shared<TrajectoryPlanner>(app_ctx.voxel_map);
    
    // Configure camera FOVs (matching drone's four-corner visual angles)
    std::vector<CameraFOV> camera_fovs;
    
    // Front-left camera (45 degrees)
    CameraFOV fl_cam;
    fl_cam.position = Eigen::Vector3f(0.15f, 0.15f, 0.0f);
    fl_cam.direction = Eigen::Vector3f(0.707f, 0.707f, 0.0f);
    fl_cam.up = Eigen::Vector3f(0.0f, 0.0f, 1.0f);
    fl_cam.h_fov = 1.047f;  // 60 degrees
    fl_cam.v_fov = 0.785f;  // 45 degrees
    fl_cam.near_plane = 0.5f;
    fl_cam.far_plane = 20.0f;
    camera_fovs.push_back(fl_cam);
    
    // Front-right camera (-45 degrees)
    CameraFOV fr_cam;
    fr_cam.position = Eigen::Vector3f(0.15f, -0.15f, 0.0f);
    fr_cam.direction = Eigen::Vector3f(0.707f, -0.707f, 0.0f);
    fr_cam.up = Eigen::Vector3f(0.0f, 0.0f, 1.0f);
    fr_cam.h_fov = 1.047f;
    fr_cam.v_fov = 0.785f;
    fr_cam.near_plane = 0.5f;
    fr_cam.far_plane = 20.0f;
    camera_fovs.push_back(fr_cam);
    
    // Back-left camera (135 degrees)
    CameraFOV bl_cam;
    bl_cam.position = Eigen::Vector3f(-0.15f, 0.15f, 0.0f);
    bl_cam.direction = Eigen::Vector3f(-0.707f, 0.707f, 0.0f);
    bl_cam.up = Eigen::Vector3f(0.0f, 0.0f, 1.0f);
    bl_cam.h_fov = 1.047f;
    bl_cam.v_fov = 0.785f;
    bl_cam.near_plane = 0.5f;
    bl_cam.far_plane = 20.0f;
    camera_fovs.push_back(bl_cam);
    
    // Back-right camera (-135 degrees)
    CameraFOV br_cam;
    br_cam.position = Eigen::Vector3f(-0.15f, -0.15f, 0.0f);
    br_cam.direction = Eigen::Vector3f(-0.707f, -0.707f, 0.0f);
    br_cam.up = Eigen::Vector3f(0.0f, 0.0f, 1.0f);
    br_cam.h_fov = 1.047f;
    br_cam.v_fov = 0.785f;
    br_cam.near_plane = 0.5f;
    br_cam.far_plane = 20.0f;
    camera_fovs.push_back(br_cam);
    
    app_ctx.trajectory_planner->setCameraFOVs(camera_fovs);
    
    // Set planner parameters
    app_ctx.trajectory_planner->setMaxVelocity(5.0f);
    app_ctx.trajectory_planner->setMaxAcceleration(3.0f);
    app_ctx.trajectory_planner->setPlanningHorizon(3.0);
    app_ctx.trajectory_planner->setNumSegments(20);
    
    // Set cost weights
    app_ctx.trajectory_planner->setSmoothnessWeight(1.0f);
    app_ctx.trajectory_planner->setObstacleWeight(10.0f);
    app_ctx.trajectory_planner->setFOVWeight(5.0f);
    app_ctx.trajectory_planner->setGoalWeight(8.0f);
    
    // Initialize current state
    app_ctx.current_position = Eigen::Vector3f(0.0f, 0.0f, 1.0f);  // Start at origin, 1m height
    app_ctx.current_velocity = Eigen::Vector3f::Zero();
    app_ctx.current_yaw = 0.0f;
    app_ctx.goal_position = Eigen::Vector3f(10.0f, 0.0f, 1.0f);  // Goal 10m forward
    
    g_print("[Main] EGO-PLANNER modules initialized successfully\n");
    
    // Create pipeline
    app_ctx.pipeline = create_pipeline(&app_ctx);
    if (!app_ctx.pipeline) {
        g_printerr("Failed to create pipeline\n");
        return -1;
    }
    
    // Add watch for messages on bus
    GstBus *bus = gst_pipeline_get_bus(GST_PIPELINE(app_ctx.pipeline));
    gst_bus_add_watch(bus, bus_call_message, &app_ctx);
    gst_object_unref(bus);
    
    // Set pipeline to PLAYING state
    GstStateChangeReturn ret = gst_element_set_state(app_ctx.pipeline, GST_STATE_PLAYING);
    if (ret == GST_STATE_CHANGE_FAILURE) {
        g_printerr("Failed to set pipeline to PLAYING state\n");
        gst_object_unref(app_ctx.pipeline);
        g_main_loop_unref(loop);
        return -1;
    }
    
    g_print("===========================================\n");
    g_print("EGO-PLANNER Pipeline Started\n");
    g_print("===========================================\n");
    g_print("Cameras: 4x RTSP streams\n");
    g_print("  - rtsp://192.168.1.64:554/stream1\n");
    g_print("  - rtsp://192.168.1.90:554/stream1\n");
    g_print("  - rtsp://192.168.1.210:554/stream1\n");
    g_print("  - rtsp://192.168.1.69:554/stream1\n");
    g_print("LiDAR: RS-LiDAR-M1P\n");
    g_print("Planning: EGO-PLANNER style gradient optimization\n");
    g_print("FOV Constraint: 4-camera corner configuration\n");
    g_print("===========================================\n");
    g_print("Press Ctrl+C to stop.\n");
    
    // Start planning thread
    app_ctx.planning_running = true;
    app_ctx.planning_thread = std::thread(planning_loop, &app_ctx);
    
    // Run the main loop
    g_main_loop_run(loop);
    
    // Stop planning thread
    app_ctx.planning_running = false;
    if (app_ctx.planning_thread.joinable()) {
        app_ctx.planning_thread.join();
    }
    
    // Clean up
    gst_element_set_state(app_ctx.pipeline, GST_STATE_NULL);
    gst_object_unref(app_ctx.pipeline);
    g_main_loop_unref(loop);
    
    return 0;
}
