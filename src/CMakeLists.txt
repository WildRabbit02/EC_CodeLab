cmake_minimum_required(VERSION 3.10)
project(deepstream_dynamic_detection VERSION 1.0.0)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# DeepStream paths
set(DEEPSTREAM_ROOT "/opt/nvidia/deepstream/deepstream-7.1")
set(DEEPSTREAM_LIBS "${DEEPSTREAM_ROOT}/lib")
set(DEEPSTREAM_INCLUDE "${DEEPSTREAM_ROOT}/sources/includes")

# CUDA
find_package(CUDA REQUIRED)
include_directories(${CUDA_INCLUDE_DIRS})

# GStreamer
find_package(PkgConfig REQUIRED)
pkg_check_modules(GST REQUIRED 
    gstreamer-1.0 
    gstreamer-app-1.0 
    gstreamer-video-1.0
)

# YAML-CPP
find_package(yaml-cpp REQUIRED)

# Include directories
include_directories(
    ${DEEPSTREAM_INCLUDE}
    ${GST_INCLUDE_DIRS}
    ${YAML_CPP_INCLUDE_DIR}
    ${CMAKE_SOURCE_DIR}/src
)

# Source files
set(SOURCES
    src/main.cpp
    src/camera_source.cpp
    src/lidar_processor.cpp
    src/tracker.cpp
    src/fusion_module.cpp
)

# Header files
set(HEADERS
    src/camera_source.h
    src/lidar_processor.h
    src/tracker.h
    src/fusion_module.h
)

# Create executable
add_executable(deepstream_app ${SOURCES} ${HEADERS})

# Link libraries
target_link_libraries(deepstream_app
    ${GST_LIBRARIES}
    ${YAML_CPP_LIBRARIES}
    gstapp-1.0
    gstvideo-1.0
    gstreamer-1.0
)

# Add compile options
target_compile_options(deepstream_app PRIVATE
    -Wall
    -Wextra
    -O2
)

# Install target
install(TARGETS deepstream_app DESTINATION bin)
