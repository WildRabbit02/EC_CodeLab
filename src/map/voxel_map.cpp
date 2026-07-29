#include "voxel_map.h"
#include <cmath>
#include <algorithm>
#include <queue>
#include <iostream>

namespace ego_planner {

VoxelMap::VoxelMap(float resolution, float map_size)
    : resolution_(resolution), 
      map_size_(map_size), 
      esdf_updated_(false) {
    
    voxel_num_ = static_cast<int>(map_size_ / resolution_);
    map_center_ = Eigen::Vector3f::Zero();
    
    // 初始化3D网格
    grid_.resize(voxel_num_, 
                 std::vector<std::vector<Voxel>>(voxel_num_, 
                  std::vector<Voxel>(voxel_num_)));
    
    std::cout << "[VoxelMap] Initialized with resolution: " << resolution_ 
              << "m, size: " << map_size_ << "m, voxels per dim: " << voxel_num_ 
              << std::endl;
}

VoxelMap::~VoxelMap() {
    clear();
}

void VoxelMap::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    voxels_.clear();
    
    for (int x = 0; x < voxel_num_; ++x) {
        for (int y = 0; y < voxel_num_; ++y) {
            for (int z = 0; z < voxel_num_; ++z) {
                grid_[x][y][z] = Voxel();
            }
        }
    }
    esdf_updated_ = false;
}

void VoxelMap::setMapCenter(const Eigen::Vector3f& center) {
    std::lock_guard<std::mutex> lock(mutex_);
    map_center_ = center;
    // 地图中心改变后需要重新更新ESDF
    esdf_updated_ = false;
}

Eigen::Vector3i VoxelMap::worldToIndex(const Eigen::Vector3f& pos) const {
    Eigen::Vector3f relative_pos = pos - map_center_ + Eigen::Vector3f(map_size_ / 2.0f, 
                                                                        map_size_ / 2.0f, 
                                                                        map_size_ / 2.0f);
    int x = static_cast<int>(relative_pos.x() / resolution_);
    int y = static_cast<int>(relative_pos.y() / resolution_);
    int z = static_cast<int>(relative_pos.z() / resolution_);
    
    // 限制在有效范围内
    x = std::max(0, std::min(x, voxel_num_ - 1));
    y = std::max(0, std::min(y, voxel_num_ - 1));
    z = std::max(0, std::min(z, voxel_num_ - 1));
    
    return Eigen::Vector3i(x, y, z);
}

Eigen::Vector3f VoxelMap::indexToWorld(const Eigen::Vector3i& idx) const {
    Eigen::Vector3f pos(idx.x() * resolution_, 
                        idx.y() * resolution_, 
                        idx.z() * resolution_);
    return pos + map_center_ - Eigen::Vector3f(map_size_ / 2.0f, 
                                                map_size_ / 2.0f, 
                                                map_size_ / 2.0f);
}

bool VoxelMap::isInMap(const Eigen::Vector3f& pos) const {
    Eigen::Vector3f relative_pos = pos - map_center_;
    float half_size = map_size_ / 2.0f;
    
    return (std::abs(relative_pos.x()) <= half_size &&
            std::abs(relative_pos.y()) <= half_size &&
            std::abs(relative_pos.z()) <= half_size);
}

void VoxelMap::updateStaticOccupancy(const std::vector<Eigen::Vector3f>& points) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // 重置静态占据概率（保留动态信息）
    for (int x = 0; x < voxel_num_; ++x) {
        for (int y = 0; y < voxel_num_; ++y) {
            for (int z = 0; z < voxel_num_; ++z) {
                if (!grid_[x][y][z].is_dynamic) {
                    grid_[x][y][z].occupancy_prob = 0.0f;
                }
            }
        }
    }
    
    // 标记LiDAR点云占据的体素
    for (const auto& point : points) {
        if (!isInMap(point)) continue;
        
        Eigen::Vector3i idx = worldToIndex(point);
        
        // 使用sigmoid函数更新占据概率
        float& prob = grid_[idx.x()][idx.y()][idx.z()].occupancy_prob;
        prob = std::min(1.0f, prob + 0.8f);  // 快速上升到接近1
        
        // 更新距离为0（障碍物表面）
        grid_[idx.x()][idx.y()][idx.z()].distance = 0.0f;
    }
    
    esdf_updated_ = false;
}

void VoxelMap::fuseDynamicObject(const Eigen::Vector3f& position,
                                 const Eigen::Vector3f& velocity,
                                 float confidence,
                                 const Eigen::Vector3f& size) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!isInMap(position)) return;
    
    // 计算目标占据的体素范围
    Eigen::Vector3f half_size = size / 2.0f;
    Eigen::Vector3f min_corner = position - half_size;
    Eigen::Vector3f max_corner = position + half_size;
    
    Eigen::Vector3i min_idx = worldToIndex(min_corner);
    Eigen::Vector3i max_idx = worldToIndex(max_corner);
    
    // 标记动态目标占据的体素
    for (int x = min_idx.x(); x <= max_idx.x(); ++x) {
        for (int y = min_idx.y(); y <= max_idx.y(); ++y) {
            for (int z = min_idx.z(); z <= max_idx.z(); ++z) {
                if (x < 0 || x >= voxel_num_ || 
                    y < 0 || y >= voxel_num_ || 
                    z < 0 || z >= voxel_num_) continue;
                
                Voxel& voxel = grid_[x][y][z];
                voxel.is_dynamic = true;
                voxel.dynamic_prob = std::max(voxel.dynamic_prob, confidence);
                voxel.velocity = velocity;
                voxel.occupancy_prob = std::max(voxel.occupancy_prob, confidence);
                voxel.distance = 0.0f;  // 动态障碍物也视为障碍
            }
        }
    }
    
    // 预测未来位置（简单线性外推）
    float prediction_time = 1.0f;  // 预测1秒后的位置
    Eigen::Vector3f future_pos = position + velocity * prediction_time;
    
    if (isInMap(future_pos)) {
        Eigen::Vector3i future_idx = worldToIndex(future_pos);
        if (future_idx.x() >= 0 && future_idx.x() < voxel_num_ &&
            future_idx.y() >= 0 && future_idx.y() < voxel_num_ &&
            future_idx.z() >= 0 && future_idx.z() < voxel_num_) {
            
            Voxel& future_voxel = grid_[future_idx.x()][future_idx.y()][future_idx.z()];
            future_voxel.is_dynamic = true;
            future_voxel.dynamic_prob = std::max(future_voxel.dynamic_prob, confidence * 0.7f);
            future_voxel.velocity = velocity;
        }
    }
    
    esdf_updated_ = false;
}

void VoxelMap::updateESDF() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (esdf_updated_) return;
    
    bfsUpdateESDF();
    esdf_updated_ = true;
}

void VoxelMap::bfsUpdateESDF() {
    // 多源BFS计算ESDF
    std::queue<Eigen::Vector3i> queue;
    
    // 初始化：所有占据体素距离为0，加入队列
    for (int x = 0; x < voxel_num_; ++x) {
        for (int y = 0; y < voxel_num_; ++y) {
            for (int z = 0; z < voxel_num_; ++z) {
                Voxel& voxel = grid_[x][y][z];
                if (voxel.occupancy_prob > 0.5f) {
                    voxel.distance = 0.0f;
                    queue.push(Eigen::Vector3i(x, y, z));
                } else {
                    voxel.distance = std::numeric_limits<float>::max();
                }
            }
        }
    }
    
    // BFS传播距离
    const int dx[6] = {1, -1, 0, 0, 0, 0};
    const int dy[6] = {0, 0, 1, -1, 0, 0};
    const int dz[6] = {0, 0, 0, 0, 1, -1};
    
    while (!queue.empty()) {
        Eigen::Vector3i current = queue.front();
        queue.pop();
        
        float current_dist = grid_[current.x()][current.y()][current.z()].distance;
        
        for (int i = 0; i < 6; ++i) {
            int nx = current.x() + dx[i];
            int ny = current.y() + dy[i];
            int nz = current.z() + dz[i];
            
            if (nx >= 0 && nx < voxel_num_ &&
                ny >= 0 && ny < voxel_num_ &&
                nz >= 0 && nz < voxel_num_) {
                
                Voxel& neighbor = grid_[nx][ny][nz];
                float new_dist = current_dist + resolution_;
                
                if (new_dist < neighbor.distance) {
                    neighbor.distance = new_dist;
                    queue.push(Eigen::Vector3i(nx, ny, nz));
                }
            }
        }
    }
}

float VoxelMap::getDistance(const Eigen::Vector3f& pos) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!isInMap(pos)) {
        return -1.0f;  // 地图外返回负值
    }
    
    return interpolateDistance(pos);
}

float VoxelMap::interpolateDistance(const Eigen::Vector3f& pos) const {
    Eigen::Vector3f relative_pos = pos - map_center_ + Eigen::Vector3f(map_size_ / 2.0f, 
                                                                        map_size_ / 2.0f, 
                                                                        map_size_ / 2.0f);
    
    float fx = relative_pos.x() / resolution_;
    float fy = relative_pos.y() / resolution_;
    float fz = relative_pos.z() / resolution_;
    
    int x0 = static_cast<int>(std::floor(fx));
    int y0 = static_cast<int>(std::floor(fy));
    int z0 = static_cast<int>(std::floor(fz));
    
    int x1 = x0 + 1;
    int y1 = y0 + 1;
    int z1 = z0 + 1;
    
    // 边界检查
    if (x0 < 0 || x1 >= voxel_num_ || 
        y0 < 0 || y1 >= voxel_num_ || 
        z0 < 0 || z1 >= voxel_num_) {
        return std::numeric_limits<float>::max();
    }
    
    float tx = fx - x0;
    float ty = fy - y0;
    float tz = fz - z0;
    
    // 三线性插值
    float d000 = grid_[x0][y0][z0].distance;
    float d100 = grid_[x1][y0][z0].distance;
    float d010 = grid_[x0][y1][z0].distance;
    float d110 = grid_[x1][y1][z0].distance;
    float d001 = grid_[x0][y0][z1].distance;
    float d101 = grid_[x1][y0][z1].distance;
    float d011 = grid_[x0][y1][z1].distance;
    float d111 = grid_[x1][y1][z1].distance;
    
    float d00 = d000 * (1 - tx) + d100 * tx;
    float d01 = d010 * (1 - tx) + d110 * tx;
    float d10 = d001 * (1 - tx) + d101 * tx;
    float d11 = d011 * (1 - tx) + d111 * tx;
    
    float d0 = d00 * (1 - ty) + d01 * ty;
    float d1 = d10 * (1 - ty) + d11 * ty;
    
    return d0 * (1 - tz) + d1 * tz;
}

Eigen::Vector3f VoxelMap::getDistanceGradient(const Eigen::Vector3f& pos) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!isInMap(pos)) {
        return Eigen::Vector3f::Zero();
    }
    
    float eps = resolution_ * 0.5f;
    
    float dx = (interpolateDistance(pos + Eigen::Vector3f(eps, 0, 0)) -
                interpolateDistance(pos - Eigen::Vector3f(eps, 0, 0))) / (2 * eps);
    
    float dy = (interpolateDistance(pos + Eigen::Vector3f(0, eps, 0)) -
                interpolateDistance(pos - Eigen::Vector3f(0, eps, 0))) / (2 * eps);
    
    float dz = (interpolateDistance(pos + Eigen::Vector3f(0, 0, eps)) -
                interpolateDistance(pos - Eigen::Vector3f(0, 0, eps))) / (2 * eps);
    
    Eigen::Vector3f gradient(dx, dy, dz);
    
    // 归一化
    if (gradient.norm() > 1e-6) {
        gradient.normalize();
    }
    
    return gradient;
}

} // namespace ego_planner
