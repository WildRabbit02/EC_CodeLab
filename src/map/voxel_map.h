#ifndef VOXEL_MAP_H
#define VOXEL_MAP_H

#include <Eigen/Dense>
#include <vector>
#include <unordered_map>
#include <memory>
#include <mutex>

namespace ego_planner {

// 体素键值哈希函数
struct VoxelKeyHash {
    std::size_t operator()(const Eigen::Vector3i& key) const {
        size_t h1 = std::hash<int>{}(key.x());
        size_t h2 = std::hash<int>{}(key.y());
        size_t h3 = std::hash<int>{}(key.z());
        return h1 ^ (h2 << 1) ^ (h3 << 2);
    }
};

// 体素数据结构
struct Voxel {
    float occupancy_prob;      // 占据概率 [0, 1]
    float distance;            // 到最近障碍物的距离
    bool is_dynamic;           // 是否包含动态障碍物
    float dynamic_prob;        // 动态障碍物概率
    Eigen::Vector3f velocity;  // 动态障碍物速度估计
    
    Voxel() : occupancy_prob(0.0f), distance(std::numeric_limits<float>::max()),
              is_dynamic(false), dynamic_prob(0.0f), velocity(Eigen::Vector3f::Zero()) {}
};

// 局部ESDF地图类
class VoxelMap {
public:
    VoxelMap(float resolution = 0.2f, float map_size = 20.0f);
    ~VoxelMap();
    
    // 更新静态占据信息（来自LiDAR）
    void updateStaticOccupancy(const std::vector<Eigen::Vector3f>& points);
    
    // 融合动态目标信息
    void fuseDynamicObject(const Eigen::Vector3f& position, 
                          const Eigen::Vector3f& velocity,
                          float confidence,
                          const Eigen::Vector3f& size);
    
    // 计算局部ESDF（仅在需要时更新）
    void updateESDF();
    
    // 查询某点的距离值
    float getDistance(const Eigen::Vector3f& pos) const;
    
    // 查询某点的梯度（用于优化）
    Eigen::Vector3f getDistanceGradient(const Eigen::Vector3f& pos) const;
    
    // 检查点是否在地图范围内
    bool isInMap(const Eigen::Vector3f& pos) const;
    
    // 获取体素分辨率
    float getResolution() const { return resolution_; }
    
    // 清除地图
    void clear();
    
    // 获取地图中心
    Eigen::Vector3f getMapCenter() const { return map_center_; }
    
    // 设置地图中心（随无人机移动）
    void setMapCenter(const Eigen::Vector3f& center);
    
private:
    // 坐标转换
    Eigen::Vector3i worldToIndex(const Eigen::Vector3f& pos) const;
    Eigen::Vector3f indexToWorld(const Eigen::Vector3i& idx) const;
    
    // ESDF更新算法（Breadth-First Search）
    void bfsUpdateESDF();
    
    // 插值获取距离
    float interpolateDistance(const Eigen::Vector3f& pos) const;
    
    float resolution_;                    // 体素分辨率
    float map_size_;                      // 地图边长（米）
    int voxel_num_;                       // 每个维度的体素数量
    Eigen::Vector3f map_center_;          // 地图中心（世界坐标系）
    
    // 体素数据存储（稀疏表示）
    std::unordered_map<Eigen::Vector3i, Voxel, VoxelKeyHash> voxels_;
    
    // 密集网格用于ESDF快速计算
    std::vector<std::vector<std::vector<Voxel>>> grid_;
    
    mutable std::mutex mutex_;            // 线程安全锁
    bool esdf_updated_;                   // ESDF是否已更新
};

} // namespace ego_planner

#endif // VOXEL_MAP_H
