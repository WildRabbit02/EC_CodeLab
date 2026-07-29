#ifndef TRAJECTORY_PLANNER_H
#define TRAJECTORY_PLANNER_H

#include "map/voxel_map.h"
#include <Eigen/Dense>
#include <vector>
#include <memory>

namespace ego_planner {

// 相机参数结构（四角锥台视场）
struct CameraFOV {
    float h_fov;        // 水平视场角（弧度）
    float v_fov;        // 垂直视场角（弧度）
    float near_plane;   // 近裁剪面距离
    float far_plane;    // 远裁剪面距离
    Eigen::Vector3f position;      // 相机位置（机体坐标系）
    Eigen::Vector3f direction;     // 相机朝向（机体坐标系）
    Eigen::Vector3f up;            // 相机上方向（机体坐标系）
    
    CameraFOV() : h_fov(1.047f), v_fov(0.785f), 
                  near_plane(0.5f), far_plane(20.0f),
                  position(Eigen::Vector3f::Zero()),
                  direction(Eigen::Vector3f(1, 0, 0)),
                  up(Eigen::Vector3f(0, 0, 1)) {}
};

// 动态目标结构
struct DynamicObject {
    int id;
    Eigen::Vector3f position;
    Eigen::Vector3f velocity;
    Eigen::Vector3f size;
    float confidence;
    double timestamp;
    
    // 预测未来t秒后的位置
    Eigen::Vector3f predictPosition(double t) const {
        return position + velocity * static_cast<float>(t);
    }
};

// 轨迹点结构
struct TrajectoryPoint {
    Eigen::Vector3f position;
    Eigen::Vector3f velocity;
    Eigen::Vector3f acceleration;
    float yaw;
    float yaw_rate;
    double time;
    
    TrajectoryPoint() : yaw(0), yaw_rate(0), time(0) {}
};

// 轨迹规划器类（基于梯度优化）
class TrajectoryPlanner {
public:
    TrajectoryPlanner(std::shared_ptr<VoxelMap> map);
    ~TrajectoryPlanner();
    
    // 设置相机配置（四个相机的FOV）
    void setCameraFOVs(const std::vector<CameraFOV>& fovs);
    
    // 更新动态目标列表
    void updateDynamicObjects(const std::vector<DynamicObject>& objects);
    
    // 规划轨迹
    // start_state: [pos_x, pos_y, pos_z, vel_x, vel_y, vel_z]
    // goal_pos: 目标位置
    // trajectory: 输出轨迹
    bool plan(const Eigen::VectorXf& start_state,
              const Eigen::Vector3f& goal_pos,
              std::vector<TrajectoryPoint>& trajectory);
    
    // 设置规划参数
    void setMaxVelocity(float max_vel) { max_velocity_ = max_vel; }
    void setMaxAcceleration(float max_acc) { max_acceleration_ = max_acc; }
    void setPlanningHorizon(double horizon) { planning_horizon_ = horizon; }
    void setNumSegments(int num) { num_segments_ = num; }
    
    // 代价函数权重设置
    void setSmoothnessWeight(float w) { smoothness_weight_ = w; }
    void setObstacleWeight(float w) { obstacle_weight_ = w; }
    void setFOVWeight(float w) { fov_weight_ = w; }
    void setGoalWeight(float w) { goal_weight_ = w; }
    
private:
    // 代价函数组件
    float smoothnessCost(const std::vector<TrajectoryPoint>& traj) const;
    float obstacleCost(const std::vector<TrajectoryPoint>& traj) const;
    float fovCost(const std::vector<TrajectoryPoint>& traj) const;
    float goalCost(const std::vector<TrajectoryPoint>& traj, 
                   const Eigen::Vector3f& goal) const;
    
    // 总代价函数
    float totalCost(const std::vector<TrajectoryPoint>& traj,
                    const Eigen::Vector3f& goal) const;
    
    // 计算代价梯度
    void computeGradient(const std::vector<TrajectoryPoint>& traj,
                        const Eigen::Vector3f& goal,
                        std::vector<Eigen::Vector3f>& gradient);
    
    // 检查点是否在相机FOV内
    bool isPointInFOV(const Eigen::Vector3f& point, 
                      const Eigen::Vector3f& drone_pos,
                      float drone_yaw,
                      const CameraFOV& fov) const;
    
    // 生成初始轨迹（直线）
    void generateInitialTrajectory(const Eigen::Vector3f& start,
                                   const Eigen::Vector3f& goal,
                                   const Eigen::Vector3f& start_vel,
                                   std::vector<TrajectoryPoint>& traj);
    
    // 梯度优化
    bool optimizeTrajectory(std::vector<TrajectoryPoint>& traj,
                           const Eigen::Vector3f& goal);
    
    std::shared_ptr<VoxelMap> map_;
    std::vector<CameraFOV> camera_fovs_;
    std::vector<DynamicObject> dynamic_objects_;
    
    // 规划参数
    float max_velocity_;
    float max_acceleration_;
    double planning_horizon_;
    int num_segments_;
    
    // 代价权重
    float smoothness_weight_;
    float obstacle_weight_;
    float fov_weight_;
    float goal_weight_;
    
    // 无人机当前状态
    Eigen::Vector3f current_pos_;
    float current_yaw_;
};

} // namespace ego_planner

#endif // TRAJECTORY_PLANNER_H
