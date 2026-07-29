#include "trajectory_planner.h"
#include <cmath>
#include <algorithm>
#include <iostream>

namespace ego_planner {

TrajectoryPlanner::TrajectoryPlanner(std::shared_ptr<VoxelMap> map)
    : map_(map),
      max_velocity_(5.0f),
      max_acceleration_(3.0f),
      planning_horizon_(3.0),
      num_segments_(20),
      smoothness_weight_(1.0f),
      obstacle_weight_(10.0f),
      fov_weight_(5.0f),
      goal_weight_(8.0f),
      current_pos_(Eigen::Vector3f::Zero()),
      current_yaw_(0.0f) {
    
    std::cout << "[TrajectoryPlanner] Initialized with " << num_segments_ 
              << " segments, horizon: " << planning_horizon_ << "s" << std::endl;
}

TrajectoryPlanner::~TrajectoryPlanner() {}

void TrajectoryPlanner::setCameraFOVs(const std::vector<CameraFOV>& fovs) {
    camera_fovs_ = fovs;
    std::cout << "[TrajectoryPlanner] Set " << camera_fovs_.size() 
              << " camera FOVs" << std::endl;
}

void TrajectoryPlanner::updateDynamicObjects(const std::vector<DynamicObject>& objects) {
    dynamic_objects_ = objects;
}

bool TrajectoryPlanner::plan(const Eigen::VectorXf& start_state,
                             const Eigen::Vector3f& goal_pos,
                             std::vector<TrajectoryPoint>& trajectory) {
    if (start_state.size() < 6) {
        std::cerr << "[TrajectoryPlanner] Invalid start state size" << std::endl;
        return false;
    }
    
    Eigen::Vector3f start_pos(start_state(0), start_state(1), start_state(2));
    Eigen::Vector3f start_vel(start_state(3), start_state(4), start_state(5));
    
    current_pos_ = start_pos;
    
    // 更新ESDF地图
    map_->updateESDF();
    
    // 生成初始轨迹
    generateInitialTrajectory(start_pos, goal_pos, start_vel, trajectory);
    
    // 梯度优化
    bool success = optimizeTrajectory(trajectory, goal_pos);
    
    if (!success) {
        std::cerr << "[TrajectoryPlanner] Optimization failed" << std::endl;
        return false;
    }
    
    std::cout << "[TrajectoryPlanner] Planning successful, trajectory points: " 
              << trajectory.size() << std::endl;
    
    return true;
}

void TrajectoryPlanner::generateInitialTrajectory(const Eigen::Vector3f& start,
                                                  const Eigen::Vector3f& goal,
                                                  const Eigen::Vector3f& start_vel,
                                                  std::vector<TrajectoryPoint>& traj) {
    traj.clear();
    
    double dt = planning_horizon_ / num_segments_;
    
    for (int i = 0; i <= num_segments_; ++i) {
        TrajectoryPoint point;
        double t = i * dt;
        double alpha = t / planning_horizon_;
        
        // 三次多项式插值位置
        point.position = start + (goal - start) * static_cast<float>(alpha);
        
        // 速度（恒定）
        point.velocity = start_vel;
        
        // 加速度（零）
        point.acceleration = Eigen::Vector3f::Zero();
        
        // 时间
        point.time = t;
        
        // Yaw（简单朝向目标）
        Eigen::Vector3f to_goal = goal - start;
        if (to_goal.norm() > 0.01f) {
            point.yaw = std::atan2(to_goal.y(), to_goal.x());
        } else {
            point.yaw = current_yaw_;
        }
        point.yaw_rate = 0.0f;
        
        traj.push_back(point);
    }
}

float TrajectoryPlanner::smoothnessCost(const std::vector<TrajectoryPoint>& traj) const {
    if (traj.size() < 3) return 0.0f;
    
    float cost = 0.0f;
    
    for (size_t i = 1; i < traj.size() - 1; ++i) {
        // 速度平滑性
        Eigen::Vector3f dv = traj[i].velocity - traj[i-1].velocity;
        cost += dv.squaredNorm();
        
        // 加速度平滑性
        Eigen::Vector3f da = traj[i].acceleration - traj[i-1].acceleration;
        cost += da.squaredNorm() * 0.5f;
    }
    
    return cost;
}

float TrajectoryPlanner::obstacleCost(const std::vector<TrajectoryPoint>& traj) const {
    float cost = 0.0f;
    float safe_distance = 1.0f;  // 安全距离
    
    for (const auto& point : traj) {
        float dist = map_->getDistance(point.position);
        
        if (dist < 0 || dist > map_->getResolution() * 10) {
            // 地图外或太远，给予中等惩罚
            cost += 1.0f;
        } else if (dist < safe_distance) {
            // 距离过近，指数级惩罚
            float penalty = std::exp(-2.0f * dist / safe_distance);
            cost += penalty * 10.0f;
        }
    }
    
    return cost;
}

bool TrajectoryPlanner::isPointInFOV(const Eigen::Vector3f& point,
                                     const Eigen::Vector3f& drone_pos,
                                     float drone_yaw,
                                     const CameraFOV& fov) const {
    // 将点转换到机体坐标系
    Eigen::Vector3f rel_point = point - drone_pos;
    
    // 旋转到机体坐标系（考虑yaw）
    float cos_yaw = std::cos(drone_yaw);
    float sin_yaw = std::sin(drone_yaw);
    Eigen::Matrix3f rot;
    rot << cos_yaw, sin_yaw, 0,
           -sin_yaw, cos_yaw, 0,
           0, 0, 1;
    
    Eigen::Vector3f body_point = rot * rel_point;
    
    // 检查距离范围
    float dist = body_point.norm();
    if (dist < fov.near_plane || dist > fov.far_plane) {
        return false;
    }
    
    // 计算角度
    float horizontal_angle = std::atan2(body_point.y(), body_point.x());
    float vertical_angle = std::atan2(body_point.z(), 
                                      std::sqrt(body_point.x() * body_point.x() + 
                                               body_point.y() * body_point.y()));
    
    // 检查是否在FOV范围内
    if (std::abs(horizontal_angle) > fov.h_fov / 2.0f) {
        return false;
    }
    if (std::abs(vertical_angle) > fov.v_fov / 2.0f) {
        return false;
    }
    
    return true;
}

float TrajectoryPlanner::fovCost(const std::vector<TrajectoryPoint>& traj) const {
    if (camera_fovs_.empty()) return 0.0f;
    if (dynamic_objects_.empty()) return 0.0f;
    
    float cost = 0.0f;
    
    for (const auto& point : traj) {
        // 对每个动态目标，检查是否至少在一个相机FOV内
        for (const auto& obj : dynamic_objects_) {
            // 预测目标在轨迹点时刻的位置
            double time_since_obs = point.time;
            Eigen::Vector3f predicted_obj_pos = obj.predictPosition(time_since_obs);
            
            bool visible = false;
            for (const auto& fov : camera_fovs_) {
                if (isPointInFOV(predicted_obj_pos, point.position, point.yaw, fov)) {
                    visible = true;
                    break;
                }
            }
            
            if (!visible) {
                // 不可见时增加惩罚
                cost += (1.0f - obj.confidence) * 5.0f;
            }
        }
    }
    
    return cost;
}

float TrajectoryPlanner::goalCost(const std::vector<TrajectoryPoint>& traj,
                                  const Eigen::Vector3f& goal) const {
    if (traj.empty()) return 0.0f;
    
    const auto& last_point = traj.back();
    float dist_to_goal = (last_point.position - goal).norm();
    
    return dist_to_goal * dist_to_goal;
}

float TrajectoryPlanner::totalCost(const std::vector<TrajectoryPoint>& traj,
                                   const Eigen::Vector3f& goal) const {
    float cost = smoothness_weight_ * smoothnessCost(traj) +
                 obstacle_weight_ * obstacleCost(traj) +
                 fov_weight_ * fovCost(traj) +
                 goal_weight_ * goalCost(traj, goal);
    
    return cost;
}

void TrajectoryPlanner::computeGradient(const std::vector<TrajectoryPoint>& traj,
                                        const Eigen::Vector3f& goal,
                                        std::vector<Eigen::Vector3f>& gradient) {
    gradient.resize(traj.size());
    
    float eps = 0.1f;  // 数值微分步长
    
    for (size_t i = 0; i < traj.size(); ++i) {
        Eigen::Vector3f grad(0, 0, 0);
        
        // 对x, y, z分别计算梯度
        for (int d = 0; d < 3; ++d) {
            std::vector<TrajectoryPoint> traj_plus = traj;
            std::vector<TrajectoryPoint> traj_minus = traj;
            
            traj_plus[i].position(d) += eps;
            traj_minus[i].position(d) -= eps;
            
            float cost_plus = totalCost(traj_plus, goal);
            float cost_minus = totalCost(traj_minus, goal);
            
            grad(d) = (cost_plus - cost_minus) / (2 * eps);
        }
        
        gradient[i] = grad;
    }
}

bool TrajectoryPlanner::optimizeTrajectory(std::vector<TrajectoryPoint>& traj,
                                           const Eigen::Vector3f& goal) {
    const int max_iterations = 100;
    const float learning_rate = 0.1f;
    const float convergence_threshold = 1e-4f;
    
    float prev_cost = totalCost(traj, goal);
    
    for (int iter = 0; iter < max_iterations; ++iter) {
        // 计算梯度
        std::vector<Eigen::Vector3f> gradient;
        computeGradient(traj, goal, gradient);
        
        // 梯度下降更新
        for (size_t i = 0; i < traj.size(); ++i) {
            // 仅更新中间点（起点和终点固定）
            if (i == 0 || i == traj.size() - 1) continue;
            
            traj[i].position -= learning_rate * gradient[i];
            
            // 速度约束
            if (i > 0) {
                double dt = traj[i].time - traj[i-1].time;
                if (dt > 1e-6) {
                    traj[i].velocity = (traj[i].position - traj[i-1].position) / static_cast<float>(dt);
                    
                    // 限制最大速度
                    if (traj[i].velocity.norm() > max_velocity_) {
                        traj[i].velocity.normalize();
                        traj[i].velocity *= max_velocity_;
                    }
                }
            }
        }
        
        // 重新计算速度和加速度
        for (size_t i = 1; i < traj.size(); ++i) {
            double dt = traj[i].time - traj[i-1].time;
            if (dt > 1e-6) {
                traj[i].velocity = (traj[i].position - traj[i-1].position) / static_cast<float>(dt);
                
                if (i > 1) {
                    double dt_prev = traj[i-1].time - traj[i-2].time;
                    if (dt_prev > 1e-6) {
                        Eigen::Vector3f prev_vel = (traj[i-1].position - traj[i-2].position) / static_cast<float>(dt_prev);
                        traj[i].acceleration = (traj[i].velocity - prev_vel) / static_cast<float>(dt);
                        
                        // 限制最大加速度
                        if (traj[i].acceleration.norm() > max_acceleration_) {
                            traj[i].acceleration.normalize();
                            traj[i].acceleration *= max_acceleration_;
                        }
                    }
                }
            }
        }
        
        // 检查收敛
        float current_cost = totalCost(traj, goal);
        float cost_change = std::abs(prev_cost - current_cost);
        
        if (cost_change < convergence_threshold) {
            std::cout << "[TrajectoryPlanner] Converged at iteration " << iter 
                      << ", cost: " << current_cost << std::endl;
            return true;
        }
        
        prev_cost = current_cost;
    }
    
    std::cout << "[TrajectoryPlanner] Reached max iterations" << std::endl;
    return true;  // 即使未完全收敛也返回结果
}

} // namespace ego_planner
