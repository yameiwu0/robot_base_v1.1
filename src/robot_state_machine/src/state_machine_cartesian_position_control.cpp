#include "robot_state_machine.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <vector>

// ============================================
// 笛卡尔位置控制模块 (基于线性插值 + IK + TOTG)
// ============================================

void StateMachine::cartesian_position_action_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
    if (current_mode_ != CARTESIAN)
        return;

    // Validate array size - 接收速度指令 [vx, vy, vz, wx, wy, wz] (沿基坐标系方向)
    if (msg->data.size() != 6)
    {
        RCLCPP_ERROR(this->get_logger(), "Cartesian position action requires 6 values [vx,vy,vz,wx,wy,wz] (velocity in base frame), got %zu", msg->data.size());
        return;
    }

    // 检查是否正在执行规划
    if (planning_in_progress_.load())
    {
        RCLCPP_WARN(this->get_logger(), "Previous planning still in progress, ignoring new command");
        return;
    }

    // 获取当前位姿作为起点（基坐标系）
    geometry_msgs::msg::Pose start_pose = kinematics_->get_current_pose();
    
    // 速度指令（沿基坐标系方向）
    double vx = msg->data[0];  // m/s
    double vy = msg->data[1];  // m/s
    double vz = msg->data[2];  // m/s
    double wx = msg->data[3];  // rad/s
    double wy = msg->data[4];  // rad/s
    double wz = msg->data[5];  // rad/s
    
    // 计算积分时间（根据速度大小确定合理的运动时间）
    // 使用最大速度分量来确定时间，确保运动平滑
    double max_linear_vel = std::max({std::abs(vx), std::abs(vy), std::abs(vz)});
    double max_angular_vel = std::max({std::abs(wx), std::abs(wy), std::abs(wz)});
    
    // 默认积分时间：如果速度很小，使用固定时间；否则根据速度计算
    double dt = 0.1;  // 默认0.1秒
    if (max_linear_vel > 0.01 || max_angular_vel > 0.01) {
        // 根据速度计算合理的时间（假设最大位移0.1m或最大角度0.1rad）
        double time_from_linear = (max_linear_vel > 0.01) ? (0.1 / max_linear_vel) : dt;
        double time_from_angular = (max_angular_vel > 0.01) ? (0.1 / max_angular_vel) : dt;
        dt = std::min({time_from_linear, time_from_angular, 5.0});  // 限制最大时间为5秒
        dt = std::max(dt, 0.1);  // 最小时间0.1秒
    }
    
    // 构建目标位姿（通过速度积分）
    geometry_msgs::msg::Pose target_pose;
    
    // 线性位置积分（基坐标系）
    target_pose.position.x = start_pose.position.x + vx * dt;
    target_pose.position.y = start_pose.position.y + vy * dt;
    target_pose.position.z = start_pose.position.z + vz * dt;
    
    // 角速度积分（基坐标系）
    tf2::Quaternion q_start;
    tf2::fromMsg(start_pose.orientation, q_start);
    q_start.normalize();
    
    // 角速度转四元数增量：dq = 0.5 * dt * [wx, wy, wz, 0] * q
    tf2::Quaternion w_quat(wx * dt * 0.5,
                           wy * dt * 0.5,
                           wz * dt * 0.5,
                           0.0);
    tf2::Quaternion q_delta = w_quat * q_start;
    tf2::Quaternion q_target = q_start + q_delta;
    q_target.normalize();
    target_pose.orientation = tf2::toMsg(q_target);

    RCLCPP_INFO(this->get_logger(), 
        "✓ Velocity command received (base frame): linear[%.3f, %.3f, %.3f] m/s, angular[%.3f, %.3f, %.3f] rad/s",
        vx, vy, vz, wx, wy, wz);
    RCLCPP_INFO(this->get_logger(), 
        "✓ Target pose (after integration, dt=%.3f s): position[%.3f, %.3f, %.3f]",
        dt, target_pose.position.x, target_pose.position.y, target_pose.position.z);

    // 在后台线程中执行轨迹生成和执行
    planning_in_progress_.store(true);
    std::thread([this, start_pose, target_pose]() {
        cartesian_position_thread(start_pose, target_pose);
        planning_in_progress_.store(false);
    }).detach();
}

void StateMachine::cartesian_position_thread(const geometry_msgs::msg::Pose& start_pose, const geometry_msgs::msg::Pose& target_pose)
{
    /* ========================================
     * 基于线性插值 + IK + TOTG 的笛卡尔位置控制
     * 关键特性：
     * - 对起点到终点进行笛卡尔线性插值（步长0.01m）
     * - 对每个插值点计算逆解
     * - 通过TOTG生成时间最优轨迹
     * - 执行轨迹
     * ======================================== */

    RCLCPP_INFO(this->get_logger(), "Cartesian position planning started...");

    /* ===============================
     * 1. 计算起点到终点的距离
     * =============================== */
    double dx = target_pose.position.x - start_pose.position.x;
    double dy = target_pose.position.y - start_pose.position.y;
    double dz = target_pose.position.z - start_pose.position.z;
    double linear_distance = std::sqrt(dx*dx + dy*dy + dz*dz);
    
    // 计算姿态插值所需的步数（使用线性距离）
    const double step_size = 0.01;  // 0.01m步长
    int num_steps = static_cast<int>(std::ceil(linear_distance / step_size));
    if (num_steps < 2) num_steps = 2;  // 至少2个点（起点和终点）
    
    RCLCPP_INFO(this->get_logger(), "Linear distance: %.3f m, Number of interpolation steps: %d", linear_distance, num_steps);

    /* ===============================
     * 2. 笛卡尔线性插值生成路点
     * =============================== */
    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.reserve(num_steps);
    
    tf2::Quaternion q_start, q_target;
    tf2::fromMsg(start_pose.orientation, q_start);
    tf2::fromMsg(target_pose.orientation, q_target);
    q_start.normalize();
    q_target.normalize();
    
    for (int i = 0; i < num_steps; ++i)
    {
        double alpha = static_cast<double>(i) / (num_steps - 1);  // 0.0 到 1.0
        
        geometry_msgs::msg::Pose waypoint;
        
        // 线性位置插值
        waypoint.position.x = start_pose.position.x + alpha * dx;
        waypoint.position.y = start_pose.position.y + alpha * dy;
        waypoint.position.z = start_pose.position.z + alpha * dz;
        
        // 四元数球面线性插值（SLERP）
        tf2::Quaternion q_interp = q_start.slerp(q_target, alpha);
        q_interp.normalize();
        waypoint.orientation = tf2::toMsg(q_interp);
        
        waypoints.push_back(waypoint);
    }

    RCLCPP_INFO(this->get_logger(), "Generated %zu waypoints", waypoints.size());

    /* ===============================
     * 3. 对每个路点计算逆解
     * =============================== */
    std::vector<std::vector<double>> joint_waypoints;
    joint_waypoints.reserve(waypoints.size());
    
    // 获取当前关节位置作为种子值
    std::vector<double> seed_joints;
    if (latest_joint_states_ && latest_joint_states_->position.size() == 6)
    {
        seed_joints = latest_joint_states_->position;
    }
    else
    {
        RCLCPP_WARN(this->get_logger(), "No joint states available, using zero seed");
        seed_joints = std::vector<double>(6, 0.0);
    }
    
    const auto& joint_names = kinematics_->get_joint_names();
    const auto& joint_limits = kinematics_->get_joint_limits();
    
    // 获取当前关节速度作为起点速度
    std::vector<double> start_joint_velocities(joint_names.size(), 0.0);
    if (latest_joint_states_ && latest_joint_states_->velocity.size() == 6)
    {
        start_joint_velocities = latest_joint_states_->velocity;
        RCLCPP_INFO(this->get_logger(), 
            "✓ Using current joint velocities as start velocities: [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f] rad/s",
            start_joint_velocities[0], start_joint_velocities[1], start_joint_velocities[2],
            start_joint_velocities[3], start_joint_velocities[4], start_joint_velocities[5]);
    }
    else
    {
        RCLCPP_WARN(this->get_logger(), "No joint velocities available, using zero start velocities");
    }
    
    for (size_t i = 0; i < waypoints.size(); ++i)
    {
        std::vector<double> joint_positions;
        
        // 使用前一个成功计算的关节位置作为种子（如果可用）
        if (!joint_waypoints.empty())
        {
            seed_joints = joint_waypoints.back();
        }
        
        // 计算逆解
        if (!kinematics_->computeIK(waypoints[i], seed_joints, joint_positions))
        {
            // ✅ IK失败 → 立即停止规划并发送停止信号
            RCLCPP_ERROR(this->get_logger(), "IK failed for waypoint %zu/%zu, stopping planning and sending stop command", 
                        i+1, waypoints.size());
            
            // 获取重力补偿力矩并发送停止信号
            std::vector<double> gravity_efforts;
            if (latest_joint_states_ && latest_joint_states_->effort.size() == 6)
            {
                gravity_efforts = latest_joint_states_->effort;
            }
            else
            {
                gravity_efforts = std::vector<double>(6, 0.0);
            }
            
            stopCartesianMotion(gravity_efforts, "IK failed for waypoint " + std::to_string(i+1));
            return;  // 直接返回，停止规划
        }
        
        // 关节限位检查
        bool is_valid = true;
        for (size_t j = 0; j < joint_positions.size() && j < joint_names.size(); ++j)
        {
            auto it = joint_limits.find(joint_names[j]);
            if (it != joint_limits.end())
            {
                double min_pos = it->second.first;
                double max_pos = it->second.second;
                
                if (joint_positions[j] < min_pos)
                {
                    joint_positions[j] = min_pos;
                    is_valid = false;
                }
                else if (joint_positions[j] > max_pos)
                {
                    joint_positions[j] = max_pos;
                    is_valid = false;
                }
            }
        }
        
        if (!is_valid)
        {
            RCLCPP_WARN(this->get_logger(), "Joint limit reached for waypoint %zu", i+1);
        }
        
        joint_waypoints.push_back(joint_positions);
    }
    
    RCLCPP_INFO(this->get_logger(), "Computed IK for %zu waypoints", joint_waypoints.size());

    /* ===============================
     * 4. 创建关节空间轨迹并发布（TOTG将在robot_control中应用）
     * =============================== */
    // 创建轨迹消息
    trajectory_msgs::msg::JointTrajectory trajectory;
    trajectory.joint_names = joint_names;
    trajectory.points.clear();
    trajectory.points.reserve(joint_waypoints.size());
    
    // 设置每个轨迹点（时间戳将在TOTG中设置）
    for (size_t i = 0; i < joint_waypoints.size(); ++i)
    {
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions = joint_waypoints[i];
        point.velocities.resize(joint_waypoints[i].size(), 0.0);
        point.accelerations.resize(joint_waypoints[i].size(), 0.0);
        point.effort.resize(joint_waypoints[i].size(), 0.0);
        
        // ✅ 第一个点（起点）使用当前机械臂速度
        if (i == 0 && !start_joint_velocities.empty() && start_joint_velocities.size() == joint_waypoints[i].size())
        {
            point.velocities = start_joint_velocities;
        }
        
        // 时间戳将在TOTG中设置，这里先设置为0
        point.time_from_start.sec = 0;
        point.time_from_start.nanosec = 0;
        trajectory.points.push_back(point);
    }
    
    RCLCPP_INFO(this->get_logger(), "Created trajectory with %zu waypoints, publishing to /raw_joint_trajectory", 
                trajectory.points.size());
    
    /* ===============================
     * 5. 发布轨迹（TOTG将在robot_control中自动应用）
     * =============================== */
    if (raw_traj_pub_)
    {
        raw_traj_pub_->publish(trajectory);
        RCLCPP_INFO(this->get_logger(), "Trajectory published successfully");
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(), "raw_traj_pub_ is not initialized");
    }
}
