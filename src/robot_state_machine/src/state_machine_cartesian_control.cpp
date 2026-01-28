#include "robot_state_machine.hpp"
#include <Eigen/Dense>
#include <Eigen/SVD>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <cstdio>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// ============================================
// 笛卡尔控制模块 (CARTESIAN mode)
// ============================================

/**
 * @brief 获取最新的重力补偿力矩（用于停止场景）
 * @param current_gravity_efforts 当前循环开始时获取的重力矩（作为后备）
 * @return 优先使用gravity_torque topic的重力矩，否则使用传入的后备值（应用1.1倍保守系数）
 */
std::vector<double> StateMachine::getLatestGravityEfforts(const std::vector<double>& current_gravity_efforts) const
{
    std::vector<double> latest_efforts;
    
    // 优先使用从gravity_torque topic接收的重力补偿力矩
    {
        std::lock_guard<std::mutex> lock(gravity_torque_mutex_);
        if (latest_gravity_torque_.size() == 6)
        {
            latest_efforts = latest_gravity_torque_;
            // 应用1.1倍保守系数，确保有足够的重力补偿
            //for (auto& effort : latest_efforts) {
            //    effort *= 1.0;
            //}
            return latest_efforts;
        }
    }
    
    // 如果没有gravity_torque数据，使用传入的后备值并应用1.1倍
    latest_efforts = current_gravity_efforts;
    for (auto& effort : latest_efforts) {
        effort *= 1.1;
    }
    
    return latest_efforts;
}

void StateMachine::stopCartesianMotion(const std::vector<double>& gravity_efforts, const std::string& reason)
{
    // 获取最新的重力补偿力矩
    std::vector<double> current_gravity_efforts = getLatestGravityEfforts(gravity_efforts);    
    // 发送零速度命令（保持重力补偿）
    std::vector<double> zero(6, 0.0);
    auto motor_control_msg = kinematics_->generate_joint_velocity_command(zero, current_gravity_efforts);
    motor_msg_pub->publish(motor_control_msg);
    
    // 发布停止原因和warn_reach_limit标志
    if (!reason.empty())
    {
        // 使用 RCLCPP_WARN 而不是 THROTTLE，确保每次停止都能看到原因
        RCLCPP_WARN(
            this->get_logger(),
            "Stopping Cartesian motion: %s", reason.c_str());
        
        // 发布warn_reach_limit标志，通知joystick_control设置frame.limit_warn |= WARN_REACH_LIMIT
        std_msgs::msg::Bool warn_msg;
        warn_msg.data = true;
        warn_reach_limit_pub_->publish(warn_msg);
    }
    else
    {
        // 如果没有停止原因，清除warn_reach_limit标志
        std_msgs::msg::Bool warn_msg;
        warn_msg.data = false;
        warn_reach_limit_pub_->publish(warn_msg);
    }
}

void StateMachine::angular_vel_callback(const std_msgs::msg::Float64MultiArray vel_msg)
{
    if (current_mode_ != CARTESIAN)
        return;
    std::lock_guard<std::mutex> lock(velocities_mutex_);
    velocities = vel_msg.data;
}

void StateMachine::cartesian_move_thread()
{
    /* ========================================
     * 实时控制循环（基于 cartesian_velocity_controller.cpp 的 control_loop 算法）
     * 关键特性：
     * - 每周期重新计算 Jacobian（机器人动态更新）
     * - 命令 latch（缓存最新 Twist）
     * - 100ms 超时保护
     * - 奇异值检测和缩放
     * - 关节限位检查
     * - 方向一致性检验
     * ======================================== */

    cartesian_thread_running_ = true;
    std::vector<double> gravity_efforts;
    RCLCPP_INFO(this->get_logger(), "Cartesian move thread started...");

    // 打开文件记录速度指令
    std::ofstream velocity_log("cartesian_velocity_commands.txt", std::ios::out);
    if (!velocity_log.is_open())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to open cartesian_velocity_commands.txt for writing!");
    }
    else
    {
        velocity_log << "# Timestamp(sec), Joint1, Joint2, Joint3, Joint4, Joint5, Joint6 (rad/s)\n";
    }

    rclcpp::Rate rate(100);  // 100Hz (10ms周期，与 cartesian_velocity_controller 一致)
    while (!stop_cartesian_thread_)
    {
        if (!latest_joint_states_)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "No joint_states received yet.");
            rate.sleep();
            continue;
        }

        /* ===============================
         * 0. 获取重力补偿力矩（每周期更新，从gravity_torque topic获取）
         * =============================== */
        {
            std::lock_guard<std::mutex> lock(gravity_torque_mutex_);
            if (latest_gravity_torque_.size() == 6)
            {
                gravity_efforts = latest_gravity_torque_;
            }
            else
            {
                gravity_efforts = std::vector<double>(6, 0.0);
            }
        }

        /* ===============================
         * 1. 获取最新的 Twist 命令（带超时检查）
         * =============================== */
        geometry_msgs::msg::Twist cmd;
        {
            std::lock_guard<std::mutex> lock(cartesian_mutex_);
            // ✅ 使用 steady_clock 进行超时检查（单调时间，不受 use_sim_time 影响）
            auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_twist_time_).count() > 100)
            {
                // 命令超时 → 紧急停止
                stopCartesianMotion(gravity_efforts, "Command timeout (>100ms)");
                rate.sleep();
                stop_cartesian_thread_ = true;
                cartesian_thread_running_ = false;
                break;
            }
            cmd = last_twist_;
        }

        /* ===============================
         * 2. Joint state (每周期读取)
         * =============================== */
        std::vector<double> joint_positions = latest_joint_states_->position;
        const auto& joint_names = kinematics_->get_joint_names();
        const auto& joint_limits = kinematics_->get_joint_limits();

        if (joint_positions.empty() || joint_names.empty() || joint_positions.size() != 6)
        {
            rate.sleep();
            continue;
        }

        /* ===============================
         * 3. Jacobian (每周期重新计算) ✨ 关键
         * =============================== */
        // 将关节位置转换为 KDL::JntArray
        KDL::JntArray kdl_joint_positions(joint_positions.size());
        for (size_t i = 0; i < joint_positions.size(); ++i)
        {
            kdl_joint_positions(i) = joint_positions[i];
        }

        KDL::Jacobian J_kdl;
        if (!kinematics_->computeJacobian(kdl_joint_positions, J_kdl))
        {
            stopCartesianMotion(gravity_efforts, "Failed to compute Jacobian");
            rate.sleep();
            cartesian_thread_running_ = false;
            break;
        }

        // 转换为 Eigen 矩阵
        Eigen::MatrixXd J = kdl_utils::toEigen(J_kdl);

        if (J.rows() == 0 || J.cols() == 0 || J.hasNaN())
        {
            stopCartesianMotion(gravity_efforts, "Invalid Jacobian matrix");
            rate.sleep();
            cartesian_thread_running_ = false;
            break;
        }

        /* ===============================
         * 4. Cartesian velocity (STRICT)
         * =============================== */
        // 注意：KDL Jacobian 的坐标系定义：
        // - 前3行（线速度）：相对于基坐标系（base frame）
        // - 后3行（角速度）：相对于末端执行器坐标系（end-effector frame）
        // 因此：
        // - cmd.linear 应该在基坐标系下定义（沿基坐标系的 x, y, z 轴平移）
        // - cmd.angular 输入假设是相对于工具（夹爪）坐标系的，需要转换到末端坐标系
        
        Eigen::Vector3d v_linear(
            cmd.linear.x,   // 基坐标系 X 方向线速度
            cmd.linear.y,   // 基坐标系 Y 方向线速度
            cmd.linear.z);  // 基坐标系 Z 方向线速度

        // 直接使用 StateMachine 的 tcp_offset 成员变量（无需通过 kinematics_ 获取）
        // 将速度从工具坐标系转换到末端坐标系
        // 注意：当TCP不在末端中心时，位置偏移会影响速度转换
        
        // 工具坐标系下的线速度和角速度
        Eigen::Vector3d v_linear_tool(
            cmd.linear.x,   // 工具坐标系 X 方向线速度
            cmd.linear.y,   // 工具坐标系 Y 方向线速度
            cmd.linear.z);  // 工具坐标系 Z 方向线速度
        
        Eigen::Vector3d v_angular_tool(
            cmd.angular.x,  // 工具坐标系 X 轴角速度（绕工具 x 轴旋转）
            cmd.angular.y,  // 工具坐标系 Y 轴角速度（绕工具 y 轴旋转）
            cmd.angular.z); // 工具坐标系 Z 轴角速度（绕工具 z 轴旋转）
        
        // 从TCP偏移提取旋转矩阵和位置偏移
        tf2::Quaternion q_tcp;
        tf2::fromMsg(tcp_offset.orientation, q_tcp);
        q_tcp.normalize();
        
        // 获取工具坐标系到末端坐标系的旋转矩阵
        // TCP偏移表示：T_tool = T_ee * T_tcp，所以工具相对于末端的旋转就是 tcp_offset.orientation
        tf2::Matrix3x3 R_tool_to_ee(q_tcp);
        
        // TCP位置偏移（工具中心相对于末端中心的位置）
        tf2::Vector3 p_tcp(
            tcp_offset.position.x,
            tcp_offset.position.y,
            tcp_offset.position.z);
        
        // 将角速度从工具坐标系转换到末端坐标系
        // w_ee = R_tool_to_ee * w_tool
        tf2::Vector3 w_tool(v_angular_tool(0), v_angular_tool(1), v_angular_tool(2));
        tf2::Vector3 w_ee = R_tool_to_ee * w_tool;
        
        // 将线速度从工具坐标系转换到末端坐标系
        // 需要考虑位置偏移的影响：v_ee = R_tool_to_ee * (v_tool + w_tool × p_tcp)
        // 其中 w_tool × p_tcp 是角速度在位置偏移处产生的额外线速度（在工具坐标系下计算）
        tf2::Vector3 v_tool(v_linear_tool(0), v_linear_tool(1), v_linear_tool(2));
        
        // 计算角速度在位置偏移处产生的额外线速度（在工具坐标系下）
        // 当工具中心点不在末端中心时，工具坐标系下的角速度会产生额外的线速度
        tf2::Vector3 w_cross_p = w_tool.cross(p_tcp);  // 在工具坐标系下计算叉积
        
        // 工具坐标系下的总线速度 = 原始线速度 + 角速度产生的额外线速度
        tf2::Vector3 v_tool_total = v_tool + w_cross_p;
        
        // 转换到末端坐标系
        tf2::Vector3 v_ee = R_tool_to_ee * v_tool_total;
        
        Eigen::Vector3d v_angular(
            w_ee.x(),  // 末端坐标系 X 轴角速度（已从工具坐标系转换）
            w_ee.y(),  // 末端坐标系 Y 轴角速度
            w_ee.z()); // 末端坐标系 Z 轴角速度

        // 使用完整 6D Jacobian（6×n）：3个线速度 + 3个角速度
        Eigen::MatrixXd J_task = J;
        Eigen::VectorXd v_task(6);
        v_task << v_linear(0), v_linear(1), v_linear(2),
                  v_angular(0), v_angular(1), v_angular(2);

        // 记录原始输入速度
        double v_task_original_norm = v_task.norm();

        if (v_task.norm() < 1e-8)
        {
            stopCartesianMotion(gravity_efforts, "Velocity command too small");
            rate.sleep();
            cartesian_thread_running_ = false;
            break;
        }

        /* ===============================
         * 5. Singularity Metric & Scaling (预防性避障版)
         * =============================== */
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(J_task);
        double sigma_min = svd.singularValues().minCoeff();

        // 定义工业级避障阈值
        const double SIGMA_SAFE = 0.03;  // 安全警告线：低于此值开始线性减速
        const double SIGMA_FATAL = 0.01; // 禁飞区边界：低于此值严禁继续深入

        double scale = 1.0;
        if (sigma_min < SIGMA_SAFE)
        {
            if (sigma_min <= SIGMA_FATAL)
            {
                scale = 0.05; // 给一个极小的保底值，配合后面的拦截逻辑
            }
            else
            {
                // 平滑减速：在 SAFE 和 FATAL 之间线性减速
                scale = (sigma_min - SIGMA_FATAL) / (SIGMA_SAFE - SIGMA_FATAL);
                // 使用平方律让减速更果断（可选）
                scale = std::pow(scale, 2); 
            }
        }

        // 记录缩放前的状态
        double v_task_before_scale_norm = v_task.norm();        
        v_task *= scale;  // 应用缩速
        double v_task_after_scale_norm = v_task.norm();

        // 打印速度跳变诊断信息
        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "v_task诊断: original_norm=%.4f, before_scale_norm=%.4f, scale=%.4f, sigma_min=%.6f, after_scale_norm=%.4f",
            v_task_original_norm, v_task_before_scale_norm, scale, sigma_min, v_task_after_scale_norm);

        /* ===============================
         * 6. Joint limits & limits info
         * =============================== */
        const int dof = J.cols();

        Eigen::VectorXd q_current =
            Eigen::Map<Eigen::VectorXd>(
                joint_positions.data(), joint_positions.size());

        Eigen::VectorXd qd_max(dof);
        Eigen::VectorXd q_min_pos(dof), q_max_pos(dof);

        for (int i = 0; i < dof && i < static_cast<int>(joint_names.size()); ++i)
        {
            auto it = joint_limits.find(joint_names[i]);
            if (it != joint_limits.end())
            {
                q_min_pos(i) = it->second.first;
                q_max_pos(i) = it->second.second;
            }
            else
            {
                RCLCPP_WARN(this->get_logger(), "Joint %s (idx=%d) not found in joint_limits", joint_names[i].c_str(), i);
            }
            // 默认速度限制（可以根据需要从配置读取）
            qd_max(i) = 2.62;  // rad/
        }

        /* ===============================
         * 7. 6D 笛卡尔速度求解（位置 + 姿态）
         * =============================== */
        // 使用伪逆求解：qd = J^+ * v_task
        // 对于欠驱动系统，使用阻尼最小二乘法更稳定
        Eigen::MatrixXd J_pinv;
        double lambda = 0.01;  // 阻尼系数
        
        // 计算阻尼伪逆：(J^T * J + lambda^2 * I)^(-1) * J^T
        Eigen::MatrixXd JtJ = J_task.transpose() * J_task;
        Eigen::MatrixXd I = Eigen::MatrixXd::Identity(JtJ.rows(), JtJ.cols());
        J_pinv = (JtJ + lambda * lambda * I).inverse() * J_task.transpose();
        
        Eigen::VectorXd qd = J_pinv * v_task;
        
        // 应用关节速度限制和位置限位检查
        for (int i = 0; i < qd.size() && i < static_cast<int>(joint_names.size()); ++i)
        {
            auto it = joint_limits.find(joint_names[i]);
            if (it != joint_limits.end())
            {
                // 检查关节位置和限位
                double pos = joint_positions[i];
                double min_pos = it->second.first;
                double max_pos = it->second.second;
                
                // ✅ 首先检查是否已经超出限位（紧急情况）
                if (pos < min_pos)
                {
                    // 已经超出下限：只允许正向速度（回到限位内）
                    if (qd(i) < 0)
                    {
                        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                           "Joint %s (idx=%d) exceeded lower limit: pos=%.3f < min=%.3f, blocking negative velocity",
                                           joint_names[i].c_str(), i, pos, min_pos);
                        qd(i) = 0.0;
                    }
                    // 如果速度是正向，允许继续（回到限位内）
                }
                else if (pos > max_pos)
                {
                    // 已经超出上限：只允许负向速度（回到限位内）
                    if (qd(i) > 0)
                    {
                        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                           "Joint %s (idx=%d) exceeded upper limit: pos=%.3f > max=%.3f, blocking positive velocity",
                                           joint_names[i].c_str(), i, pos, max_pos);
                        qd(i) = 0.0;
                    }
                    // 如果速度是负向，允许继续（回到限位内）
                }
                // ✅ 然后检查是否接近限位（预防性保护）
                else if (pos < min_pos + 0.1 && qd(i) < 0)
                {
                    // 接近下限且速度方向会进一步接近限位，则限制速度
                    qd(i) = 0.0;
                }
                else if (pos > max_pos - 0.1 && qd(i) > 0)
                {
                    // 接近上限且速度方向会进一步接近限位，则限制速度
                    qd(i) = 0.0;
                }
            }
            
            // 限制最大速度
            if (std::abs(qd(i)) > qd_max(i))
            {
                qd(i) = (qd(i) > 0) ? qd_max(i) : -qd_max(i);
            }
        }

        if (qd.size() != dof || qd.hasNaN())
        {
            stopCartesianMotion(gravity_efforts, "Joint velocity unreachable or invalid");
            rate.sleep();
            cartesian_thread_running_ = false;
            break;
        }

        /* ===============================
         * 7.5. 计算50ms后的预测点及其sigma_min
         * =============================== */
        const double prediction_dt = 0.01;  // 10ms = 0.01秒
        std::vector<double> predicted_joint_positions(joint_positions.size());
        for (size_t i = 0; i < joint_positions.size() && i < static_cast<size_t>(qd.size()); ++i)
        {
            predicted_joint_positions[i] = joint_positions[i] + qd(i) * prediction_dt;
        }
        
        // 计算50ms后预测位置的Jacobian
        KDL::JntArray kdl_predicted_joint_positions(predicted_joint_positions.size());
        for (size_t i = 0; i < predicted_joint_positions.size(); ++i)
        {
            kdl_predicted_joint_positions(i) = predicted_joint_positions[i];
        }
        
        KDL::Jacobian J_predicted_kdl;
        double predicted_sigma_min = sigma_min;  // 默认值，如果计算失败则使用当前值
        bool prediction_valid = kinematics_->computeJacobian(kdl_predicted_joint_positions, J_predicted_kdl);
        
        if (prediction_valid)
        {
            // 转换为 Eigen 矩阵
            Eigen::MatrixXd J_predicted = kdl_utils::toEigen(J_predicted_kdl);
            
            if (J_predicted.rows() > 0 && J_predicted.cols() > 0 && !J_predicted.hasNaN())
            {
                // 对预测位置的Jacobian做SVD，计算预测sigma_min
                Eigen::JacobiSVD<Eigen::MatrixXd> svd_predicted(J_predicted);
                predicted_sigma_min = svd_predicted.singularValues().minCoeff();
                
                RCLCPP_INFO_THROTTLE(
                    this->get_logger(), *this->get_clock(), 2000,
                    "50ms预测: sigma_min当前=%.6f, 预测=%.6f, 变化=%.6f",
                    sigma_min, predicted_sigma_min, predicted_sigma_min - sigma_min);
            }
            else
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                    "预测位置的Jacobian无效，使用当前sigma_min");
            }
        }
        else
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                "无法计算预测位置的Jacobian，使用当前sigma_min");
        }
        
        // 判断预测sigma_min是否比当前sigma_min大（远离奇异点）
        bool sigma_min_will_increase = (predicted_sigma_min > sigma_min);

        /* ===============================
         * 7.6. 预测与单向拦截逻辑
         * =============================== */
        // 【关键改动】：拦截往奇异区"钻"的动作
        bool entering_danger_zone = (sigma_min < SIGMA_SAFE);
        bool moving_deeper = !sigma_min_will_increase;

        if (entering_danger_zone && moving_deeper)
        {
            // 如果已经在危险边缘，且指令是继续深入，则强行置零
            qd.setZero();
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                "【避障拦截】禁止进入奇异区: sigma %.6f -> %.6f", sigma_min, predicted_sigma_min);
        }

        /* ========================================
         * 8. 动态方向一致性检验（逃生优化版）
         * ======================================== */
        Eigen::VectorXd v_reconstructed = J_task * qd;

        // 打印重建的速度向量
        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "v_reconstructed: linear=[%.4f, %.4f, %.4f] m/s, angular=[%.4f, %.4f, %.4f] rad/s, norm=%.4f",
            static_cast<double>(v_reconstructed(0)), 
            static_cast<double>(v_reconstructed(1)), 
            static_cast<double>(v_reconstructed(2)),
            static_cast<double>(v_reconstructed(3)), 
            static_cast<double>(v_reconstructed(4)), 
            static_cast<double>(v_reconstructed(5)),
            static_cast<double>(v_reconstructed.norm()));

        // 如果 qd 被拦截为 0，直接停止
        if (v_reconstructed.norm() < 1e-6)
        {
            stopCartesianMotion(gravity_efforts, "Motion blocked by avoidance logic");
            rate.sleep();
            cartesian_thread_running_ = false;
            break;
        }

        // ✅ 方向一致性检验（6D 速度空间）
        double cos_angle = v_reconstructed.normalized().dot(v_task.normalized());
        cos_angle = std::clamp(cos_angle, -1.0, 1.0);

        // 根据预测sigma_min和当前sigma_min的比较动态调整阈值
        double cos_threshold;
        if (sigma_min_will_increase)
        {
            // 情况 A：正在远离奇异点（逃生）
            // 此时哪怕方向偏了 45 度也放行，保证能"退得回来"
            cos_threshold = 0.707;  // cos(45°) = 0.707
            RCLCPP_INFO_THROTTLE(
                this->get_logger(), *this->get_clock(), 1000,
                "【逃生中】放宽阈值到0.707 (45°), sigma_min %.6f -> %.6f",
                sigma_min, predicted_sigma_min);
        }
        else
        {
            // 情况 B：正在深入或持平
            // 此时必须极其严格，防止"蹭"进奇异区
            cos_threshold = 0.999;  // 约0.8°容限
        }

        if (cos_angle < cos_threshold)
        {
            double angle_deg = std::acos(cos_angle) * 180.0 / M_PI;
            double threshold_deg = std::acos(cos_threshold) * 180.0 / M_PI;
            char reason_buf[256];
            snprintf(reason_buf, sizeof(reason_buf),
                     "Direction error: %.1f° > %.1f° (threshold, sigma_min=%.6f)",
                     angle_deg, threshold_deg, sigma_min);
            stopCartesianMotion(gravity_efforts, reason_buf);
            rate.sleep();
            cartesian_thread_running_ = false;
            break;
        }

        // ✅ 速度大小匹配度检验
        // 检查重建速度的模长是否与原始速度指令匹配
        double v_task_norm = v_task.norm();
        double v_reconstructed_norm = v_reconstructed.norm();
        RCLCPP_INFO(this->get_logger(), "v_task_norm: %.4f, v_reconstructed_norm: %.4f", v_task_norm, v_reconstructed_norm);
        
        // 如果原始速度很小，跳过大小检查（避免除零）
        if (v_task_norm > 1e-3)
        {
            // 计算速度大小比例
            double speed_ratio = v_reconstructed_norm / v_task_norm;
            
            // 如果重建速度小于原始速度的50%，认为不匹配
            // 这通常是由于关节限位、奇异点等因素导致速度被大幅缩放
            const double min_speed_ratio = 0.5;
            
            if (speed_ratio < min_speed_ratio)
            {
                char reason_buf[256];
                snprintf(reason_buf, sizeof(reason_buf),
                         "Speed magnitude mismatch: reconstructed=%.4f m/s, desired=%.4f m/s, ratio=%.2f < %.2f",
                         v_reconstructed_norm, v_task_norm, speed_ratio, min_speed_ratio);
                stopCartesianMotion(gravity_efforts, reason_buf);
                rate.sleep();
                cartesian_thread_running_ = false;
                break;
            }
        }
        /* ===============================
         * 9. 发送关节速度（重力补偿力矩已在循环开始处获取）
         * =============================== */
        std::vector<double> velocities(qd.data(), qd.data() + qd.size());
        auto motor_control_msg = kinematics_->generate_joint_velocity_command(velocities, gravity_efforts);
        motor_msg_pub->publish(motor_control_msg);

        // 记录速度指令到文件
        if (velocity_log.is_open())
        {
            auto now = this->get_clock()->now();
            double timestamp = now.seconds();
            velocity_log << std::fixed << std::setprecision(6) << timestamp << ", "
                        << velocities[0] << ", "
                        << velocities[1] << ", "
                        << velocities[2] << ", "
                        << velocities[3] << ", "
                        << velocities[4] << ", "
                        << velocities[5] << "\n";
        }

        rate.sleep();
    }

    // 检查退出原因：如果是因为 stop_cartesian_thread_ 标志，打印信息
    if (stop_cartesian_thread_)
    {
        RCLCPP_INFO(this->get_logger(), "Cartesian move thread stopped by stop flag (zero velocity command or explicit stop).");
        // 发送零速度命令（保持重力补偿）
        std::vector<double> final_gravity_efforts;
        {
            std::lock_guard<std::mutex> lock(gravity_torque_mutex_);
            if (latest_gravity_torque_.size() == 6)
            {
                final_gravity_efforts = latest_gravity_torque_;
            }
            else
            {
                final_gravity_efforts = std::vector<double>(6, 0.0);
            }
        }
        std::vector<double> zero(6, 0.0);
        auto final_motor_control_msg = kinematics_->generate_joint_velocity_command(zero, final_gravity_efforts);
        motor_msg_pub->publish(final_motor_control_msg);
        
        // 清除 warn_reach_limit 标志（正常停止，不是错误）
        std_msgs::msg::Bool warn_msg;
        warn_msg.data = false;
        warn_reach_limit_pub_->publish(warn_msg);
    }

    // 关闭文件
    if (velocity_log.is_open())
    {
        velocity_log.close();
        RCLCPP_INFO(this->get_logger(), "Velocity log file closed.");
    }

    // 确保线程状态标志被清除
    cartesian_thread_running_ = false;

    RCLCPP_INFO(this->get_logger(), "Cartesian move thread exited.");
}

void StateMachine::cartesian_action_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
    if (current_mode_ != CARTESIAN)
        return;

    // Validate array size
    if (msg->data.size() != 6)
    {
        RCLCPP_ERROR(this->get_logger(), "Cartesian action requires 6 values [vx,vy,vz,wx,wy,wz], got %zu", msg->data.size());
        return;
    }

    // ✅ Twist latch 模式：仅缓存最新命令
    // 实际的 IK / 关节速度计算在 cartesian_move_thread 中以实时频率进行
    {
        std::lock_guard<std::mutex> lock(cartesian_mutex_);
        
        // Extract velocity components
        last_twist_.linear.x = msg->data[0];
        last_twist_.linear.y = msg->data[1];
        last_twist_.linear.z = msg->data[2];
        last_twist_.angular.x = msg->data[3];
        last_twist_.angular.y = msg->data[4];
        last_twist_.angular.z = msg->data[5];
        
        // ✅ 使用 steady_clock（单调时间）确保工业级时间源一致
        last_twist_time_ = std::chrono::steady_clock::now();
    }

    // Check if all values are zero (stop command)
    bool is_zero = (std::abs(msg->data[0]) < 1e-6 && std::abs(msg->data[1]) < 1e-6 && std::abs(msg->data[2]) < 1e-6 &&
                    std::abs(msg->data[3]) < 1e-6 && std::abs(msg->data[4]) < 1e-6 && std::abs(msg->data[5]) < 1e-6);

    if (is_zero)
    {
        // Stop cartesian movement
        stop_cartesian_thread_ = true;
        RCLCPP_INFO(this->get_logger(), "Stop requesting for Cartesian move.");
    }
    else
    {
        RCLCPP_INFO(this->get_logger(), 
            "✓ Twist received: linear[%.3f, %.3f, %.3f] angular[%.3f, %.3f, %.3f]",
            msg->data[0], msg->data[1], msg->data[2],
            msg->data[3], msg->data[4], msg->data[5]);

        // Start cartesian thread if not already running
        if (!cartesian_thread_running_)
        {
            stop_cartesian_thread_ = false;
            use_tool_frame = false; // Can be made configurable if needed
            cartesian_thread_ = std::thread(&StateMachine::cartesian_move_thread, this);
            cartesian_thread_.detach();
            RCLCPP_INFO(this->get_logger(), "Cartesian move thread started");
        }
    }
}

