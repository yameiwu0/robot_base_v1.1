#include "robot_state_machine.hpp"

// ============================================
// 关节控制模块 (JOINTCONTROL mode)
// ============================================

void StateMachine::jointctrl_motor_mode(const uint8_t joint_index, const float speed)
{
    float command_speed = 0.0f;
    const auto &joint_names = kinematics_->get_joint_names();
    const auto &joint_limits = kinematics_->get_joint_limits();

    if (latest_joint_states_ && joint_index < latest_joint_states_->position.size())
    {
        const std::string &joint_name = joint_names[joint_index];
        double position = latest_joint_states_->position[joint_index];
        auto it = joint_limits.find(joint_name);
        if (it != joint_limits.end())
        {
            double lower_limit = it->second.first + 0.05236;
            double upper_limit = it->second.second - 0.05236;
            if (position < lower_limit && speed < 0.0f)
            {
                command_speed = 0.0f;
            }
            else if (position > upper_limit && speed > 0.0f)
            {
                command_speed = 0.0f;
            }
            else
            {
                command_speed = speed;
            }
        }
    }

    auto motor_control_msg = kinematics_->generate_joint_velocity_command(joint_index, command_speed);
    motor_msg_pub->publish(motor_control_msg);

    RCLCPP_INFO(this->get_logger(), "Joint %d speed command: %.3f", joint_index + 1, command_speed);
}

void StateMachine::jointctrl_thread()
{
    jointctrl_thread_running_ = true;
    std::vector<double> gravity_efforts;
    RCLCPP_INFO(this->get_logger(), "Joint control thread started...");

    rclcpp::Rate rate(100);  // 100Hz (10ms周期，与 cartesian_move_thread 一致)

    while (!stop_jointctrl_thread_)
    {
        // 获取重力补偿力矩（每周期更新，从gravity_torque topic获取）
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

        // 获取最新的关节控制命令（带超时检查）
        float command_speed = 0.0f;
        int joint_index = -1;
        {
            std::lock_guard<std::mutex> lock(jointctrl_mutex_);
            // 使用 steady_clock 进行超时检查（单调时间，不受 use_sim_time 影响）
            auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_joint_cmd_time_).count() > 100)
            {
                // 命令超时 → 紧急停止
                RCLCPP_WARN(this->get_logger(), "Joint control command timeout (>100ms), stopping...");

                // 发送零速度命令（保持重力补偿）
                std::vector<double> zero(6, 0.0);
                auto motor_control_msg = kinematics_->generate_joint_velocity_command(zero, gravity_efforts);
                motor_msg_pub->publish(motor_control_msg);

                stop_jointctrl_thread_ = true;
                jointctrl_thread_running_ = false;
                break;
            }
            command_speed = active_joint_speed_;
            joint_index = active_joint_index_;
        }

        // 检查关节限位
        const auto &joint_names = kinematics_->get_joint_names();
        const auto &joint_limits = kinematics_->get_joint_limits();

        if (latest_joint_states_ && joint_index >= 0 && joint_index < static_cast<int>(latest_joint_states_->position.size()))
        {
            const std::string &joint_name = joint_names[joint_index];
            double position = latest_joint_states_->position[joint_index];
            auto it = joint_limits.find(joint_name);
            if (it != joint_limits.end())
            {
                double lower_limit = it->second.first + 0.05236;
                double upper_limit = it->second.second - 0.05236;
                if (position < lower_limit && command_speed < 0.0f)
                {
                    command_speed = 0.0f;
                }
                else if (position > upper_limit && command_speed > 0.0f)
                {
                    command_speed = 0.0f;
                }
            }
        }

        // 生成关节速度命令（带重力补偿）
        std::vector<double> velocities(6, 0.0);
        if (joint_index >= 0 && joint_index < 6)
        {
            velocities[joint_index] = command_speed;
        }

        auto motor_control_msg = kinematics_->generate_joint_velocity_command(velocities, gravity_efforts);
        motor_msg_pub->publish(motor_control_msg);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "Joint %d speed command: %.3f", joint_index + 1, command_speed);

        rate.sleep();
    }

    // 线程退出时发送停止命令（保持重力补偿）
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

    std::vector<double> zero(6, 0.0);
    auto final_motor_control_msg = kinematics_->generate_joint_velocity_command(zero, gravity_efforts);
    motor_msg_pub->publish(final_motor_control_msg);

    jointctrl_thread_running_ = false;
    RCLCPP_INFO(this->get_logger(), "Joint control thread exited.");
}

void StateMachine::jointctrl_action_callback(const robot_interfaces::msg::KeyPressedAction::SharedPtr msg)
{
    if (current_mode_ != JOINTCONTROL)
        return;

    // 缓存最新的关节控制命令
    {
        std::lock_guard<std::mutex> lock(jointctrl_mutex_);

        // 提取关节索引和速度
        active_joint_index_ = (msg->key_code - JOINT1_POSITIVE) / 2;
        active_joint_speed_ = (msg->key_code & 1) ? JOINT_ROTATE_POSITIVE_SPEED : JOINT_ROTATE_NEGATIVE_SPEED;

        // 更新命令时间戳（使用 steady_clock 确保单调时间）
        last_joint_cmd_time_ = std::chrono::steady_clock::now();
    }

    // 检查速度是否为零（停止命令）
    bool is_zero = (std::abs(active_joint_speed_) < 1e-6);

    if (is_zero)
    {
        // 停止关节运动
        stop_jointctrl_thread_ = true;
        RCLCPP_INFO(this->get_logger(), "Stop requesting for Joint control.");
    }
    else
    {
        RCLCPP_INFO(this->get_logger(),
            "✓ Joint command received: Joint %d, speed=%.3f",
            active_joint_index_ + 1, active_joint_speed_);

        // 启动关节控制线程（如果尚未运行）
        if (!jointctrl_thread_running_)
        {
            stop_jointctrl_thread_ = false;
            jointctrl_thread_ = std::thread(&StateMachine::jointctrl_thread, this);
            jointctrl_thread_.detach();
            RCLCPP_INFO(this->get_logger(), "Joint control thread started");
        }
    }
}
