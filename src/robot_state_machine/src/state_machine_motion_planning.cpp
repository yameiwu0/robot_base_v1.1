#include "robot_state_machine.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>

// ============================================
// 运动规划模块 (MOVEJ/MOVEL mode)
// ============================================

void StateMachine::movej_action_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
    if (current_mode_ != MOVEJ)
        return;
    RCLCPP_INFO(this->get_logger(), "Movej action received.");
    if (msg->data.size() % 6 != 0)
    {
        RCLCPP_ERROR(this->get_logger(), "Error input joint angle values!");
        return;
    }
    size_t group_count = msg->data.size() / 6;
    for (size_t i = 0; i < group_count; ++i)
    {
        std::vector<double> joint_values(msg->data.begin() + i * 6, msg->data.begin() + (i + 1) * 6);

        const auto &joint_names = kinematics_->get_joint_names();
        const auto &joint_limits = kinematics_->get_joint_limits();

        bool is_valid = true;
        for (size_t j = 0; j < joint_values.size(); ++j)
        {
            const std::string &joint_name = joint_names[j];
            auto it = joint_limits.find(joint_name);
            if (it != joint_limits.end())
            {
                double val = joint_values[j] * M_PI / 180.0;
                if (val < it->second.first || val > it->second.second)
                {
                    RCLCPP_ERROR(this->get_logger(), "Joint %s value %f out of range [%.2f, %.2f]",
                                 joint_name.c_str(), val, it->second.first, it->second.second);
                    is_valid = false;
                    break;
                }
                else
                {
                    joint_values[j] = val;
                }
            }
        }
        if (!is_valid)
        {
            RCLCPP_WARN(this->get_logger(), "Skipping invalid joint group %zu", i + 1);
            continue;
        }
        bool success = kinematics_->moveToJointPositions(joint_values);
        if (!success)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to move to joint group %zu", i + 1);
            continue; // 不中断执行，如需中断，改为break
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "Joint group %zu moved successfully", i + 1);
        }
    }
}

void StateMachine::movel_action_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
    if (current_mode_ != MOVEL)
        return;
    if (msg->data.size() % 6 != 0)
    {
        RCLCPP_ERROR(this->get_logger(), "Error input pose values!");
        return;
    }

    for (size_t i = 0; i < msg->data.size() / 6; ++i)
    {
        geometry_msgs::msg::Pose target_pose;
        size_t idx = i * 6;
        target_pose.position.x = msg->data[idx];
        target_pose.position.y = msg->data[idx + 1];
        target_pose.position.z = msg->data[idx + 2];

        double roll = msg->data[idx + 3] * M_PI / 180.0;
        double pitch = msg->data[idx + 4] * M_PI / 180.0;
        double yaw = msg->data[idx + 5] * M_PI / 180.0;

        tf2::Quaternion q;
        q.setRPY(roll, pitch, yaw);
        target_pose.orientation = tf2::toMsg(q);

        RCLCPP_INFO(this->get_logger(), "Moving to pose %zu...", i + 1);
        bool success = kinematics_->moveToPose(target_pose);
        if (!success)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to move to pose %zu", i + 1);
            break; // 或根据业务需求继续执行剩下的点
        }
    }
}
