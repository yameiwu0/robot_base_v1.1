#include "robot_state_machine.hpp"
#include <filesystem>

// ============================================
// 示教功能模块 (TEACH/TEACHREPEAT mode)
// ============================================

void StateMachine::gravity_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    if (current_mode_ != TEACH)
        return;
    robot_interfaces::msg::RobotControlMsg rbt_ctrl_msg;
    rbt_ctrl_msg.motor_enable_flag.resize(6, 0);
    rbt_ctrl_msg.motor_mode.resize(6, 0.0);
    rbt_ctrl_msg.velocity.resize(6, 0.0);
    rbt_ctrl_msg.effort.resize(6, 0.0);
    rbt_ctrl_msg.kp.resize(6, 0);
    rbt_ctrl_msg.kd.resize(6, 0);
    for (size_t i = 0; i < rbt_ctrl_msg.motor_mode.size(); ++i)
    {
        rbt_ctrl_msg.motor_enable_flag[i] = true;
        rbt_ctrl_msg.motor_mode[i] = EFFORT_POSITION_MODE;
        rbt_ctrl_msg.effort[i] = msg->effort[i];;
        rbt_ctrl_msg.kp[i] = 0;
        rbt_ctrl_msg.kd[i] = 0;
    }
    //RCLCPP_INFO(this->get_logger(), "effort_axis_2: %lf", msg->effort[1]);
    motor_msg_pub->publish(rbt_ctrl_msg);
}

void StateMachine::teach_action_callback(const std_msgs::msg::String::SharedPtr msg)
{
    if ((current_mode_ != TEACH) && (current_mode_ != TEACH_STOP))
        return;
    record_pub_->publish(*msg);
}

void StateMachine::teach_repeat_callback(const std_msgs::msg::String::SharedPtr msg)
{
    if (current_mode_ != TEACHREPEAT)
        return;
    if (msg->data == "stop")
    {
        RCLCPP_INFO(this->get_logger(), "Stopping teach repeat...");
        return;
    }
    std::string txt_path = std::string("config/") + msg->data + ".txt";
    if (!std::filesystem::exists(txt_path))
    {
        RCLCPP_ERROR(this->get_logger(), "Trajectory file not found: %s", txt_path.c_str());
        std_msgs::msg::UInt8 btn_msg;
        btn_msg.data = 1;
        button_states_pub->publish(btn_msg);
        return;
    }
    auto traj_msg = recorder_.repeat(txt_path);
    if (traj_msg.points.empty())
    {
        RCLCPP_ERROR(this->get_logger(), "Trajectory is empty, not sending goal.");
        std_msgs::msg::UInt8 btn_msg;
        btn_msg.data = 1;
        button_states_pub->publish(btn_msg);
        return;
    }

    // 回到起始位置
    std::vector<double> start_position = traj_msg.points.front().positions;
    bool result = kinematics_->moveToJointPositions(start_position);
    if (result)
    {
        RCLCPP_INFO(this->get_logger(), "Successfully moved to start position.");
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to move to start position!");
    }
    // 等待 action server
    if (!client_->wait_for_action_server(std::chrono::seconds(5)))
    {
        RCLCPP_ERROR(this->get_logger(), "Action server not available.");
        return;
    }

    //  发布轨迹
    std_msgs::msg::Bool ready_msg;
    ready_msg.data = true;
    teach_repeat_ready_pub_->publish(ready_msg);
    raw_traj_pub_->publish(traj_msg);
}
