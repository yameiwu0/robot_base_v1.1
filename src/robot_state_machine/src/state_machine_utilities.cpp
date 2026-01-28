#include "robot_state_machine.hpp"

// ============================================
// 工具函数模块 (回调函数和辅助功能)
// ============================================

void StateMachine::joint_states_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    if (msg->effort.size() < 6 || msg->position.size() < 6)
    {
        RCLCPP_WARN(this->get_logger(), "JointStates data in complete! Expected 6, got effort: %zu, position: %zu", msg->effort.size(), msg->position.size());
        return;
    }
    latest_joint_states_ = msg;

    if (recorder_.isRecording())
    {
        recorder_.enqueue(latest_joint_states_);
    }
}

void StateMachine::gravity_torque_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    if (msg->effort.size() >= 6)
    {
        // 直接存储重力补偿力矩到独立变量
        std::lock_guard<std::mutex> lock(gravity_torque_mutex_);
        latest_gravity_torque_ = msg->effort;
    }
    
    // 保持向后兼容：如果latest_joint_states_存在，也更新它
    if (latest_joint_states_ && msg->effort.size() >= 6)
    {
        latest_joint_states_->effort = msg->effort;
    }
}

void StateMachine::working_mode_callback(const std_msgs::msg::UInt8::SharedPtr msg)
{
    current_mode_ = msg->data;
    switch (current_mode_)
    {
    case BACKTOSTART:
    { // 回到初始位置
        std::vector<double> target_joint_positions = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        kinematics_->moveToJointPositions(target_joint_positions);
        break;
    }
    case DISABLE:
    {
        auto motor_control_msg = kinematics_->motor_disable();
        motor_msg_pub->publish(motor_control_msg);
        break;
    }
    case TEACH:
    { 
        RCLCPP_INFO(this->get_logger(), "Robot arm is at TEACH mode!");
        gravity_sub = this->create_subscription<sensor_msgs::msg::JointState>("gravity_torque", 10, std::bind(&StateMachine::gravity_callback, this, std::placeholders::_1));
        break;
    }
    
    case BACKTOINITIAL:
    { // 回到开始运动的初始位置
        std::vector<double> target_joint_positions = {0.0f, 0.43633f, 0.43633f, 0.0f, 0.0f, 0.0f};
        kinematics_->moveToJointPositions(target_joint_positions);
        break;
    }
    case MOTORZEROPOSSET:
    {
        motor_op_msg.op_code = static_cast<uint8_t>(motor_driver::FuncOpCode::MOTOR_ZERO_POS_SET);
        for (int i = 1; i <= 6; i++)
        {
            motor_op_msg.motor_id = i;
            motor_op_pub_->publish(motor_op_msg);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        break;
    }
    default:
        break;
    }
    RCLCPP_INFO(this->get_logger(), "Current mode is %d", current_mode_);
}

void StateMachine::gripper_action_callback(const robot_interfaces::msg::GripperControl::SharedPtr msg)
{
    if (current_mode_ != GRIPPERCONTROL)
        return;
    RCLCPP_WARN(this->get_logger(), "Gripper_Pose startpublished.");
    gripper_msg_pub->publish(*msg);
    RCLCPP_WARN(this->get_logger(), "Gripper_Pose published.");
}

void StateMachine::usr_param_callback(const robot_interfaces::msg::GenericMotorParameter::SharedPtr msg)
{
    if (current_mode_ != USERPARAMSET)
        return;
    usr_param_pub->publish(*msg);
    RCLCPP_WARN(this->get_logger(), "USR param published.");
}

void StateMachine::tool_config_callback(const robot_interfaces::msg::ToolConfig::SharedPtr msg)
{
    // 直接更新 StateMachine 的 tcp_offset 成员变量
    tcp_offset = msg->tcp_offset;
    
    RCLCPP_INFO(this->get_logger(),
                "收到工具配置: 名称='%s', TCP偏移位置=[%.3f, %.3f, %.3f] m, 姿态=[%.3f, %.3f, %.3f, %.3f], 质量=%.3f kg",
                msg->name.c_str(),
                tcp_offset.position.x, tcp_offset.position.y, tcp_offset.position.z,
                tcp_offset.orientation.x, tcp_offset.orientation.y,
                tcp_offset.orientation.z, tcp_offset.orientation.w,
                msg->mass);
}
