#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/qt_recv.hpp>
#include <robot_interfaces/msg/qt_pub.hpp>
#include <robot_interfaces/msg/arm_state.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.h>
#include <sensor_msgs/msg/joint_state.hpp>
#include "robot_sdk.h"
#include <vector>
#include <chrono>
#include <mutex>
/* 
 * @brief 这是一个没用的注释
 * @details 这是一个没用的类
*/

class RobotFunctions : public rclcpp :: Node
{
    public:
        RobotFunctions(const std::string& node_name) : Node(node_name)
        {
            RCLCPP_INFO(this->get_logger(), "robot_func node has been started!");
            subscriber_qt_cmd_ = this->create_subscription<robot_interfaces::msg::QtRecv>("qt_cmd", 
                                                            10, std::bind(&RobotFunctions::working_mode_callback,
                                                            this, std::placeholders::_1));
            // 对真实机械臂使用这段实时获取当前关节位置
            subscriber_joint_state_ = this->create_subscription<sensor_msgs::msg::JointState>("joint_states", 
                                                            10, std::bind(&RobotFunctions::joint_state_callback, 
                                                            this, std::placeholders::_1));

            mode_pub_ = this->create_publisher<std_msgs::msg::UInt8>("robotic_arm_control_mode", 10); 
            movej_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("movej_action", 10); 
            movel_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("movel_action", 10); 
            //movec_pub_ = this->create_publisher<robot_interfaces::msg::MoveCAction>("movec_action", 10); 
            teach_pub_ = this->create_publisher<std_msgs::msg::String>("teach_action", 10); 
            teachrepeat_pub_ = this->create_publisher<std_msgs::msg::String>("teachrepeat_action", 10); 

            //grip_publisher_ = this->create_publisher<std_msgs::msg::UInt8MultiArray>("gripper_control_msg", 10);
            publisher_plan_state_ = this->create_publisher<std_msgs::msg::Bool>("plan_state", 10);
            
            arm = std::make_shared<moveit::planning_interface::MoveGroupInterface>(rclcpp::Node::SharedPtr(this), std::string("arm"));

            recorded_joint_values.clear();

            // 设置机械臂运动允许的误差
            arm->setGoalJointTolerance(0.0007);
            // 设置机械臂运动参数
            arm->setMaxAccelerationScalingFactor(0.1);
            arm->setMaxVelocityScalingFactor(0.1);
            arm->setPoseReferenceFrame("base_link");
            arm->allowReplanning(true);
            arm->setGoalPositionTolerance(0.0005);
            arm->setGoalOrientationTolerance(0.0007);
            sleep(1);
        }

    private:
        rclcpp::Subscription<robot_interfaces::msg::QtRecv>::SharedPtr subscriber_qt_cmd_;
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscriber_joint_state_;
        rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr mode_pub_;
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr movej_pub_;
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr movel_pub_;
        //rclcpp::Publisher<robot_interfaces::msg::MoveCAction>::SharedPtr movec_pub_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr teach_pub_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr teachrepeat_pub_;
        //rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr grip_publisher_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr publisher_plan_state_;    // successfully or unsuccessfully 
        rclcpp::TimerBase::SharedPtr timer_;
        // rclcpp::Subscription<robot_interfaces::msg::ArmState>::SharedPtr subscriber_states_;
        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> arm;
        std::vector<double> joint_group_positions, current_joint_positions, current_joint_velocities, current_joint_efforts;
        
        geometry_msgs::msg::TransformStamped transform;
        std::vector<std::vector<double>> recorded_joint_values;
        std::mutex data_mutex_; // 保护共享数据

        bool is_recording = false;
        std_msgs::msg::UInt8 work_mode;
        std_msgs::msg::Float64MultiArray goal_info;
        tf2::BufferCore tf_buffer;
        void working_mode_callback(const robot_interfaces::msg::QtRecv::SharedPtr msg)
        {
            work_mode.data = msg->working_mode;
            mode_pub_->publish(work_mode);
            RCLCPP_INFO(this->get_logger(), "qt_cmd topic:%d has been received",msg->working_mode);
            switch (msg->working_mode) {
                case JOINTCONTROL:
                {
                    break;
                }
                case CARTESIAN:
                {
                    break;
                }
                case MOVEJ: 
                {        
                    goal_info.data.resize(6,0.0);
                    for (int i = 0; i < 6; i++) 
                    {
                        goal_info.data[i] = msg->joint_angles_goal.data[i];
                        RCLCPP_INFO(this->get_logger(), "Joint group positions [%d]: %lf", i+1, goal_info.data[i]);
                    }
                    movej_pub_->publish(goal_info);
                    RCLCPP_INFO(this->get_logger(), "mode: movj published");
                    break;
                }
                case MOVEL:
                {
                    goal_info.data.resize(6,0.0);
                    for (int i = 0; i < 6; i++) 
                    {
                        goal_info.data[i] = msg->arm_pose_goal.data[i];
                        RCLCPP_INFO(this->get_logger(), "pose group positions [%d]: %lf", i+1, goal_info.data[i]);
                    }
                    movel_pub_->publish(goal_info);
                    RCLCPP_INFO(this->get_logger(), "mode: movl published");
                    break;
                }
                case MOVEC:
                {
                    break;
                }
                case TEACH:
                {
                    std_msgs::msg::String file_name;
                    file_name.data = "teach_example";
                    teach_pub_->publish(file_name);
                    RCLCPP_INFO(this->get_logger(), "mode: teach published");
                    break;
                }
                case TEACHSTOP:
                {
                    std_msgs::msg::String stop_msg;  
                    stop_msg.data  = "stop";
                    teach_pub_->publish(stop_msg);
                    RCLCPP_INFO(this->get_logger(), "mode: teach stopped");
                    break;
                }
                case TEACHREPEAT:
                {
                    std_msgs::msg::String file_name;
                    file_name.data = "teach_example";
                    teach_pub_->publish(file_name);
                    RCLCPP_INFO(this->get_logger(), "mode: teach repeated");
                    break;
                }
                case POSEPRINT:
                {
                    joint_group_positions.resize(6);
                    for (size_t i = 0; i < 6; i++) {
                        joint_group_positions[i] = current_joint_positions[i] * 180.0 / M_PI;
                    }
                    //bool success = tf2_ros_buffer_lookup_transform( &tf_buffer, "world", "Link6", tf2::TimePointZero,&transform);

                    RCLCPP_INFO(this->get_logger(), "Joint angles_deg: %lf,%lf,%lf,%lf,%lf,%lf", joint_group_positions[0],
                                joint_group_positions[1],joint_group_positions[2],joint_group_positions[3],
                                joint_group_positions[4],joint_group_positions[5]);
                    //RCLCPP_INFO(this->get_logger(), "pose x: %lf,y: %lf,z :%lf,roll: %lf,pitch: %lf,yaw: %lf", transform.translation.x,
                    //            transform.translation.y,joint_group_positions[2],joint_group_positions[3],
                    //            joint_group_positions[4],joint_group_positions[5]);            

                }

                default: {
                    break;
                }
            }
        }

        void joint_state_callback(sensor_msgs::msg::JointState::SharedPtr msg)
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            std::vector<std::string> joint_names = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
            current_joint_positions.resize(joint_names.size(), 0.0);
            current_joint_efforts.resize(joint_names.size(), 0.0);
            current_joint_velocities.resize(joint_names.size(), 0.0);
            for (size_t i = 0; i < msg->name.size(); ++i) {
                for (size_t j = 0; j < joint_names.size(); ++j) {
                    if (msg->name[i] == joint_names[j]) {
                        current_joint_positions[j]  = msg->position[i];
                        current_joint_velocities[j] = msg->velocity[i];
                        current_joint_efforts[j]    = msg->effort[i];
                        break;
                    }
                }
            }
        }

        void timer_callback()
        {
            // 卡顿的原因是我给机械臂发布了很多个目标姿态，这些目标姿态是订阅joint_states话题得到的机械臂关节位置
            recorded_joint_values.push_back(current_joint_positions);
        }
};


int main(int argc, char const *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RobotFunctions>("robot_func");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
