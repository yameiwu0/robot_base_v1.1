#include <chrono>
#include <thread>
#include <Eigen/Dense>
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/qt_recv.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

typedef enum work_mode
{
    BACKTOSTART             = 0,
    DISABLE                 = 1,
    JOINTCONTROL            = 2,
    CARTESIAN               = 3,
    MOVEJ                   = 4,
    MOVEL                   = 5,
    MOVEC                   = 6,
    TEACH                   = 7,
    TEACHREPEAT             = 8,
    STATEOPERATION          = 9,
    LOADSTATE               = 10,
    BACKTOINITIAL           = 11,
    MOTORZEROPOSITIONSET    = 12,
    GRIPPERCONTROL          = 13,
    TEACHSTOP               = 14
} work_mode_e;

class Arm : public rclcpp::Node
{
public:
    Arm() : Node("arm_qt_cmd")
    {
        this->publisher_ = this->create_publisher<robot_interfaces::msg::QtRecv>("qt_cmd", 10);
        std::size_t times_since_last_log = 0;
        while( this->publisher_->get_subscription_count() < 1 )
        {
            if (times_since_last_log++ % 10 == 0)
            {
                std::cout << "waiting..." << std::endl;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    void ResetArm()
    {
        robot_interfaces::msg::QtRecv arm_ctrl_msg;
        arm_ctrl_msg.working_mode = BACKTOSTART;
        this->publisher_->publish(arm_ctrl_msg);
    }

    void DisableArm()
    {
        robot_interfaces::msg::QtRecv arm_ctrl_msg;
        arm_ctrl_msg.working_mode = DISABLE;
        this->publisher_->publish(arm_ctrl_msg);
    }

    void MoveWithJointAngle(float joint_angles[6])
    {
        robot_interfaces::msg::QtRecv arm_ctrl_msg;
        arm_ctrl_msg.working_mode = MOVEJ;

        std_msgs::msg::Float64MultiArray array_msg;

        array_msg.data = {
            joint_angles[0], joint_angles[1], joint_angles[2],
            joint_angles[3], joint_angles[4], joint_angles[5]};
        
        arm_ctrl_msg.joint_angles_goal = array_msg;

        this->publisher_->publish(arm_ctrl_msg);
    }

    void MoveWithPoseGoal(float goal[6])
    {
        robot_interfaces::msg::QtRecv arm_ctrl_msg;
        arm_ctrl_msg.working_mode = MOVEL;

        std_msgs::msg::Float64MultiArray arm_pose_goal;
        for(int i = 0;i < 6;i++)
        {
            arm_pose_goal.data[i] = goal[i];
        }
        
        arm_ctrl_msg.arm_pose_goal = arm_pose_goal;
        this->publisher_->publish(arm_ctrl_msg);
    }
   
    

private:
    rclcpp::Publisher<robot_interfaces::msg::QtRecv>::SharedPtr publisher_;
};
