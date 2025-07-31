#ifndef __ROBOT_SDK_H__
#define __ROBOT_SDK_H__

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/buffer_core.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <rclcpp/rclcpp.hpp>
#include "robot_interfaces/srv/sdk_recv.hpp"
#include <robot_interfaces/msg/arm_state.hpp>
#include "robot_interfaces/msg/gripper_control.hpp"
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.h>
#include <sensor_msgs/msg/joint_state.hpp>
#define BACKTOSTART 0
#define DISABLE 1
#define JOINTCONTROL 2
#define CARTESIAN 3
#define MOVEJ 4
#define MOVEL 5
#define MOVEC 6
#define TEACH 7
#define TEACHREPEAT 8
#define STATEOPERATION 9
#define LOADSTATE 10
#define BACKTOINITIAL 11
#define MOTORZEROPOSITIONSET 12
#define GRIPPERCONTROL 13
#define USERPARAMSET 14
#define USERPARAMGET 15
#define TEACHSTOP  16
#define POSEPRINT  17
#endif