#include "robot_sdk.h"

#include <kdl/frames.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <trac_ik/trac_ik.hpp>
#include <condition_variable>

class RobotSDK : public rclcpp ::Node
{
public:
    RobotSDK(const std::string &node_name) : Node(node_name), tf_buffer_(), tf_listener_(tf_buffer_)
    {
        RCLCPP_INFO(this->get_logger(), "robot_sdk node has been started!");

        subscriber_qt_cmd_ = this->create_service<robot_interfaces::srv::SdkRecv>("/sdk_cmd",
                                                                                  std::bind(&RobotSDK::working_mode_callback, this, std::placeholders::_1, std::placeholders::_2));
        // 对真实机械臂使用这段实时获取当前关节位置
        subscriber_joint_state_ = this->create_subscription<sensor_msgs::msg::JointState>("joint_states",
                                                                                          10, std::bind(&RobotSDK::joint_state_callback, this, std::placeholders::_1));
        plan_state_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions plan_state_sub_options;
        plan_state_sub_options.callback_group = plan_state_callback_group_;
        plan_state_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "plan_state", 10,
            std::bind(&RobotSDK::plan_state_callback, this, std::placeholders::_1),
            plan_state_sub_options);

        mode_pub_ = this->create_publisher<std_msgs::msg::UInt8>("robotic_arm_control_mode", 10);
        movej_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("movej_action", 10);
        movel_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("movel_action", 10);
        cartesian_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("cartesian_action", 10);
        motion_config_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("motion_config", 10);
        // movec_pub_            = this->create_publisher<robot_interfaces::msg::MoveCAction>("movec_action", 10);
        teach_pub_ = this->create_publisher<std_msgs::msg::String>("teach_action", 10);
        teachrepeat_pub_ = this->create_publisher<std_msgs::msg::String>("teachrepeat_action", 10);
        usr_param_pub = this->create_publisher<robot_interfaces::msg::GenericMotorParameter>("usr_param_set", 10);
        usr_param_get_pub = this->create_publisher<std_msgs::msg::UInt8>("motor_parameter_get", 10);
        jointctrl_pub_ = this->create_publisher<robot_interfaces::msg::KeyPressedAction>("jointctrl_action", 10);
        grip_publisher_ = this->create_publisher<robot_interfaces::msg::GripperControl>("gripper_action", 10);
        recorded_joint_values.clear();
    }

private:
    rclcpp::Service<robot_interfaces::srv::SdkRecv>::SharedPtr subscriber_qt_cmd_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscriber_joint_state_;
    rclcpp::CallbackGroup::SharedPtr plan_state_callback_group_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr plan_state_sub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr mode_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr movej_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr movel_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cartesian_pub_;
    rclcpp::Publisher<robot_interfaces::msg::KeyPressedAction>::SharedPtr jointctrl_pub_;
    // rclcpp::Publisher<robot_interfaces::msg::MoveCAction>::SharedPtr movec_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr teach_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr teachrepeat_pub_;
    rclcpp::Publisher<robot_interfaces::msg::GripperControl>::SharedPtr grip_publisher_;
    rclcpp::Publisher<robot_interfaces::msg::GenericMotorParameter>::SharedPtr usr_param_pub;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr usr_param_get_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motion_config_pub;
    rclcpp::TimerBase::SharedPtr timer_;
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> arm;
    std::vector<double> joint_group_positions, current_joint_positions, current_joint_velocities, current_joint_efforts;
    std::unique_ptr<TRAC_IK::TRAC_IK> trac_ik_solver_;
    KDL::JntArray trac_ik_lower_limits_;
    KDL::JntArray trac_ik_upper_limits_;
    std::string trac_ik_base_link_;
    std::string trac_ik_tip_link_;

    geometry_msgs::msg::TransformStamped transform;
    std::vector<std::vector<double>> recorded_joint_values;
    std::mutex data_mutex_; // 保护共享数据

    bool is_recording = false;
    std_msgs::msg::UInt8 work_mode;
    std_msgs::msg::Float64MultiArray goal_info;
    tf2::BufferCore tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    std::mutex plan_state_mutex_;
    std::condition_variable plan_state_cv_;
    uint64_t plan_start_count_{0};
    uint64_t plan_done_count_{0};

    bool ensure_move_group()
    {
        if (arm)
        {
            return true;
        }

        try
        {
            arm = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
                std::shared_ptr<rclcpp::Node>(this, [](auto *) {}), "arm");
            return true;
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to create MoveGroupInterface: %s", e.what());
            return false;
        }
    }

    bool ensure_trac_ik_solver(const std::string &group_name, const std::string &tip_link)
    {
        if (!ensure_move_group())
        {
            return false;
        }

        const auto &robot_model = arm->getRobotModel();
        if (!robot_model)
        {
            RCLCPP_ERROR(this->get_logger(), "Robot model is null");
            return false;
        }

        const auto &urdf_model = robot_model->getURDF();
        if (!urdf_model || !urdf_model->getRoot())
        {
            RCLCPP_ERROR(this->get_logger(), "URDF model is unavailable");
            return false;
        }

        const std::string base_link = urdf_model->getRoot()->name;
        if (trac_ik_solver_ && trac_ik_base_link_ == base_link && trac_ik_tip_link_ == tip_link)
        {
            return true;
        }

        KDL::Tree kdl_tree;
        if (!kdl_parser::treeFromUrdfModel(*urdf_model, kdl_tree))
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to parse URDF model into KDL tree");
            return false;
        }

        KDL::Chain kdl_chain;
        if (!kdl_tree.getChain(base_link, tip_link, kdl_chain))
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to extract KDL chain from %s to %s",
                         base_link.c_str(), tip_link.c_str());
            return false;
        }

        const moveit::core::JointModelGroup *joint_model_group = robot_model->getJointModelGroup(group_name);
        if (joint_model_group == nullptr)
        {
            RCLCPP_ERROR(this->get_logger(), "JointModelGroup '%s' not found", group_name.c_str());
            return false;
        }

        const auto &active_joint_models = joint_model_group->getActiveJointModels();
        if (active_joint_models.size() != kdl_chain.getNrOfJoints())
        {
            RCLCPP_ERROR(this->get_logger(), "Joint count mismatch: MoveIt=%zu, KDL=%u",
                         active_joint_models.size(), kdl_chain.getNrOfJoints());
            return false;
        }

        trac_ik_lower_limits_ = KDL::JntArray(kdl_chain.getNrOfJoints());
        trac_ik_upper_limits_ = KDL::JntArray(kdl_chain.getNrOfJoints());
        for (size_t i = 0; i < active_joint_models.size(); ++i)
        {
            const auto &bounds = active_joint_models[i]->getVariableBounds();
            if (bounds.empty())
            {
                RCLCPP_ERROR(this->get_logger(), "No bounds found for joint %s",
                             active_joint_models[i]->getName().c_str());
                return false;
            }
            trac_ik_lower_limits_(i) = bounds[0].min_position_;
            trac_ik_upper_limits_(i) = bounds[0].max_position_;
        }

        trac_ik_solver_ = std::make_unique<TRAC_IK::TRAC_IK>(
            kdl_chain,
            trac_ik_lower_limits_,
            trac_ik_upper_limits_,
            0.05,
            1e-5,
            TRAC_IK::Distance);
        trac_ik_base_link_ = base_link;
        trac_ik_tip_link_ = tip_link;

        RCLCPP_INFO(this->get_logger(), "Initialized TRAC-IK from %s to %s",
                    trac_ik_base_link_.c_str(), trac_ik_tip_link_.c_str());
        return true;
    }

    KDL::JntArray build_seed_state(size_t joint_count) const
    {
        KDL::JntArray seed(joint_count);
        bool use_current_state = current_joint_positions.size() == joint_count;
        for (size_t i = 0; i < joint_count; ++i)
        {
            if (use_current_state)
            {
                seed(i) = current_joint_positions[i];
            }
            else
            {
                seed(i) = (trac_ik_lower_limits_(i) + trac_ik_upper_limits_(i)) * 0.5;
            }
        }
        return seed;
    }

    void plan_state_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        {
            std::lock_guard<std::mutex> lock(plan_state_mutex_);
            if (msg->data)
            {
                ++plan_done_count_;
            }
            else
            {
                ++plan_start_count_;
            }
        }
        plan_state_cv_.notify_all();
    }

    bool wait_for_trajectory_done(const std::chrono::milliseconds timeout)
    {
        std::unique_lock<std::mutex> lock(plan_state_mutex_);
        const uint64_t start_count_before = plan_start_count_;
        const uint64_t done_count_before = plan_done_count_;
        const auto deadline = std::chrono::steady_clock::now() + timeout;

        while (plan_start_count_ == start_count_before)
        {
            if (plan_state_cv_.wait_until(lock, deadline) == std::cv_status::timeout)
            {
                return false;
            }
        }

        while (plan_done_count_ == done_count_before)
        {
            if (plan_state_cv_.wait_until(lock, deadline) == std::cv_status::timeout)
            {
                return false;
            }
        }
        return true;
    }

    void working_mode_callback(const std::shared_ptr<robot_interfaces::srv::SdkRecv::Request> request,
                               std::shared_ptr<robot_interfaces::srv::SdkRecv::Response> response)
    {
        response->success = false;
        work_mode.data = request->working_mode;
        mode_pub_->publish(work_mode);
        RCLCPP_INFO(this->get_logger(), "sdk_cmd topic:%d has been received", request->working_mode);
        switch (request->working_mode)
        {
        case JOINT_CONTROL:
        {
            robot_interfaces::msg::KeyPressedAction jnt_ctl_msg;
            int base_code = JOINT1_POSITIVE + (request->joint_idx - 1) * 2; // JOINT1_POSITIVE starts at 41
            jnt_ctl_msg.key_code = request->vel_dir == 1 ? base_code : base_code + 1;
            jnt_ctl_msg.is_pressed = true;
            jointctrl_pub_->publish(jnt_ctl_msg);
            response->success = true;
            RCLCPP_INFO(this->get_logger(), "mode: jnt_ctl published");
            break;
        }
        case CARTESIAN:
        {
            goal_info.data.resize(6, 0.0);
            for (int i = 0; i < 6; i++)
            {
                goal_info.data[i] = request->arm_pose_goal.data[i];
            }
            cartesian_pub_->publish(goal_info);
            response->success = true;
            break;
        }
        case MOVE_J:
        {
            goal_info.data.resize(6, 0.0);
            for (int i = 0; i < 6; i++)
            {
                goal_info.data[i] = request->joint_angles_goal.data[i];
                RCLCPP_INFO(this->get_logger(), "Joint group positions [%d]: %lf", i + 1, goal_info.data[i]);
            }
            movej_pub_->publish(goal_info);
            response->success = wait_for_trajectory_done(std::chrono::seconds(180));
            RCLCPP_INFO(this->get_logger(), "mode: movj published, done: %s", response->success ? "true" : "false");
            break;
        }
        case MOVE_L:
        {
            goal_info.data.resize(6, 0.0);
            for (int i = 0; i < 6; i++)
            {
                goal_info.data[i] = request->arm_pose_goal.data[i];
                RCLCPP_INFO(this->get_logger(), "pose group positions [%d]: %lf", i + 1, goal_info.data[i]);
            }
            movel_pub_->publish(goal_info);
            response->success = wait_for_trajectory_done(std::chrono::seconds(180));
            RCLCPP_INFO(this->get_logger(), "mode: movl published, done: %s", response->success ? "true" : "false");
            break;
        }
        case MOVE_C:
        {

            break;
        }
        case TEACH:
        {
            std_msgs::msg::String file_name;
            file_name.data = "teach_example";
            teach_pub_->publish(file_name);
            response->success = true;
            RCLCPP_INFO(this->get_logger(), "mode: teach published");
            break;
        }
        case TEACH_STOP:
        {
            std_msgs::msg::String stop_msg;
            stop_msg.data = "stop";
            teach_pub_->publish(stop_msg);
            response->success = true;
            RCLCPP_INFO(this->get_logger(), "mode: teach stopped");
            break;
        }
        case TEACH_REPEAT:
        {
            std_msgs::msg::String file_name;
            file_name.data = "teach_example";
            teachrepeat_pub_->publish(file_name);
            response->success = wait_for_trajectory_done(std::chrono::seconds(180));
            RCLCPP_INFO(this->get_logger(), "mode: teach repeated, done: %s", response->success ? "true" : "false");
            break;
        }
        case GRIPPER_CONTROL:
        {
            robot_interfaces::msg::GripperControl gripper_msg;
            gripper_msg.type = request->gripper_type;
            if (2 == gripper_msg.type)
            {
                gripper_msg.data = request->gripper_data;
            }
            else
            {
                gripper_msg.position = request->gripper_goal.data[0];
                gripper_msg.velocity = request->gripper_goal.data[1];
                gripper_msg.effort = request->gripper_goal.data[2];
            }

            grip_publisher_->publish(gripper_msg);
            response->success = true;
            break;
        }
        case POSE_PRINT:
        {
            response->cur_joint_angles.data.resize(6, 0.0);
            response->cur_pos.data.resize(6, 0.0);
            joint_group_positions.resize(6);
            for (size_t i = 0; i < 6; i++)
            {
                joint_group_positions[i] = current_joint_positions[i] * 180.0 / M_PI;
                response->cur_joint_angles.data[i] = joint_group_positions[i];
            }
            RCLCPP_INFO(this->get_logger(), "Joint angles_deg: %lf,%lf,%lf,%lf,%lf,%lf", joint_group_positions[0],
                        joint_group_positions[1], joint_group_positions[2], joint_group_positions[3],
                        joint_group_positions[4], joint_group_positions[5]);

            geometry_msgs::msg::TransformStamped transform;

            try
            {
                transform = tf_buffer_.lookupTransform("world", "Link6", tf2::TimePointZero);
                double x = transform.transform.translation.x;
                double y = transform.transform.translation.y;
                double z = transform.transform.translation.z;

                tf2::Quaternion quat(
                    transform.transform.rotation.x,
                    transform.transform.rotation.y,
                    transform.transform.rotation.z,
                    transform.transform.rotation.w);
                double roll, pitch, yaw;
                tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
                response->cur_pos.data[0] = x;
                response->cur_pos.data[1] = y;
                response->cur_pos.data[2] = z;
                response->cur_pos.data[3] = roll * 180.0 / M_PI;
                response->cur_pos.data[4] = pitch * 180.0 / M_PI;
                response->cur_pos.data[5] = yaw * 180.0 / M_PI;
            }
            catch (const tf2::TransformException &ex)
            {
                RCLCPP_WARN(this->get_logger(), "Transform lookup exception: %s", ex.what());
            }

            response->success = true;
            break;
        }
        case USER_PARAM_SET:
        {
            const auto &usr_param = request->usr_param;
            usr_param_pub->publish(usr_param);
            response->success = true;
            break;
        }
        case USER_PARAM_GET:
        {
            std_msgs::msg::UInt8 usr_get_msg;
            usr_get_msg.data = request->joint_idx;
            usr_param_get_pub->publish(usr_get_msg);
            response->success = true;
            break;
        }
        case JOINT_STOP:
        {
            robot_interfaces::msg::KeyPressedAction jnt_ctl_msg;
            jnt_ctl_msg.is_pressed = false;
            jointctrl_pub_->publish(jnt_ctl_msg);
            response->success = true;
            break;
        }
        case SPEED_CONFIG:
        {
            const auto &motion_param = request->motion_config;
            motion_config_pub->publish(motion_param);
            response->success = true;
            break;
        }
        case FORWARD_KINEMATICS:
        {
            // 正解：输入关节角度(度)，输出末端位姿(x,y,z,roll,pitch,yaw)
            // 正解只需要robot model，不需要当前状态
            if (!arm)
            {
                try {
                    arm = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
                        std::shared_ptr<rclcpp::Node>(this, [](auto *) {}), "arm");
                } catch (const std::exception &e) {
                    RCLCPP_ERROR(this->get_logger(), "Failed to create MoveGroupInterface: %s", e.what());
                    response->success = false;
                    break;
                }
            }

            std::vector<double> joint_values(6);
            for (int i = 0; i < 6; i++)
            {
                joint_values[i] = request->joint_angles_goal.data[i] * M_PI / 180.0;  // 度转弧度
            }

            // 直接从robot model创建新的RobotState，不需要获取当前状态
            const auto& robot_model = arm->getRobotModel();
            moveit::core::RobotState robot_state(robot_model);
            const auto *joint_model_group = robot_state.getJointModelGroup("arm");
            const auto &link_names = joint_model_group->getLinkModelNames();
            const std::string tip_link = link_names.empty() ? "Link6" : link_names.back();

            // 设置输入的关节角度
            robot_state.setJointGroupPositions("arm", joint_values);
            robot_state.update();  // 更新变换

            // 获取末端位姿
            const Eigen::Isometry3d &end_effector_state =
                robot_state.getGlobalLinkTransform(tip_link);

            // 提取位置
            response->cur_pos.data.resize(6);
            response->cur_pos.data[0] = end_effector_state.translation().x();
            response->cur_pos.data[1] = end_effector_state.translation().y();
            response->cur_pos.data[2] = end_effector_state.translation().z();

            // 提取旋转(转换为RPY)
            Eigen::Matrix3d rotation = end_effector_state.rotation();
            Eigen::Vector3d euler = rotation.eulerAngles(2, 1, 0);  // ZYX顺序
            response->cur_pos.data[3] = euler[2] * 180.0 / M_PI;  // roll
            response->cur_pos.data[4] = euler[1] * 180.0 / M_PI;  // pitch
            response->cur_pos.data[5] = euler[0] * 180.0 / M_PI;  // yaw

            RCLCPP_INFO(this->get_logger(),
                "Forward Kinematics: Pose [x:%.3f, y:%.3f, z:%.3f, r:%.2f, p:%.2f, y:%.2f]",
                response->cur_pos.data[0], response->cur_pos.data[1], response->cur_pos.data[2],
                response->cur_pos.data[3], response->cur_pos.data[4], response->cur_pos.data[5]);
            response->success = true;
            break;
        }
        case INVERSE_KINEMATICS:
        {
            // 逆解：输入末端位姿(x,y,z,roll,pitch,yaw度)，输出关节角度(度)
            if (!ensure_move_group())
            {
                response->success = false;
                break;
            }

            // 构建目标位姿
            geometry_msgs::msg::Pose target_pose;
            target_pose.position.x = request->arm_pose_goal.data[0];
            target_pose.position.y = request->arm_pose_goal.data[1];
            target_pose.position.z = request->arm_pose_goal.data[2];

            // RPY转四元数
            tf2::Quaternion quat;
            quat.setRPY(
                request->arm_pose_goal.data[3] * M_PI / 180.0,
                request->arm_pose_goal.data[4] * M_PI / 180.0,
                request->arm_pose_goal.data[5] * M_PI / 180.0
            );
            quat.normalize();
            target_pose.orientation.x = quat.x();
            target_pose.orientation.y = quat.y();
            target_pose.orientation.z = quat.z();
            target_pose.orientation.w = quat.w();

            const auto &robot_model = arm->getRobotModel();
            moveit::core::RobotState robot_state(robot_model);
            robot_state.setToDefaultValues();
            const auto *joint_model_group = robot_state.getJointModelGroup("arm");
            if (joint_model_group == nullptr)
            {
                RCLCPP_ERROR(this->get_logger(), "JointModelGroup 'arm' not found");
                response->success = false;
                break;
            }
            const auto &link_names = joint_model_group->getLinkModelNames();
            const std::string tip_link = link_names.empty() ? "Link6" : link_names.back();

            if (!ensure_trac_ik_solver("arm", tip_link))
            {
                response->success = false;
                break;
            }

            KDL::Frame target_frame(
                KDL::Rotation::Quaternion(
                    target_pose.orientation.x,
                    target_pose.orientation.y,
                    target_pose.orientation.z,
                    target_pose.orientation.w),
                KDL::Vector(
                    target_pose.position.x,
                    target_pose.position.y,
                    target_pose.position.z));

            KDL::JntArray seed_state;
            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                seed_state = build_seed_state(trac_ik_lower_limits_.rows());
            }

            KDL::JntArray result_state(trac_ik_lower_limits_.rows());
            int rc = trac_ik_solver_->CartToJnt(seed_state, target_frame, result_state);
            if (rc >= 0)
            {
                response->cur_joint_angles.data.resize(result_state.rows());
                for (unsigned int i = 0; i < result_state.rows(); ++i)
                {
                    response->cur_joint_angles.data[i] = result_state(i) * 180.0 / M_PI;
                }

                RCLCPP_INFO(this->get_logger(),
                    "Inverse Kinematics (TRAC-IK): Joints [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f] deg",
                    response->cur_joint_angles.data[0], response->cur_joint_angles.data[1],
                    response->cur_joint_angles.data[2], response->cur_joint_angles.data[3],
                    response->cur_joint_angles.data[4], response->cur_joint_angles.data[5]);
                response->success = true;
            }
            else
            {
                RCLCPP_ERROR(this->get_logger(), "TRAC-IK failed to find a solution, rc=%d", rc);
                response->success = false;
            }
            break;
        }
        default:
        {
            response->success = true;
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
        for (size_t i = 0; i < msg->name.size(); ++i)
        {
            for (size_t j = 0; j < joint_names.size(); ++j)
            {
                if (msg->name[i] == joint_names[j])
                {
                    current_joint_positions[j] = msg->position[i];
                    current_joint_velocities[j] = msg->velocity[i];
                    current_joint_efforts[j] = msg->effort[i];
                    break;
                }
            }
        }
    }

    void timer_callback()
    {
        recorded_joint_values.push_back(current_joint_positions);
    }
};

int main(int argc, char const *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RobotSDK>("robot_sdk");
    // 等系统稳定
    rclcpp::sleep_for(std::chrono::seconds(1));
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
