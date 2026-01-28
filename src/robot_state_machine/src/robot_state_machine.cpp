#include "robot_state_machine.hpp"

StateMachine::StateMachine(std::string node_name) 
    : Node(node_name)
    , kinematics_(std::make_shared<RobotKinematics>())
    , qos(10)
    , current_mode_(0)
    , stop_jointctrl_thread_(false)
    , jointctrl_thread_running_(false)
    , active_joint_index_(-1)
    , active_joint_speed_(0.0f)
    , stop_cartesian_thread_(false)
    , cartesian_thread_running_(false)
    , active_twist_direction_(Direction::NONE)
    , playback_stop_flag_(false)
    , teach_bag_writer_(nullptr)
    , play_bag_reader_(nullptr)
    , recording_(false)
    , velocities(6, 0.0)
    , use_tool_frame(false)
    , recorder_(100.0)  // 100Hz 录制频率
{
    // 配置 QoS
    qos.reliable();
    
    // 初始化笛卡尔速度控制相关变量
    last_twist_ = geometry_msgs::msg::Twist{};  // 初始化为零
    last_twist_time_ = std::chrono::steady_clock::now();

    // 初始化关节控制相关变量
    last_joint_cmd_time_ = std::chrono::steady_clock::now();

    // 初始化TCP偏移（默认值：无偏移）
    tcp_offset.position.x = 0.0;
    tcp_offset.position.y = 0.0;
    tcp_offset.position.z = 0.0;
    tcp_offset.orientation.x = 0.0;
    tcp_offset.orientation.y = 0.0;
    tcp_offset.orientation.z = 0.0;
    tcp_offset.orientation.w = 1.0;
    
    // 创建订阅
    initializeSubscriptions();
    
    // 创建发布
    initializePublishers();
    
    // 创建 Action 客户端
    client_ = rclcpp_action::create_client<FollowJointTrajectory>(
        this, "/arm_controller/follow_joint_trajectory");
}

void StateMachine::initializeSubscriptions()
{
    // 工作模式订阅
    mode_sub = this->create_subscription<std_msgs::msg::UInt8>(
        "robotic_arm_control_mode", qos, 
        std::bind(&StateMachine::working_mode_callback, this, std::placeholders::_1));
    
    // 动作订阅
    jointctrl_sub_ = this->create_subscription<robot_interfaces::msg::KeyPressedAction>(
        "jointctrl_action", qos, 
        std::bind(&StateMachine::jointctrl_action_callback, this, std::placeholders::_1));
    
    cartesian_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
        "cartesian_action", qos, 
        std::bind(&StateMachine::cartesian_action_callback, this, std::placeholders::_1));
    
    cartesian_position_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
        "cartesian_position_action", qos, 
        std::bind(&StateMachine::cartesian_position_action_callback, this, std::placeholders::_1));
    
    movej_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
        "movej_action", qos, 
        std::bind(&StateMachine::movej_action_callback, this, std::placeholders::_1));
    
    movel_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
        "movel_action", qos, 
        std::bind(&StateMachine::movel_action_callback, this, std::placeholders::_1));
    
    teach_sub_ = this->create_subscription<std_msgs::msg::String>(
        "teach_action", qos, 
        std::bind(&StateMachine::teach_action_callback, this, std::placeholders::_1));
    
    teachrepeat_sub_ = this->create_subscription<std_msgs::msg::String>(
        "teachrepeat_action", qos, 
        std::bind(&StateMachine::teach_repeat_callback, this, std::placeholders::_1));
    
    gripper_sub_ = this->create_subscription<robot_interfaces::msg::GripperControl>(
        "gripper_action", qos, 
        std::bind(&StateMachine::gripper_action_callback, this, std::placeholders::_1));
    
    // 状态订阅
    joint_states_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", 10, 
        std::bind(&StateMachine::joint_states_callback, this, std::placeholders::_1));
    
    gravity_torque_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "gravity_torque", 10, 
        std::bind(&StateMachine::gravity_torque_callback, this, std::placeholders::_1));
    
    angular_vel_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
        "joint_velocity", qos, 
        std::bind(&StateMachine::angular_vel_callback, this, std::placeholders::_1));
    
    // 参数订阅
    usr_param_sub_ = this->create_subscription<robot_interfaces::msg::GenericMotorParameter>(
        "usr_param_set", 10, 
        std::bind(&StateMachine::usr_param_callback, this, std::placeholders::_1));
    
    // 工具配置订阅
    tool_config_sub_ = this->create_subscription<robot_interfaces::msg::ToolConfig>(
        "/tool_config", 10,
        std::bind(&StateMachine::tool_config_callback, this, std::placeholders::_1));
}

void StateMachine::initializePublishers()
{
    // 控制消息发布
    motor_msg_pub = this->create_publisher<robot_interfaces::msg::RobotControlMsg>(
        "motor_control_msg", 10);
    
    motor_op_pub_ = this->create_publisher<robot_interfaces::msg::GenericMotorOperation>(
        "motor_operation_cmd", 10);
    
    gripper_msg_pub = this->create_publisher<robot_interfaces::msg::GripperControl>(
        "gripper_control_msg", 10);
    
    // 参数发布
    usr_param_pub = this->create_publisher<robot_interfaces::msg::GenericMotorParameter>(
        "motor_parameter_cmd", 10);
    
    // 状态发布
    button_states_pub = this->create_publisher<std_msgs::msg::UInt8>(
        "button_status_cmd", 10);
    
    cer_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "cartesian_velocity_cmd", 10);
    
    // 轨迹发布
    raw_traj_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "/raw_joint_trajectory", 10);
    
    // 记录发布
    record_pub_ = this->create_publisher<std_msgs::msg::String>(
        "status_record", 10);
    
    // warn_reach_limit发布
    warn_reach_limit_pub_ = this->create_publisher<std_msgs::msg::Bool>(
        "warn_reach_limit", 10);
}

void StateMachine::post_init()
{
    kinematics_->initialize(shared_from_this()); // 安全地使用 shared_from_this()
}
int main(int argc, char const *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<StateMachine>("robot_state_mechine");
    node->post_init();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
