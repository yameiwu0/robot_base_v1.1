# robot_sdk 功能包文档

## 一、功能包使用

### 1.1 功能概述
`robot_sdk` 提供 ROS 服务接口，允许外部应用程序（如 Qt GUI、Python 脚本、Web 应用）通过标准化的服务调用来控制机械臂。它是应用层和控制层之间的桥梁。

**核心功能**:
- SDK 命令接收服务
- 多种工作模式切换
- MoveJ/MoveL 运动命令转换
- 实时关节状态查询
- 参数配置接口
- TF2 坐标变换

### 1.2 启动方法

#### 单独启动
```bash
ros2 launch robot_sdk robot_sdk.launch.py
```

#### 通过 bringup 启动（推荐）
```bash
ros2 launch robot_bringup arm620_real.launch.py
```

### 1.3 依赖项
- rclcpp
- moveit_ros_planning_interface
- rosbag2
- tf2_ros
- tf2_geometry_msgs
- robot_interfaces

### 1.4 使用示例

#### Python 客户端示例

```python
import rclpy
from rclpy.node import Node
from robot_interfaces.srv import SdkRecv

class RobotSDKClient(Node):
    def __init__(self):
        super().__init__('robot_sdk_client')
        self.client = self.create_client(SdkRecv, '/sdk_cmd')

        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('等待 SDK 服务...')

    def move_j(self, joint_angles):
        """关节空间运动 (度)"""
        request = SdkRecv.Request()
        request.working_mode = 5  # MOVEJ
        request.joint_angles_goal = joint_angles
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def move_l(self, pose):
        """笛卡尔空间直线运动 (m, rad)"""
        request = SdkRecv.Request()
        request.working_mode = 6  # MOVEL
        request.arm_pose_goal = pose  # [x, y, z, rx, ry, rz]
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def get_current_state(self):
        """获取当前状态"""
        request = SdkRecv.Request()
        request.working_mode = 0  # 查询模式
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        response = future.result()
        return response.cur_joint_angles, response.cur_pos

    def control_gripper(self, position, velocity=10.0, effort=5.0):
        """控制夹爪"""
        request = SdkRecv.Request()
        request.working_mode = 3  # JOINT_CONTROL
        request.gripper_goal.type = 0  # 智元夹爪
        request.gripper_goal.position = position
        request.gripper_goal.velocity = velocity
        request.gripper_goal.effort = effort
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

# 使用示例
def main():
    rclpy.init()
    client = RobotSDKClient()

    # 移动到指定关节角度
    result = client.move_j([0.0, 30.0, -60.0, 0.0, 30.0, 0.0])
    if result.success:
        print("MoveJ 成功!")

    # 沿 x 轴移动 10cm
    current_joints, current_pose = client.get_current_state()
    target_pose = current_pose.copy()
    target_pose[0] += 0.1  # x 方向 +10cm
    result = client.move_l(target_pose)

    # 控制夹爪
    client.control_gripper(50.0)  # 闭合到 50%

    rclpy.shutdown()
```

#### C++ 客户端示例

```cpp
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/srv/sdk_recv.hpp"

class RobotSDKClient : public rclcpp::Node
{
public:
    RobotSDKClient() : Node("robot_sdk_client")
    {
        client_ = this->create_client<robot_interfaces::srv::SdkRecv>("/sdk_cmd");
    }

    bool moveJ(const std::vector<double>& joint_angles)
    {
        auto request = std::make_shared<robot_interfaces::srv::SdkRecv::Request>();
        request->working_mode = 5;  // MOVEJ
        request->joint_angles_goal = joint_angles;

        auto result = client_->async_send_request(request);

        if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), result) ==
            rclcpp::FutureReturnCode::SUCCESS)
        {
            auto response = result.get();
            return response->success;
        }
        return false;
    }

private:
    rclcpp::Client<robot_interfaces::srv::SdkRecv>::SharedPtr client_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto client = std::make_shared<RobotSDKClient>();

    std::vector<double> joints = {0.0, 30.0, -60.0, 0.0, 30.0, 0.0};
    if (client->moveJ(joints)) {
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "MoveJ 成功!");
    }

    rclcpp::shutdown();
    return 0;
}
```

### 1.5 工作模式说明

| 模式代码 | 模式名称 | 功能 | 所需参数 |
|---------|---------|------|---------|
| 0 | BACKTOSTART | 回到初始位置 | 无 |
| 1 | DISABLE | 电机失能 | 无 |
| 2 | TEACH | 示教模式 | 无 |
| 3 | JOINT_CONTROL | 关节控制 | joint_idx, vel_dir |
| 4 | CARTESIAN | 笛卡尔控制 | arm_pose_goal |
| 5 | MOVE_J | 关节空间运动 | joint_angles_goal |
| 6 | MOVE_L | 直线运动 | arm_pose_goal |
| 7 | MOVE_C | 圆弧运动 | via_point, end_point |
| 8 | TEACHREPEAT | 示教重复 | bag_name |

---

## 二、功能包架构说明

### 2.1 包类型
- **包类型**: `ament_cmake`
- **编程语言**: C++
- **构建系统**: CMake

### 2.2 目录结构
```
robot_sdk/
├── CMakeLists.txt
├── package.xml
├── launch/
│   └── robot_sdk.launch.py
├── include/robot_sdk/
│   └── robot_sdk.hpp              # SDK 主类
└── src/
    └── robot_sdk.cpp              # SDK 实现
```

### 2.3 核心类说明

#### RobotSDK（SDK 主类）

**主要成员变量**:
```cpp
rclcpp::Service<robot_interfaces::srv::SdkRecv>::SharedPtr sdk_service_;
rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;

// 发布者
rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr mode_pub_;
rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr movej_pub_;
rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr movel_pub_;
rclcpp::Publisher<robot_interfaces::msg::KeyPressedAction>::SharedPtr jointctrl_pub_;
rclcpp::Publisher<robot_interfaces::msg::GripperControl>::SharedPtr gripper_pub_;

// MoveIt 接口
moveit::planning_interface::MoveGroupInterface move_group_;

// TF2
std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

// 当前状态
sensor_msgs::msg::JointState current_joint_state_;
geometry_msgs::msg::Pose current_pose_;
```

**关键方法**:

##### `handleSdkCommand(...)`
处理 SDK 服务请求

```cpp
void handleSdkCommand(
    const std::shared_ptr<robot_interfaces::srv::SdkRecv::Request> request,
    std::shared_ptr<robot_interfaces::srv::SdkRecv::Response> response)
{
    RCLCPP_INFO(this->get_logger(), "收到 SDK 命令: 模式 %d", request->working_mode);

    switch (request->working_mode) {
        case 0:  // BACKTOSTART
            handleBackToStart(response);
            break;
        case 1:  // DISABLE
            handleDisable(response);
            break;
        case 5:  // MOVE_J
            handleMoveJ(request, response);
            break;
        case 6:  // MOVE_L
            handleMoveL(request, response);
            break;
        case 3:  // JOINT_CONTROL
            handleJointControl(request, response);
            break;
        // ...
        default:
            response->success = false;
            RCLCPP_WARN(this->get_logger(), "未知模式: %d", request->working_mode);
    }

    // 填充当前状态
    response->cur_joint_angles = getCurrentJointAngles();
    response->cur_pos = getCurrentPose();
}
```

##### `handleMoveJ(...)`
处理关节空间运动

```cpp
void handleMoveJ(
    const std::shared_ptr<robot_interfaces::srv::SdkRecv::Request> request,
    std::shared_ptr<robot_interfaces::srv::SdkRecv::Response> response)
{
    // 1. 切换到 MOVEJ 模式
    auto mode_msg = std_msgs::msg::UInt8();
    mode_msg.data = 5;
    mode_pub_->publish(mode_msg);

    // 2. 等待模式切换
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // 3. 发布目标关节角度
    auto movej_msg = std_msgs::msg::Float64MultiArray();
    movej_msg.data = request->joint_angles_goal;  // 度
    movej_pub_->publish(movej_msg);

    // 4. 等待执行完成（可选：监控状态）
    bool success = waitForMotionComplete();

    response->success = success;
}
```

##### `handleMoveL(...)`
处理直线运动

```cpp
void handleMoveL(
    const std::shared_ptr<robot_interfaces::srv::SdkRecv::Request> request,
    std::shared_ptr<robot_interfaces::srv::SdkRecv::Response> response)
{
    // 1. 解析目标位姿
    geometry_msgs::msg::Pose target_pose;
    target_pose.position.x = request->arm_pose_goal[0];
    target_pose.position.y = request->arm_pose_goal[1];
    target_pose.position.z = request->arm_pose_goal[2];

    // RPY 转四元数
    tf2::Quaternion q;
    q.setRPY(request->arm_pose_goal[3],  // roll
             request->arm_pose_goal[4],  // pitch
             request->arm_pose_goal[5]); // yaw
    target_pose.orientation = tf2::toMsg(q);

    // 2. 计算相对偏移
    auto offset = calculateOffset(current_pose_, target_pose);

    // 3. 切换到 MOVEL 模式
    auto mode_msg = std_msgs::msg::UInt8();
    mode_msg.data = 6;
    mode_pub_->publish(mode_msg);

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // 4. 发布偏移
    auto movel_msg = std_msgs::msg::Float64MultiArray();
    movel_msg.data = offset;
    movel_pub_->publish(movel_msg);

    response->success = waitForMotionComplete();
}
```

##### `handleJointControl(...)`
处理关节控制（单轴点动）

```cpp
void handleJointControl(
    const std::shared_ptr<robot_interfaces::srv::SdkRecv::Request> request,
    std::shared_ptr<robot_interfaces::srv::SdkRecv::Response> response)
{
    // 1. 切换到关节控制模式
    auto mode_msg = std_msgs::msg::UInt8();
    mode_msg.data = 3;
    mode_pub_->publish(mode_msg);

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // 2. 发布关节控制命令
    auto jointctrl_msg = robot_interfaces::msg::KeyPressedAction();
    jointctrl_msg.key_code = request->joint_idx;     // 关节索引 (0-5)
    jointctrl_msg.is_pressed = (request->vel_dir != 0);  // 方向
    jointctrl_pub_->publish(jointctrl_msg);

    response->success = true;
}
```

##### `jointStateCallback(...)`
更新当前关节状态

```cpp
void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    current_joint_state_ = *msg;

    // 使用 MoveIt 正运动学计算当前位姿
    move_group_.setJointValueTarget(msg->position);
    current_pose_ = move_group_.getCurrentPose().pose;
}
```

##### `getCurrentJointAngles()`
获取当前关节角度（度）

```cpp
std::vector<double> getCurrentJointAngles()
{
    std::vector<double> angles_deg;
    for (double angle_rad : current_joint_state_.position) {
        angles_deg.push_back(angle_rad * 180.0 / M_PI);
    }
    return angles_deg;
}
```

##### `getCurrentPose()`
获取当前笛卡尔位姿

```cpp
std::vector<double> getCurrentPose()
{
    // 位置 (m)
    double x = current_pose_.position.x;
    double y = current_pose_.position.y;
    double z = current_pose_.position.z;

    // 四元数转 RPY (rad)
    tf2::Quaternion q(
        current_pose_.orientation.x,
        current_pose_.orientation.y,
        current_pose_.orientation.z,
        current_pose_.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);

    return {x, y, z, roll, pitch, yaw};
}
```

##### `calculateOffset(...)`
计算位姿偏移

```cpp
std::vector<double> calculateOffset(
    const geometry_msgs::msg::Pose& current,
    const geometry_msgs::msg::Pose& target)
{
    double dx = target.position.x - current.position.x;
    double dy = target.position.y - current.position.y;
    double dz = target.position.z - current.position.z;

    // 姿态差（简化：直接计算 RPY 差）
    tf2::Quaternion q_current(current.orientation.x, current.orientation.y,
                              current.orientation.z, current.orientation.w);
    tf2::Quaternion q_target(target.orientation.x, target.orientation.y,
                             target.orientation.z, target.orientation.w);

    double roll_c, pitch_c, yaw_c;
    double roll_t, pitch_t, yaw_t;
    tf2::Matrix3x3(q_current).getRPY(roll_c, pitch_c, yaw_c);
    tf2::Matrix3x3(q_target).getRPY(roll_t, pitch_t, yaw_t);

    double drx = roll_t - roll_c;
    double dry = pitch_t - pitch_c;
    double drz = yaw_t - yaw_c;

    return {dx, dy, dz, drx, dry, drz};
}
```

### 2.4 数据流图

```
外部应用 (Python/C++/Qt/Web)
    ↓ (调用 /sdk_cmd 服务)
RobotSDK::handleSdkCommand()
    ↓
┌─────────────────────────────┐
│  解析命令和参数              │
└──────────┬──────────────────┘
           │
           v
    ┌──────┴──────┬──────┬──────┬──────┐
    │             │      │      │      │
    v             v      v      v      v
MOVEJ        MOVEL  JOINTCTL GRIPPER ...
    │             │      │      │
    v             v      v      v
发布话题     发布话题  发布话题 发布话题
    │             │      │      │
    └─────────────┴──────┴──────┴──────>
                  │
                  v
        robot_state_machine (处理)
```

### 2.5 TF2 坐标变换

```cpp
// 获取 base 到 tool0 的变换
geometry_msgs::msg::TransformStamped transform;
try {
    transform = tf_buffer_->lookupTransform(
        "base_link", "tool0",
        tf2::TimePointZero);

    // 提取位姿
    geometry_msgs::msg::Pose pose;
    pose.position.x = transform.transform.translation.x;
    pose.position.y = transform.transform.translation.y;
    pose.position.z = transform.transform.translation.z;
    pose.orientation = transform.transform.rotation;
}
catch (tf2::TransformException &ex) {
    RCLCPP_WARN(this->get_logger(), "%s", ex.what());
}
```

---

## 三、功能包话题说明

### 3.1 订阅话题

| 话题名称 | 消息类型 | 频率 | 说明 |
|---------|---------|-----|------|
| `/joint_states` | sensor_msgs/JointState | 100Hz | 关节状态（用于查询当前位置） |

### 3.2 发布话题

| 话题名称 | 消息类型 | 频率 | 说明 |
|---------|---------|-----|------|
| `/robotic_arm_control_mode` | std_msgs/UInt8 | 事件触发 | 工作模式切换 |
| `/movej_action` | std_msgs/Float64MultiArray | 事件触发 | 关节空间运动目标 |
| `/movel_action` | std_msgs/Float64MultiArray | 事件触发 | 直线运动偏移 |
| `/motion_config` | std_msgs/Float64MultiArray | 事件触发 | 运动配置（速度/加速度） |
| `/teach_action` | std_msgs/String | 事件触发 | 示教操作命令 |
| `/teachrepeat_action` | std_msgs/String | 事件触发 | 示教重复命令 |
| `/usr_param_set` | robot_interfaces/GenericMotorParameter | 事件触发 | 用户参数设置 |
| `/motor_parameter_get` | std_msgs/UInt8 | 事件触发 | 参数查询请求 |
| `/jointctrl_action` | robot_interfaces/KeyPressedAction | 事件触发 | 关节控制动作 |
| `/gripper_action` | robot_interfaces/GripperControl | 事件触发 | 夹爪控制 |
| `/plan_state` | std_msgs/Bool | 事件触发 | 规划状态 |

### 3.3 服务

| 服务名称 | 服务类型 | 角色 | 说明 |
|---------|---------|-----|------|
| `/sdk_cmd` | robot_interfaces/SdkRecv | 服务器 | SDK 命令接收 |

### 3.4 服务详细说明

#### /sdk_cmd 服务

**服务类型**: `robot_interfaces/srv/SdkRecv`

**Request 字段**:
```cpp
uint8 working_mode                    // 工作模式 (0-11)
robot_interfaces/GripperControl gripper_goal  // 夹爪目标
float64[] joint_angles_goal           // 关节角度目标 (度)
float64[] arm_pose_goal               // 笛卡尔位姿 [x,y,z,rx,ry,rz]
uint8[] gripper_data                  // 夹爪数据
uint8 gripper_type                    // 夹爪类型
uint8 joint_idx                       // 关节索引 (0-5)
int8 vel_dir                          // 速度方向 (-1/0/1)
robot_interfaces/GenericMotorParameter usr_param  // 用户参数
float64[] motion_config               // 运动配置 [vel_scale, acc_scale]
```

**Response 字段**:
```cpp
bool success                          // 执行成功标志
float64[] cur_joint_angles            // 当前关节角度 (度)
float64[] cur_pos                     // 当前笛卡尔位置 [x,y,z,rx,ry,rz]
```

### 3.5 使用示例（详细）

#### 示例1: MoveJ 到指定角度
```python
request = SdkRecv.Request()
request.working_mode = 5  # MOVEJ
request.joint_angles_goal = [0.0, 30.0, -60.0, 0.0, 30.0, 0.0]  # 度
response = client.call(request)
print(f"成功: {response.success}")
print(f"当前角度: {response.cur_joint_angles}")
```

#### 示例2: MoveL 到绝对位置
```python
request = SdkRecv.Request()
request.working_mode = 6  # MOVEL
request.arm_pose_goal = [0.3, 0.1, 0.4, 0.0, 1.57, 0.0]  # [m, m, m, rad, rad, rad]
response = client.call(request)
```

#### 示例3: 单轴点动
```python
# 关节2 正向运动
request = SdkRecv.Request()
request.working_mode = 3  # JOINT_CONTROL
request.joint_idx = 1     # 关节2 (索引从0开始)
request.vel_dir = 1       # 正向
response = client.call(request)

# 停止运动
request.vel_dir = 0
response = client.call(request)
```

#### 示例4: 控制夹爪
```python
request = SdkRecv.Request()
request.working_mode = 3  # 使用 JOINT_CONTROL 模式发送夹爪命令
request.gripper_goal.type = 0       # 智元夹爪
request.gripper_goal.position = 80.0  # 闭合到 80%
request.gripper_goal.velocity = 20.0
request.gripper_goal.effort = 10.0
response = client.call(request)
```

#### 示例5: 配置运动参数
```python
request = SdkRecv.Request()
request.working_mode = 5  # MOVEJ
request.motion_config = [0.5, 0.3]  # [速度缩放=50%, 加速度缩放=30%]
request.joint_angles_goal = [0.0, 45.0, -90.0, 0.0, 45.0, 0.0]
response = client.call(request)
```

---

## 附录

### A. 完整 Python SDK 封装

```python
#!/usr/bin/env python3
"""
robot_sdk_wrapper.py - 机械臂 SDK 封装
"""

import rclpy
from rclpy.node import Node
from robot_interfaces.srv import SdkRecv
from robot_interfaces.msg import GripperControl
import time

class RobotArm:
    """机械臂控制类"""

    def __init__(self, node_name='robot_arm_controller'):
        rclpy.init()
        self.node = Node(node_name)
        self.client = self.node.create_client(SdkRecv, '/sdk_cmd')

        # 等待服务
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info('等待 SDK 服务...')

    def _call_service(self, request):
        """调用服务并返回结果"""
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future)
        return future.result()

    def move_j(self, joints, vel_scale=0.5, acc_scale=0.5):
        """
        关节空间运动
        :param joints: [j1, j2, j3, j4, j5, j6] (度)
        :param vel_scale: 速度缩放 (0-1)
        :param acc_scale: 加速度缩放 (0-1)
        :return: 是否成功
        """
        req = SdkRecv.Request()
        req.working_mode = 5
        req.joint_angles_goal = joints
        req.motion_config = [vel_scale, acc_scale]
        resp = self._call_service(req)
        return resp.success

    def move_l(self, pose, vel_scale=0.5, acc_scale=0.5):
        """
        直线运动
        :param pose: [x, y, z, rx, ry, rz] (m, rad)
        :param vel_scale: 速度缩放
        :param acc_scale: 加速度缩放
        :return: 是否成功
        """
        req = SdkRecv.Request()
        req.working_mode = 6
        req.arm_pose_goal = pose
        req.motion_config = [vel_scale, acc_scale]
        resp = self._call_service(req)
        return resp.success

    def get_state(self):
        """
        获取当前状态
        :return: (关节角度, 笛卡尔位姿)
        """
        req = SdkRecv.Request()
        req.working_mode = 0
        resp = self._call_service(req)
        return resp.cur_joint_angles, resp.cur_pos

    def enable(self):
        """使能电机"""
        req = SdkRecv.Request()
        req.working_mode = 0  # BACKTOSTART 会自动使能
        return self._call_service(req).success

    def disable(self):
        """失能电机"""
        req = SdkRecv.Request()
        req.working_mode = 1
        return self._call_service(req).success

    def gripper_open(self):
        """打开夹爪"""
        return self.gripper_move(0.0)

    def gripper_close(self):
        """关闭夹爪"""
        return self.gripper_move(100.0)

    def gripper_move(self, position, velocity=20.0, effort=10.0):
        """
        夹爪运动
        :param position: 位置 (0-100)
        :param velocity: 速度
        :param effort: 力
        """
        req = SdkRecv.Request()
        req.working_mode = 3
        req.gripper_goal.type = 0  # 智元夹爪
        req.gripper_goal.position = position
        req.gripper_goal.velocity = velocity
        req.gripper_goal.effort = effort
        return self._call_service(req).success

    def shutdown(self):
        """关闭节点"""
        self.node.destroy_node()
        rclpy.shutdown()

# 使用示例
if __name__ == '__main__':
    robot = RobotArm()

    try:
        # 获取当前状态
        joints, pose = robot.get_state()
        print(f"当前关节角度: {joints}")
        print(f"当前位姿: {pose}")

        # 移动到 Home 位置
        print("移动到 Home 位置...")
        robot.move_j([0, 0, 0, 0, 0, 0])
        time.sleep(3)

        # 移动到指定角度
        print("移动到工作位置...")
        robot.move_j([0, 30, -60, 0, 30, 0])
        time.sleep(3)

        # 夹爪操作
        print("打开夹爪...")
        robot.gripper_open()
        time.sleep(1)

        print("关闭夹爪...")
        robot.gripper_close()
        time.sleep(1)

    finally:
        robot.shutdown()
```

### B. 常见问题

**Q: 服务调用超时？**
A: 检查：
1. robot_sdk 节点是否运行
2. robot_state_machine 是否正常
3. 网络连接

**Q: MoveJ/MoveL 失败？**
A: 可能原因：
1. 目标不可达
2. 与障碍物碰撞
3. 关节限位
4. MoveIt 规划失败

**Q: 关节角度单位？**
A: SDK 接口使用**度**，内部会转换为弧度。

### C. 参考资料
- ROS2 Services: https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Services/Understanding-ROS2-Services.html
- TF2: https://docs.ros.org/en/humble/Tutorials/Intermediate/Tf2/Tf2-Main.html
