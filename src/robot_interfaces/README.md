# robot_interfaces 功能包文档

## 一、功能包使用

### 1.1 功能概述
`robot_interfaces` 是整个机械臂控制系统的接口定义包，提供了所有自定义的消息（Message）、服务（Service）和动作（Action）接口定义。其他功能包通过引用这些接口进行通信。

### 1.2 编译方法
```bash
cd /home/zwh/work/1.code_git/1230
colcon build --packages-select robot_interfaces
source install/setup.bash
```

### 1.3 依赖项
- std_msgs
- geometry_msgs
- sensor_msgs
- trajectory_msgs
- tf2_ros
- tf2_geometry_msgs

### 1.4 使用示例

#### Python 使用示例
```python
from robot_interfaces.msg import RobotControlMsg, ToolConfig
from robot_interfaces.srv import SdkRecv, ComputeGravity

# 创建消息
msg = RobotControlMsg()
msg.motor_enable_flag = [True] * 6
msg.motor_mode = [1] * 6  # 位置模式
msg.position = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

# 调用服务
client = self.create_client(SdkRecv, '/sdk_cmd')
request = SdkRecv.Request()
request.working_mode = 3  # MOVE_J
future = client.call_async(request)
```

#### C++ 使用示例
```cpp
#include "robot_interfaces/msg/robot_control_msg.hpp"
#include "robot_interfaces/srv/sdk_recv.hpp"

// 创建消息
auto msg = robot_interfaces::msg::RobotControlMsg();
msg.motor_enable_flag = {true, true, true, true, true, true};
msg.motor_mode = {1, 1, 1, 1, 1, 1};

// 调用服务
auto client = node->create_client<robot_interfaces::srv::SdkRecv>("/sdk_cmd");
auto request = std::make_shared<robot_interfaces::srv::SdkRecv::Request>();
request->working_mode = 3;
```

---

## 二、功能包架构说明

### 2.1 包类型
- **包类型**: `ament_cmake`
- **编程语言**: 接口定义（IDL）
- **构建系统**: CMake + rosidl

### 2.2 目录结构
```
robot_interfaces/
├── CMakeLists.txt
├── package.xml
├── msg/                    # 消息定义
│   ├── RobotControlMsg.msg
│   ├── MotorFdb.msg
│   ├── GripperControl.msg
│   ├── KeyPressedAction.msg
│   ├── GenericMotorParameter.msg
│   ├── GenericMotorOperation.msg
│   ├── ToolConfig.msg
│   ├── StateAction.msg
│   ├── MoveCAction.msg
│   ├── ArmState.msg
│   ├── QtRecv.msg
│   ├── QtPub.msg
│   └── LineMsg.msg
├── srv/                    # 服务定义
│   ├── SdkRecv.srv
│   ├── ComputeGravity.srv
│   └── ComputeIK.srv
└── action/                 # 动作定义（如有）
```

### 2.3 核心接口说明

#### 消息定义

##### RobotControlMsg.msg
用于电机底层控制的核心消息。
```
bool[] motor_enable_flag      # 电机使能标志（6个）
uint8[] motor_mode            # 电机控制模式（1:位置, 2:速度, 3:力矩）
float64[] position            # 目标位置（弧度）
float64[] velocity            # 目标速度（rad/s）
float64[] effort              # 目标力矩（Nm）
float64[] kp                  # 位置增益
float64[] kd                  # 速度增益
```

##### ToolConfig.msg
工具（末端执行器）配置。
```
string name                   # 工具名称
string parent_frame           # 父坐标系（通常是 tool0）
geometry_msgs/Pose tcp_offset # TCP 偏移（相对父坐标系）
float64 mass                  # 工具质量（kg）
geometry_msgs/Point com       # 质心位置（相对 TCP，米）
```

##### GripperControl.msg
夹爪控制消息。
```
uint8 type                    # 夹爪类型（0:智元, 1:大寰, 2:透传）
float64 position              # 目标位置
float64 velocity              # 目标速度
float64 effort                # 目标力
uint8[] data                  # 透传数据
```

##### KeyPressedAction.msg
键盘/手动控制动作。
```
int32 key_code                # 按键代码
bool is_pressed               # 按下/释放
bool use_tool_frame           # 是否使用工具坐标系
```

##### GenericMotorParameter.msg
通用电机参数设置。
```
uint8 motor_id                # 电机ID（1-6）
uint8 command_type            # 命令类型
float64 float_value           # 浮点值
int32 int_value               # 整型值
```

##### StateAction.msg
状态保存/删除操作。
```
string state_name             # 状态名称
uint8 operation_mode          # 操作模式（0:SAVE, 1:DELETE）
```

##### MoveCAction.msg
圆弧运动消息。
```
float64[] via_point           # 途经点（6维：x,y,z,rx,ry,rz）
float64[] end_point           # 终点（6维）
```

#### 服务定义

##### SdkRecv.srv
SDK 命令接收服务，外部应用程序通过此服务控制机械臂。

**Request**:
```
uint8 working_mode            # 工作模式
  # 0: BACKTOSTART
  # 1: DISABLE
  # 2: TEACH
  # 3: JOINTCONTROL
  # 4: CARTESIAN
  # 5: MOVEJ
  # 6: MOVEL
  # 7: MOVEC
  # 8: TEACHREPEAT
  # 9: STATEOPERATION
  # 10: LOADSTATE
  # 11: BACKTOINITIAL

robot_interfaces/GripperControl gripper_goal
float64[] joint_angles_goal   # 目标关节角度（度）
float64[] arm_pose_goal       # 目标笛卡尔位姿（x,y,z,rx,ry,rz）
uint8[] gripper_data          # 夹爪数据
uint8 gripper_type            # 夹爪类型
uint8 joint_idx               # 关节索引
int8 vel_dir                  # 速度方向
robot_interfaces/GenericMotorParameter usr_param
float64[] motion_config       # 运动配置（速度、加速度等）
```

**Response**:
```
bool success                  # 执行成功标志
float64[] cur_joint_angles    # 当前关节角度（度）
float64[] cur_pos             # 当前笛卡尔位置
```

##### ComputeGravity.srv
批量重力补偿计算服务。

**Request**:
```
sensor_msgs/JointState[] joint_trajectory  # 关节轨迹点序列
```

**Response**:
```
sensor_msgs/JointState[] efforts           # 对应的重力补偿力矩序列
```

##### ComputeIK.srv
逆运动学求解服务（具体定义需查看源文件）。

---

## 三、功能包话题说明

### 3.1 说明
`robot_interfaces` 本身不发布或订阅话题，它仅提供接口定义。以下是使用这些接口的常见话题：

### 3.2 常用话题列表

#### 使用 RobotControlMsg 的话题
| 话题名称 | 消息类型 | 发布者 | 订阅者 | 说明 |
|---------|---------|-------|-------|------|
| `/motor_control_msg` | RobotControlMsg | robot_state_machine | robot_driver | 电机控制命令 |

#### 使用 GripperControl 的话题
| 话题名称 | 消息类型 | 发布者 | 订阅者 | 说明 |
|---------|---------|-------|-------|------|
| `/gripper_control_msg` | GripperControl | robot_state_machine | robot_driver | 夹爪控制命令 |
| `/gripper_action` | GripperControl | robot_sdk/robot_input | robot_state_machine | 夹爪动作请求 |

#### 使用 ToolConfig 的话题
| 话题名称 | 消息类型 | 发布者 | 订阅者 | 说明 |
|---------|---------|-------|-------|------|
| `/tool_config` | ToolConfig | 外部节点 | gravity_compensator | 工具配置更新 |

#### 使用 KeyPressedAction 的话题
| 话题名称 | 消息类型 | 发布者 | 订阅者 | 说明 |
|---------|---------|-------|-------|------|
| `/jointctrl_action` | KeyPressedAction | robot_input | robot_state_machine | 关节控制动作 |
| `/cartesian_action` | KeyPressedAction | robot_input | robot_state_machine | 笛卡尔控制动作 |

#### 使用 GenericMotorParameter 的话题
| 话题名称 | 消息类型 | 发布者 | 订阅者 | 说明 |
|---------|---------|-------|-------|------|
| `/motor_parameter_cmd` | GenericMotorParameter | robot_state_machine | robot_driver | 电机参数配置 |
| `/usr_param_set` | GenericMotorParameter | robot_sdk | robot_state_machine | 用户参数设置 |

#### 使用 StateAction 的话题
| 话题名称 | 消息类型 | 发布者 | 订阅者 | 说明 |
|---------|---------|-------|-------|------|
| `/sd_state_action` | StateAction | robot_input | robot_state_machine | 状态保存/删除 |

#### 使用 MoveCAction 的话题
| 话题名称 | 消息类型 | 发布者 | 订阅者 | 说明 |
|---------|---------|-------|-------|------|
| `/movec_action` | MoveCAction | robot_input | robot_state_machine | 圆弧运动命令 |

### 3.3 服务列表

| 服务名称 | 服务类型 | 服务器 | 客户端 | 说明 |
|---------|---------|-------|-------|------|
| `/sdk_cmd` | SdkRecv | robot_sdk | 外部应用 | SDK 命令接口 |
| `/compute_gravity` | ComputeGravity | gravity_compensator | robot_control | 批量重力计算 |

### 3.4 接口版本兼容性
- 基于 ROS2 Humble
- 遵循 ROS2 接口命名规范
- 向后兼容设计

---

## 附录

### 常见问题

**Q: 如何添加新的消息类型？**
A: 在 `msg/` 目录创建新的 `.msg` 文件，然后在 `CMakeLists.txt` 的 `rosidl_generate_interfaces()` 中添加。

**Q: 修改接口后需要重新编译哪些包？**
A: 需要重新编译 `robot_interfaces` 以及所有依赖它的功能包。

**Q: 如何查看接口定义？**
```bash
ros2 interface show robot_interfaces/msg/RobotControlMsg
ros2 interface show robot_interfaces/srv/SdkRecv
```

### 参考资料
- ROS2 接口文档: https://docs.ros.org/en/humble/Concepts/About-ROS-Interfaces.html
- rosidl 文档: https://github.com/ros2/rosidl
