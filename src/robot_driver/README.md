# robot_driver 功能包文档

## 一、功能包使用

### 1.1 功能概述
`robot_driver` 是机械臂底层 CAN 总线通信驱动包，负责与电机控制器进行实时通信。它接收上层控制命令并通过 CAN/CAN-FD 协议发送给电机，同时以 100Hz 频率发布关节状态反馈。

**核心功能**:
- CAN/CAN-FD 总线通信
- 实时电机状态反馈（100Hz）
- 多种电机控制模式（位置/速度/力矩）
- 夹爪控制（支持智元、大寰等多种夹爪）
- 电机参数在线配置
- 按钮事件处理

### 1.2 启动方法

#### 单独启动
```bash
ros2 launch robot_driver robot_driver.launch.py use_canfd:=true
```

#### 参数说明
- `use_canfd`: 是否使用 CAN-FD 协议（默认：true）
  - true: CAN-FD 模式（更高带宽）
  - false: 传统 CAN 模式

#### 通过 bringup 启动（推荐）
```bash
# ARM620 真机
ros2 launch robot_bringup arm620_real.launch.py

# ARM380 真机
ros2 launch robot_bringup arm380_real.launch.py
```

### 1.3 依赖项
- rclcpp
- sensor_msgs
- trajectory_msgs
- robot_interfaces
- Linux SocketCAN

### 1.4 硬件要求
- CAN 接口设备（如 USB-CAN 适配器）
- 电机控制器支持 CAN 2.0 或 CAN-FD 协议
- Linux 内核支持 SocketCAN

### 1.5 使用示例

#### 查看关节状态
```bash
ros2 topic echo /joint_states
```

#### 发送电机控制命令
```python
from robot_interfaces.msg import RobotControlMsg
import rclpy
from rclpy.node import Node

class MotorController(Node):
    def __init__(self):
        super().__init__('motor_controller')
        self.pub = self.create_publisher(RobotControlMsg, '/motor_control_msg', 10)

    def send_position_command(self, positions):
        msg = RobotControlMsg()
        msg.motor_enable_flag = [True] * 6
        msg.motor_mode = [1] * 6  # 位置模式
        msg.position = positions
        msg.kp = [50.0] * 6
        msg.kd = [5.0] * 6
        self.pub.publish(msg)
```

#### 控制夹爪
```python
from robot_interfaces.msg import GripperControl

msg = GripperControl()
msg.type = 0  # 智元夹爪
msg.position = 50.0  # 目标位置
msg.velocity = 10.0  # 速度
msg.effort = 5.0     # 力
gripper_pub.publish(msg)
```

### 1.6 故障排查

#### CAN 设备检查
```bash
# 查看 CAN 接口
ip link show can0

# 启动 CAN 接口（500kbps）
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up

# 查看 CAN 报文
candump can0
```

#### 常见问题
1. **无法打开 CAN 设备**: 检查 CAN 设备是否正确连接并启动
2. **关节状态不更新**: 检查 CAN 通信是否正常
3. **电机不响应**: 检查电机控制器电源和使能状态

---

## 二、功能包架构说明

### 2.1 包类型
- **包类型**: `ament_cmake`
- **编程语言**: C++
- **构建系统**: CMake

### 2.2 目录结构
```
robot_driver/
├── CMakeLists.txt
├── package.xml
├── launch/
│   └── robot_driver.launch.py      # 驱动启动文件
├── include/robot_driver/
│   ├── robot_can_node.hpp           # CAN 节点主类
│   ├── can_receiver_driver.hpp      # CAN 接收驱动
│   ├── can_sender_driver.hpp        # CAN 发送驱动
│   ├── robot_can_driver.hpp         # CAN 驱动封装
│   ├── native_socketcan.hpp         # SocketCAN 接口
│   ├── can_gripper.hpp              # 夹爪驱动
│   ├── motor_status_recorder.hpp    # 电机状态记录器
│   └── common_defs.hpp              # 通用定义
└── src/
    ├── robot_can_node.cpp           # 主节点实现
    ├── can_receiver_driver.cpp      # 接收驱动实现
    ├── can_sender_driver.cpp        # 发送驱动实现
    ├── robot_can_driver.cpp         # 驱动封装实现
    └── robot_traj_control.cpp       # 轨迹控制实现
```

### 2.3 核心类说明

#### RobotCanNode（主节点类）
**职责**:
- ROS2 节点管理
- 话题订阅与发布
- CAN 驱动初始化
- 定时器管理（100Hz 状态发布）

**关键方法**:
```cpp
RobotCanNode();                      // 构造函数
void jointStatePublishCallback();    // 关节状态发布回调（100Hz）
void motorCmdCallback(...);          // 电机命令回调
void gripperControlCallback(...);    // 夹爪控制回调
void motorParameterCallback(...);    // 电机参数回调
void jointTrajectoryCallback(...);   // 关节轨迹回调
```

#### CanReceiverDriver（CAN 接收驱动）
**职责**:
- CAN 报文接收
- 电机状态解析
- 数据缓冲管理

**关键方法**:
```cpp
void receiveThread();                // 接收线程
void parseMotorFeedback(...);        // 解析电机反馈
void updateJointState(...);          // 更新关节状态
```

#### CanSenderDriver（CAN 发送驱动）
**职责**:
- CAN 报文发送
- 命令编码
- 发送队列管理

**关键方法**:
```cpp
void sendMotorCommand(...);          // 发送电机命令
void sendGripperCommand(...);        // 发送夹爪命令
void sendParameterCommand(...);      // 发送参数命令
```

#### NativeSocketCAN（SocketCAN 接口）
**职责**:
- Linux SocketCAN API 封装
- CAN 帧收发
- 错误处理

**关键方法**:
```cpp
int open(const char *device);        // 打开 CAN 设备
int send(can_frame &frame);          // 发送 CAN 帧
int receive(can_frame &frame);       // 接收 CAN 帧
void close();                        // 关闭 CAN 设备
```

### 2.4 数据流图

```
ROS2 话题层
    ↓ (订阅控制命令)
RobotCanNode
    ↓
CanSenderDriver
    ↓ (编码)
NativeSocketCAN
    ↓ (CAN 帧)
CAN 总线
    ↓
电机控制器
    ↓ (反馈)
CAN 总线
    ↓
NativeSocketCAN
    ↓
CanReceiverDriver
    ↓ (解析)
RobotCanNode
    ↓ (发布关节状态)
ROS2 话题层
```

### 2.5 线程模型

```
主线程:
  - ROS2 事件循环
  - 话题发布（100Hz 定时器）
  - 话题订阅回调

CAN 接收线程:
  - 持续接收 CAN 报文
  - 解析电机反馈数据
  - 更新内部状态缓冲区

CAN 发送线程:
  - 处理发送队列
  - 编码并发送 CAN 报文
  - 发送频率控制
```

### 2.6 电机控制模式

| 模式代码 | 模式名称 | 说明 |
|---------|---------|------|
| 1 | 位置控制 | PD 位置控制，需提供 position, kp, kd |
| 2 | 速度控制 | 速度控制，需提供 velocity |
| 3 | 力矩控制 | 力矩控制，需提供 effort |
| 4 | MIT 模式 | MIT 电机模式（位置+速度+力矩） |

---

## 三、功能包话题说明

### 3.1 订阅话题

| 话题名称 | 消息类型 | 频率 | 说明 |
|---------|---------|-----|------|
| `/motor_cmd` | sensor_msgs/JointState | 按需 | 简单电机命令（位置/速度/力矩） |
| `/motor_control_msg` | robot_interfaces/RobotControlMsg | 按需 | 完整电机控制消息（推荐使用） |
| `/gripper_control_msg` | robot_interfaces/GripperControl | 按需 | 夹爪控制命令 |
| `/motor_parameter_cmd` | robot_interfaces/GenericMotorParameter | 按需 | 电机参数设置（PID、限位等） |
| `/debug_parameter_cmd` | robot_interfaces/GenericMotorParameter | 按需 | 调试参数设置 |
| `/motor_operation_cmd` | robot_interfaces/GenericMotorOperation | 按需 | 电机操作命令（清零、校准等） |
| `/button_status_cmd` | std_msgs/UInt8 | 按需 | 按钮状态命令 |
| `/motor_parameter_get` | std_msgs/UInt8 | 按需 | 参数获取请求 |
| `/debug_parameter_get` | std_msgs/UInt8 | 按需 | 调试参数获取请求 |
| `/joint_trajectory` | trajectory_msgs/JointTrajectory | 按需 | 关节轨迹执行 |
| `/status_record` | std_msgs/String | 按需 | 状态记录命令 |

### 3.2 发布话题

| 话题名称 | 消息类型 | 频率 | 说明 |
|---------|---------|-----|------|
| `/joint_states` | sensor_msgs/JointState | 100Hz | **核心话题**：关节状态反馈 |
| `/robotic_arm_control_mode` | std_msgs/UInt8 | 事件触发 | 控制模式状态 |
| `/teach_action` | std_msgs/String | 事件触发 | 示教动作事件 |
| `/teachrepeat_action` | std_msgs/String | 事件触发 | 示教重复动作事件 |

### 3.3 话题详细说明

#### /joint_states（关节状态反馈）
**消息类型**: `sensor_msgs/JointState`

**发布频率**: 100Hz（10ms 周期）

**内容**:
```yaml
header:
  stamp: 当前时间戳
  frame_id: ""
name: ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
position: [θ1, θ2, θ3, θ4, θ5, θ6]  # 关节角度（弧度）
velocity: [ω1, ω2, ω3, ω4, ω5, ω6]  # 关节速度（rad/s）
effort: [τ1, τ2, τ3, τ4, τ5, τ6]    # 关节力矩（Nm）
```

**订阅者**:
- gravity_compensator（重力补偿计算）
- robot_state_machine（状态机）
- robot_sdk（SDK 服务）
- data_logger_node（数据记录）

#### /motor_control_msg（电机控制命令）
**消息类型**: `robot_interfaces/RobotControlMsg`

**发布者**: robot_state_machine

**内容**:
```yaml
motor_enable_flag: [true, true, true, true, true, true]  # 6个电机使能标志
motor_mode: [1, 1, 1, 1, 1, 1]                          # 控制模式
position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]                # 目标位置（rad）
velocity: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]                # 目标速度（rad/s）
effort: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]                  # 目标力矩（Nm）
kp: [50.0, 50.0, 50.0, 50.0, 50.0, 50.0]                # 位置增益
kd: [5.0, 5.0, 5.0, 5.0, 5.0, 5.0]                      # 速度增益
```

#### /gripper_control_msg（夹爪控制）
**消息类型**: `robot_interfaces/GripperControl`

**发布者**: robot_state_machine

**内容**:
```yaml
type: 0          # 夹爪类型（0:智元, 1:大寰, 2:透传）
position: 50.0   # 目标位置（0-100）
velocity: 10.0   # 速度
effort: 5.0      # 力
data: []         # 透传数据（type=2 时使用）
```

#### /joint_trajectory（关节轨迹）
**消息类型**: `trajectory_msgs/JointTrajectory`

**发布者**: robot_control（轨迹控制节点）

**内容**:
```yaml
header:
  stamp: 起始时间戳
joint_names: ['joint1', 'joint2', ..., 'joint6']
points:
  - positions: [θ1, θ2, θ3, θ4, θ5, θ6]
    velocities: [ω1, ω2, ω3, ω4, ω5, ω6]
    accelerations: [α1, α2, α3, α4, α5, α6]
    effort: [τ1, τ2, τ3, τ4, τ5, τ6]
    time_from_start: {sec: 0, nanosec: 0}
  - ...  # 更多轨迹点
```

### 3.4 CAN 协议说明

#### CAN ID 分配
- 电机1: 0x01
- 电机2: 0x02
- 电机3: 0x03
- 电机4: 0x04
- 电机5: 0x05
- 电机6: 0x06
- 夹爪: 0x10

#### CAN 帧格式（示例）
```
位置控制命令:
CAN ID: 0x01-0x06
DLC: 8
Data[0-3]: 位置目标（int32, 编码）
Data[4-5]: Kp 增益（uint16）
Data[6-7]: Kd 增益（uint16）
```

### 3.5 性能指标

| 指标 | 数值 |
|-----|------|
| 关节状态发布频率 | 100Hz |
| CAN 总线速率 | 500kbps (CAN 2.0) / 2Mbps (CAN-FD) |
| 指令响应延迟 | < 10ms |
| 支持最大关节数 | 6 |

---

## 附录

### A. 电机参数配置示例

```python
from robot_interfaces.msg import GenericMotorParameter

# 设置电机1的位置 Kp 增益
msg = GenericMotorParameter()
msg.motor_id = 1
msg.command_type = 10  # Kp 设置
msg.float_value = 60.0
parameter_pub.publish(msg)

# 设置电机速度限制
msg.motor_id = 2
msg.command_type = 20  # 速度限制
msg.float_value = 3.14  # rad/s
parameter_pub.publish(msg)
```

### B. 示教按钮事件
```python
from std_msgs.msg import UInt8

# 监听示教按钮
def teach_action_callback(msg):
    if msg.data == "button_pressed":
        print("示教按钮按下")
        # 进入拖动示教模式
```

### C. 调试工具

#### 查看 CAN 通信
```bash
# 实时查看 CAN 报文
candump can0

# 过滤特定 CAN ID
candump can0,001:7FF

# 发送测试报文
cansend can0 001#0102030405060708
```

#### 监控关节状态
```bash
# 查看关节状态频率
ros2 topic hz /joint_states

# 查看关节状态详细信息
ros2 topic echo /joint_states
```

### D. 常见错误码

| 错误码 | 说明 | 解决方法 |
|-------|------|---------|
| 0x01 | CAN 设备打开失败 | 检查设备连接和权限 |
| 0x02 | 电机通信超时 | 检查电机电源和 CAN 连接 |
| 0x03 | 电机过流保护 | 检查负载和电流限制 |
| 0x04 | 电机过热保护 | 等待电机冷却 |
| 0x05 | 编码器故障 | 检查编码器连接 |

### E. 参考资料
- Linux SocketCAN: https://www.kernel.org/doc/html/latest/networking/can.html
- ROS2 sensor_msgs: https://docs.ros.org/en/humble/p/sensor_msgs/
- CAN-FD 协议: https://en.wikipedia.org/wiki/CAN_FD
