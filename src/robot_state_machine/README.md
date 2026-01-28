# robot_state_machine 功能包文档

## 一、功能包使用

### 1.1 功能概述
`robot_state_machine` 是机械臂运动控制的核心状态机包，负责管理各种运动模式和动作执行。它集成了 MoveIt 运动规划、KDL 运动学求解、示教录制与回放等功能。

**核心功能**:
- 多种工作模式管理（MOVEJ/MOVEL/MOVEC等）
- MoveIt 运动规划集成
- 示教录制与回放（rosbag2）
- 状态数据库管理（SQLite）
- 工具坐标系支持
- 实时关节记录（100Hz）
- 笛卡尔空间控制
- 关节空间控制

### 1.2 启动方法

#### 单独启动
```bash
# ARM620
ros2 launch robot_state_machine robot_state_arm620.launch.py

# ARM380
ros2 launch robot_state_machine robot_state_arm380.launch.py
```

#### 通过 bringup 启动（推荐）
```bash
ros2 launch robot_bringup arm620_real.launch.py
```

### 1.3 依赖项
- rclcpp
- moveit_ros_planning_interface
- kdl_parser
- rosbag2_cpp
- SQLite3
- robot_interfaces
- robot_driver
- geometry_msgs
- trajectory_msgs

### 1.4 使用示例

#### 切换工作模式
```python
from std_msgs.msg import UInt8

# 发布模式切换命令
mode_pub = node.create_publisher(UInt8, '/robotic_arm_control_mode', 10)

# 切换到 MOVEJ 模式
msg = UInt8()
msg.data = 5  # MOVEJ
mode_pub.publish(msg)
```

#### 执行 MoveJ 运动
```python
from std_msgs.msg import Float64MultiArray

# 发布关节目标
movej_pub = node.create_publisher(Float64MultiArray, '/movej_action', 10)

msg = Float64MultiArray()
msg.data = [0.0, 30.0, -60.0, 0.0, 30.0, 0.0]  # 度
movej_pub.publish(msg)
```

#### 执行 MoveL 直线运动
```python
# 发布笛卡尔目标（相对当前位置）
movel_pub = node.create_publisher(Float64MultiArray, '/movel_action', 10)

msg = Float64MultiArray()
msg.data = [0.1, 0.0, 0.0, 0.0, 0.0, 0.0]  # 沿 x 轴移动 0.1m
movel_pub.publish(msg)
```

#### 示教与重复
```python
from std_msgs.msg import String

# 开始示教录制
teach_pub = node.create_publisher(String, '/teach_action', 10)
msg = String()
msg.data = "start_record my_teach_bag"
teach_pub.publish(msg)

# 停止录制
msg.data = "stop_record"
teach_pub.publish(msg)

# 回放示教
repeat_pub = node.create_publisher(String, '/teachrepeat_action', 10)
msg = String()
msg.data = "play my_teach_bag"
repeat_pub.publish(msg)
```

#### 状态保存与加载
```python
from robot_interfaces.msg import StateAction

# 保存当前状态
state_pub = node.create_publisher(StateAction, '/sd_state_action', 10)
msg = StateAction()
msg.state_name = "home_position"
msg.operation_mode = 0  # SAVE
state_pub.publish(msg)

# 加载状态
load_pub = node.create_publisher(String, '/loadstate_action', 10)
msg = String()
msg.data = "home_position"
load_pub.publish(msg)
```

### 1.5 工作模式说明

| 模式代码 | 模式名称 | 说明 |
|---------|---------|------|
| 0 | BACKTOSTART | 回到初始位置 |
| 1 | DISABLE | 电机失能 |
| 2 | TEACH | 示教模式（拖动录制） |
| 3 | JOINTCONTROL | 关节空间控制 |
| 4 | CARTESIAN | 笛卡尔空间控制 |
| 5 | MOVEJ | 关节空间运动规划 |
| 6 | MOVEL | 笛卡尔直线运动 |
| 7 | MOVEC | 圆弧运动 |
| 8 | TEACHREPEAT | 示教重复回放 |
| 9 | STATEOPERATION | 状态保存/删除 |
| 10 | LOADSTATE | 加载状态 |
| 11 | BACKTOINITIAL | 回到初始状态 |

---

## 二、功能包架构说明

### 2.1 包类型
- **包类型**: `ament_cmake`
- **编程语言**: C++
- **构建系统**: CMake

### 2.2 目录结构
```
robot_state_machine/
├── CMakeLists.txt
├── package.xml
├── launch/
│   ├── robot_state_arm620.launch.py
│   ├── robot_state_arm380.launch.py
│   └── robot_state_machine.launch.py
├── include/robot_state_machine/
│   ├── robot_state_machine.hpp        # 状态机主类
│   ├── robot_kinematics.hpp           # 运动学计算
│   └── robot_joint_recorder.hpp       # 关节记录器
└── src/
    ├── robot_state_machine.cpp        # 状态机实现
    ├── robot_kinematics.cpp           # 运动学实现
    ├── robot_joint_recorder.cpp       # 记录器实现
    └── motion_config.cpp              # 运动配置
```

### 2.3 核心类说明

#### RobotStateMachine（状态机主类）

**主要成员变量**:
```cpp
WorkingMode current_mode_;                    // 当前工作模式
moveit::planning_interface::MoveGroupInterface move_group_; // MoveIt 接口
KDL::Tree kdl_tree_;                         // KDL 运动学树
std::shared_ptr<JointRecorder> joint_recorder_; // 关节记录器
sqlite3* db_;                                // SQLite 数据库
bool use_tool_frame_;                        // 是否使用工具坐标系
```

**关键方法**:

##### `modeCallback(const std_msgs::msg::UInt8::SharedPtr msg)`
处理工作模式切换

```cpp
void modeCallback(const std_msgs::msg::UInt8::SharedPtr msg) {
    WorkingMode new_mode = static_cast<WorkingMode>(msg->data);

    // 退出当前模式
    exitCurrentMode();

    // 进入新模式
    current_mode_ = new_mode;
    enterNewMode(new_mode);

    RCLCPP_INFO(this->get_logger(), "切换到模式: %d", new_mode);
}
```

##### `movejActionCallback(...)`
执行关节空间运动（MoveJ）

**算法流程**:
1. 解析目标关节角度（度转弧度）
2. 设置 MoveIt 目标
3. 调用 MoveIt 规划器
4. 如果规划成功，执行轨迹
5. 发布执行结果

```cpp
void movejActionCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
    // 1. 设置目标
    std::vector<double> joint_values(6);
    for (size_t i = 0; i < 6; ++i) {
        joint_values[i] = msg->data[i] * M_PI / 180.0;  // 度转弧度
    }
    move_group_.setJointValueTarget(joint_values);

    // 2. 规划
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool success = (move_group_.plan(plan) ==
                    moveit::core::MoveItErrorCode::SUCCESS);

    // 3. 执行
    if (success) {
        move_group_.execute(plan);
    }
}
```

##### `movelActionCallback(...)`
执行直线运动（MoveL）

**算法流程**:
1. 获取当前末端位姿
2. 解析相对偏移（xyz, rpy）
3. 计算目标位姿
4. 使用 MoveIt 的笛卡尔路径规划
5. 执行轨迹

```cpp
void movelActionCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
    // 1. 当前位姿
    geometry_msgs::msg::Pose current_pose = move_group_.getCurrentPose().pose;

    // 2. 计算目标位姿
    geometry_msgs::msg::Pose target_pose = current_pose;
    target_pose.position.x += msg->data[0];
    target_pose.position.y += msg->data[1];
    target_pose.position.z += msg->data[2];

    // RPY 旋转（如果需要）
    // ...

    // 3. 笛卡尔路径规划
    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(target_pose);

    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = move_group_.computeCartesianPath(
        waypoints, 0.01, 0.0, trajectory);

    // 4. 执行
    if (fraction > 0.95) {  // 95% 以上路径可达
        move_group_.execute(trajectory);
    }
}
```

##### `movecActionCallback(...)`
执行圆弧运动（MoveC）

**算法流程**:
1. 解析途经点和终点
2. 生成圆弧路径上的多个路点
3. 使用 MoveIt 笛卡尔规划
4. 执行轨迹

##### `teachActionCallback(...)`
处理示教动作

**支持的命令**:
- `"start_record <bag_name>"`: 开始录制
- `"stop_record"`: 停止录制
- `"delete <bag_name>"`: 删除录制

```cpp
void teachActionCallback(const std_msgs::msg::String::SharedPtr msg) {
    if (msg->data.find("start_record") != std::string::npos) {
        std::string bag_name = extractBagName(msg->data);
        joint_recorder_->startRecording(bag_name);
    }
    else if (msg->data == "stop_record") {
        joint_recorder_->stopRecording();
    }
    else if (msg->data.find("delete") != std::string::npos) {
        std::string bag_name = extractBagName(msg->data);
        joint_recorder_->deleteBag(bag_name);
    }
}
```

##### `teachrepeatActionCallback(...)`
处理示教重复

**支持的命令**:
- `"play <bag_name>"`: 回放录制
- `"pause"`: 暂停回放
- `"resume"`: 恢复回放
- `"stop"`: 停止回放

##### `jointctrlActionCallback(...)`
处理关节控制（键盘控制）

```cpp
void jointctrlActionCallback(const robot_interfaces::msg::KeyPressedAction::SharedPtr msg) {
    int joint_idx = msg->key_code;  // 关节索引 (0-5)
    double velocity = msg->is_pressed ? 0.5 : 0.0;  // 按下/释放

    // 发布关节速度命令
    auto cmd = robot_interfaces::msg::RobotControlMsg();
    cmd.motor_mode[joint_idx] = 2;  // 速度模式
    cmd.velocity[joint_idx] = velocity;
    motor_control_pub_->publish(cmd);
}
```

##### `cartesianActionCallback(...)`
处理笛卡尔控制（键盘控制）

```cpp
void cartesianActionCallback(const robot_interfaces::msg::KeyPressedAction::SharedPtr msg) {
    int direction = msg->key_code;  // 方向 (0:+x, 1:-x, 2:+y, ...)
    bool use_tool_frame = msg->use_tool_frame;

    // 构造笛卡尔速度
    geometry_msgs::msg::Twist vel;
    double speed = 0.02;  // 20mm/s

    switch(direction) {
        case 0: vel.linear.x = speed; break;
        case 1: vel.linear.x = -speed; break;
        // ...
    }

    cartesian_velocity_pub_->publish(vel);
}
```

#### JointRecorder（关节记录器类）

**职责**:
- 录制关节轨迹到 rosbag2
- 回放 rosbag2 文件
- 管理录制文件

**关键方法**:
```cpp
void startRecording(const std::string& bag_name);
void stopRecording();
void playBag(const std::string& bag_name);
void pausePlayback();
void resumePlayback();
void stopPlayback();
void deleteBag(const std::string& bag_name);
```

### 2.4 状态机流程图

```
┌──────────────┐
│  INIT (启动) │
└──────┬───────┘
       │
       v
┌──────────────────┐
│  DISABLE (失能)  │<────┐
└──────┬───────────┘     │
       │                 │
       v                 │
   模式选择              │
       │                 │
   ┌───┴────┬────┬───────┼────┬────┬────┐
   │        │    │       │    │    │    │
   v        v    v       v    v    v    v
MOVEJ   MOVEL MOVEC JOINTCTL CART TEACH ...
   │        │    │       │    │    │
   └────────┴────┴───────┴────┴────┴────┘
                  │
                  v
          执行完成/错误
                  │
                  └──────────────────────>
```

### 2.5 MoveIt 集成

#### 运动组配置
```cpp
move_group_("arm");  // 规划组名称

// 设置规划器
move_group_.setPlannerId("RRTConnect");

// 设置规划时间
move_group_.setPlanningTime(5.0);

// 设置速度/加速度缩放
move_group_.setMaxVelocityScalingFactor(0.5);
move_group_.setMaxAccelerationScalingFactor(0.5);
```

#### 碰撞检测
```cpp
// MoveIt 自动进行碰撞检测
// 与虚拟围栏和障碍物碰撞会导致规划失败
```

### 2.6 KDL 运动学

#### 正运动学
```cpp
KDL::ChainFkSolverPos_recursive fk_solver(kdl_chain_);
KDL::JntArray q(6);
KDL::Frame frame;

fk_solver.JntToCart(q, frame);
// frame 包含末端位姿
```

#### 逆运动学
```cpp
KDL::ChainIkSolverPos_LMA ik_solver(kdl_chain_);
KDL::JntArray q_init(6), q_out(6);
KDL::Frame target_frame;

int result = ik_solver.CartToJnt(q_init, target_frame, q_out);
// q_out 包含关节角度解
```

### 2.7 SQLite 状态数据库

#### 数据库结构
```sql
CREATE TABLE IF NOT EXISTS robot_states (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    state_name TEXT UNIQUE NOT NULL,
    joint1 REAL,
    joint2 REAL,
    joint3 REAL,
    joint4 REAL,
    joint5 REAL,
    joint6 REAL,
    timestamp TEXT
);
```

#### 保存状态
```cpp
void saveState(const std::string& name, const std::vector<double>& joints) {
    std::string sql = "INSERT OR REPLACE INTO robot_states "
                      "(state_name, joint1, joint2, ..., timestamp) "
                      "VALUES (?, ?, ?, ..., datetime('now'))";
    // SQLite 执行
}
```

#### 加载状态
```cpp
std::vector<double> loadState(const std::string& name) {
    std::string sql = "SELECT joint1, joint2, ..., joint6 "
                      "FROM robot_states WHERE state_name = ?";
    // SQLite 查询
    return joint_values;
}
```

---

## 三、功能包话题说明

### 3.1 订阅话题

| 话题名称 | 消息类型 | 频率 | 说明 |
|---------|---------|-----|------|
| `/robotic_arm_control_mode` | std_msgs/UInt8 | 事件触发 | 工作模式切换 |
| `/jointctrl_action` | robot_interfaces/KeyPressedAction | 事件触发 | 关节控制动作 |
| `/cartesian_action` | robot_interfaces/KeyPressedAction | 事件触发 | 笛卡尔控制动作 |
| `/movej_action` | std_msgs/Float64MultiArray | 事件触发 | 关节空间运动 |
| `/movel_action` | std_msgs/Float64MultiArray | 事件触发 | 直线运动 |
| `/movec_action` | robot_interfaces/MoveCAction | 事件触发 | 圆弧运动 |
| `/teach_action` | std_msgs/String | 事件触发 | 示教操作 |
| `/teachrepeat_action` | std_msgs/String | 事件触发 | 示教重复 |
| `/gripper_action` | robot_interfaces/GripperControl | 事件触发 | 夹爪动作 |
| `/sd_state_action` | robot_interfaces/StateAction | 事件触发 | 状态保存/删除 |
| `/loadstate_action` | std_msgs/String | 事件触发 | 加载状态 |
| `/joint_states` | sensor_msgs/JointState | 100Hz | 关节状态 |
| `/gravity_torque` | sensor_msgs/JointState | 100Hz | 重力补偿力矩 |
| `/usr_param_set` | robot_interfaces/GenericMotorParameter | 事件触发 | 用户参数 |
| `/joint_velocity` | std_msgs/Float64MultiArray | 按需 | 关节速度（笛卡尔控制） |

### 3.2 发布话题

| 话题名称 | 消息类型 | 频率 | 说明 |
|---------|---------|-----|------|
| `/motor_control_msg` | robot_interfaces/RobotControlMsg | 按需 | 电机控制命令 |
| `/gripper_control_msg` | robot_interfaces/GripperControl | 按需 | 夹爪控制 |
| `/motor_parameter_cmd` | robot_interfaces/GenericMotorParameter | 按需 | 电机参数 |
| `/debug_parameter_cmd` | robot_interfaces/GenericMotorParameter | 按需 | 调试参数 |
| `/motor_operation_cmd` | robot_interfaces/GenericMotorOperation | 按需 | 电机操作 |
| `/button_status_cmd` | std_msgs/UInt8 | 按需 | 按钮状态 |
| `/cartesian_velocity_cmd` | geometry_msgs/Twist | 10-50Hz | 笛卡尔速度 |
| `/raw_joint_trajectory` | trajectory_msgs/JointTrajectory | 按需 | 原始轨迹 |
| `/status_record` | std_msgs/String | 按需 | 状态记录 |

### 3.3 Action Client

| Action 名称 | Action 类型 | 服务器 | 说明 |
|-----------|-----------|-------|------|
| `/arm_controller/follow_joint_trajectory` | FollowJointTrajectory | robot_control | 轨迹跟踪执行 |

### 3.4 话题详细说明

#### /movej_action（关节空间运动）
**消息类型**: `std_msgs/Float64MultiArray`

**格式**:
```yaml
data: [θ1, θ2, θ3, θ4, θ5, θ6]  # 单位：度
```

**示例**:
```python
msg.data = [0.0, 30.0, -60.0, 0.0, 30.0, 0.0]
```

#### /movel_action（直线运动）
**消息类型**: `std_msgs/Float64MultiArray`

**格式**:
```yaml
data: [dx, dy, dz, drx, dry, drz]  # 相对当前位姿的偏移
# dx, dy, dz: 位置偏移 (米)
# drx, dry, drz: 姿态偏移 (弧度，RPY)
```

**示例**:
```python
# 沿 x 轴移动 10cm
msg.data = [0.1, 0.0, 0.0, 0.0, 0.0, 0.0]

# 沿 z 轴下降 5cm
msg.data = [0.0, 0.0, -0.05, 0.0, 0.0, 0.0]
```

#### /movec_action（圆弧运动）
**消息类型**: `robot_interfaces/MoveCAction`

**格式**:
```yaml
via_point: [x, y, z, rx, ry, rz]  # 途经点
end_point: [x, y, z, rx, ry, rz]  # 终点
```

#### /teach_action（示教操作）
**消息类型**: `std_msgs/String`

**支持的命令**:
```
"start_record <bag_name>"  # 开始录制
"stop_record"              # 停止录制
"delete <bag_name>"        # 删除录制
"list"                     # 列出所有录制
```

#### /teachrepeat_action（示教重复）
**消息类型**: `std_msgs/String`

**支持的命令**:
```
"play <bag_name>"          # 回放
"pause"                    # 暂停
"resume"                   # 恢复
"stop"                     # 停止
```

#### /cartesian_velocity_cmd（笛卡尔速度）
**消息类型**: `geometry_msgs/Twist`

**格式**:
```yaml
linear:  {x: vx, y: vy, z: vz}      # 线速度 (m/s)
angular: {x: ωx, y: ωy, z: ωz}      # 角速度 (rad/s)
```

**发布频率**: 10-50Hz（笛卡尔控制模式）

---

## 附录

### A. MoveIt 规划器选择

| 规划器 | 特点 | 适用场景 |
|-------|------|---------|
| RRTConnect | 快速、概率完备 | 一般场景（默认） |
| RRT* | 渐进最优 | 需要优化路径 |
| PRM | 多查询 | 重复规划 |
| EST | 探索性强 | 复杂环境 |

### B. 示教文件位置
```bash
# rosbag2 文件位置
~/robot_teach_bags/<bag_name>/
├── metadata.yaml
└── <bag_name>_0.db3
```

### C. 状态数据库位置
```bash
~/robot_states.db  # SQLite 数据库文件
```

### D. 常见问题

**Q: MoveIt 规划失败？**
A: 检查：
1. 目标是否在工作空间内
2. 是否与障碍物碰撞
3. 增加规划时间限制

**Q: 示教录制文件太大？**
A: 调整录制频率或使用压缩。

**Q: 圆弧运动不准确？**
A: 检查途经点和终点是否共面，增加路点数量。

### E. 参考资料
- MoveIt 2 文档: https://moveit.picknik.ai/humble/index.html
- KDL 文档: http://www.orocos.org/kdl
- rosbag2 文档: https://github.com/ros2/rosbag2
