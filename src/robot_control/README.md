# robot_control 功能包文档

## 一、功能包使用

### 1.1 功能概述
`robot_control` 是轨迹控制包，作为 MoveIt 规划轨迹和底层驱动之间的桥梁。它接收 MoveIt 规划的轨迹，执行三次样条插值并结合重力补偿，生成平滑的关节轨迹发送给底层驱动。

**核心功能**:
- FollowJointTrajectory Action 服务器
- 三次样条轨迹插值（提高控制频率到 100Hz）
- 批量重力补偿计算
- 轨迹执行状态管理
- 轨迹点记录到文件

### 1.2 启动方法

#### 单独启动
```bash
ros2 launch robot_control robot_control.launch.py
```

#### 通过 bringup 启动（推荐）
```bash
ros2 launch robot_bringup arm620_real.launch.py
```

### 1.3 依赖项
- rclcpp
- rclcpp_action
- control_msgs
- trajectory_msgs
- robot_interfaces

### 1.4 使用示例

#### 通过 Action 发送轨迹
```python
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

# 创建 Action 客户端
action_client = ActionClient(node, FollowJointTrajectory,
                             '/arm_controller/follow_joint_trajectory')

# 构造轨迹
goal = FollowJointTrajectory.Goal()
goal.trajectory.joint_names = ['joint1', 'joint2', 'joint3',
                               'joint4', 'joint5', 'joint6']

# 添加轨迹点
point1 = JointTrajectoryPoint()
point1.positions = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
point1.time_from_start = rclpy.duration.Duration(seconds=0).to_msg()

point2 = JointTrajectoryPoint()
point2.positions = [0.5, 0.5, -0.5, 0.0, 0.5, 0.0]
point2.time_from_start = rclpy.duration.Duration(seconds=3).to_msg()

goal.trajectory.points = [point1, point2]

# 发送目标
action_client.wait_for_server()
future = action_client.send_goal_async(goal)
```

#### 查看插值后的轨迹
```bash
ros2 topic echo /joint_trajectory
```

#### 查看轨迹执行状态
```python
# 在 Action Goal 的反馈中可以看到执行状态
def feedback_callback(feedback_msg):
    feedback = feedback_msg.feedback
    print(f"当前关节位置: {feedback.actual.positions}")
    print(f"期望关节位置: {feedback.desired.positions}")
    print(f"位置误差: {feedback.error.positions}")
```

### 1.5 参数配置

| 参数名 | 默认值 | 说明 |
|-------|--------|------|
| `interpolation_dt` | 0.01 | 插值时间步长（秒），对应 100Hz |
| `gravity_compensation` | true | 是否启用重力补偿 |
| `trajectory_file` | "spline_points.txt" | 轨迹点记录文件路径 |

---

## 二、功能包架构说明

### 2.1 包类型
- **包类型**: `ament_cmake`
- **编程语言**: C++
- **构建系统**: CMake

### 2.2 目录结构
```
robot_control/
├── CMakeLists.txt
├── package.xml
├── launch/
│   └── robot_control.launch.py
├── include/robot_control/
│   ├── robot_control.hpp           # 主控制类
│   └── cubic_spline.hpp            # 三次样条插值
└── src/
    ├── robot_control.cpp           # 主控制实现
    └── cubic_spline.cpp            # 样条插值实现
```

### 2.3 核心类说明

#### RobotControl（主控制类）

**主要成员变量**:
```cpp
rclcpp_action::Server<FollowJointTrajectory>::SharedPtr action_server_;
rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
rclcpp::Client<robot_interfaces::srv::ComputeGravity>::SharedPtr gravity_client_;

std::mutex trajectory_mutex_;        // 轨迹互斥锁
bool is_executing_;                 // 执行状态标志
std::vector<TrajectoryPoint> interpolated_traj_;  // 插值后轨迹
```

**关键方法**:

##### `handleGoal(...)`
处理新的轨迹目标

```cpp
rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const FollowJointTrajectory::Goal> goal)
{
    // 1. 检查是否正在执行其他轨迹
    if (is_executing_) {
        RCLCPP_WARN(this->get_logger(), "正在执行轨迹，拒绝新目标");
        return rclcpp_action::GoalResponse::REJECT;
    }

    // 2. 验证轨迹有效性
    if (goal->trajectory.points.empty()) {
        return rclcpp_action::GoalResponse::REJECT;
    }

    // 3. 接受目标
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}
```

##### `handleAccepted(...)`
开始执行轨迹

```cpp
void handleAccepted(
    const std::shared_ptr<GoalHandleFollowJointTrajectory> goal_handle)
{
    // 在新线程中执行轨迹
    std::thread{std::bind(&RobotControl::executeTrajectory, this,
                          std::placeholders::_1), goal_handle}.detach();
}
```

##### `executeTrajectory(...)`
轨迹执行主循环

**算法流程**:
1. 提取原始轨迹点
2. 三次样条插值（增加点数到 100Hz）
3. 批量计算重力补偿
4. 合并轨迹和重力补偿
5. 发布到 /joint_trajectory
6. 监控执行状态
7. 返回执行结果

```cpp
void executeTrajectory(
    const std::shared_ptr<GoalHandleFollowJointTrajectory> goal_handle)
{
    auto goal = goal_handle->get_goal();
    auto result = std::make_shared<FollowJointTrajectory::Result>();

    // 1. 三次样条插值
    auto interpolated = interpolateTrajectory(goal->trajectory);

    // 2. 批量重力补偿计算
    auto gravity_torques = computeBatchGravity(interpolated);

    // 3. 合并轨迹
    trajectory_msgs::msg::JointTrajectory combined_traj;
    for (size_t i = 0; i < interpolated.size(); ++i) {
        auto point = interpolated[i];
        point.effort = gravity_torques[i];  // 添加重力补偿
        combined_traj.points.push_back(point);
    }

    // 4. 发布轨迹
    traj_pub_->publish(combined_traj);

    // 5. 等待执行完成
    waitForExecution(combined_traj.points.back().time_from_start);

    // 6. 返回结果
    result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
    goal_handle->succeed(result);
}
```

##### `interpolateTrajectory(...)`
三次样条插值

**算法**:
- 对每个关节独立进行三次样条插值
- 插值间隔：0.01s（100Hz）
- 自动计算速度和加速度

```cpp
std::vector<JointTrajectoryPoint> interpolateTrajectory(
    const trajectory_msgs::msg::JointTrajectory& traj)
{
    std::vector<JointTrajectoryPoint> result;

    // 提取时间和位置
    std::vector<double> times, positions;
    for (const auto& point : traj.points) {
        times.push_back(point.time_from_start.sec +
                       point.time_from_start.nanosec * 1e-9);
    }

    // 对每个关节插值
    for (size_t j = 0; j < 6; ++j) {
        std::vector<double> joint_pos;
        for (const auto& point : traj.points) {
            joint_pos.push_back(point.positions[j]);
        }

        // 构造三次样条
        CubicSpline spline(times, joint_pos);

        // 插值
        double t = 0.0;
        while (t <= times.back()) {
            JointTrajectoryPoint point;
            point.positions[j] = spline.evaluate(t);
            point.velocities[j] = spline.derivative(t);
            point.accelerations[j] = spline.secondDerivative(t);
            result.push_back(point);
            t += 0.01;  // 100Hz
        }
    }

    return result;
}
```

##### `computeBatchGravity(...)`
批量重力补偿计算

```cpp
std::vector<std::vector<double>> computeBatchGravity(
    const std::vector<JointTrajectoryPoint>& trajectory)
{
    // 准备服务请求
    auto request = std::make_shared<robot_interfaces::srv::ComputeGravity::Request>();

    for (const auto& point : trajectory) {
        sensor_msgs::msg::JointState js;
        js.position = point.positions;
        request->joint_trajectory.push_back(js);
    }

    // 调用服务
    auto future = gravity_client_->async_send_request(request);

    // 等待结果
    if (rclcpp::spin_until_future_complete(this->get_node_base_interface(),
                                           future) ==
        rclcpp::FutureReturnCode::SUCCESS)
    {
        auto response = future.get();

        // 提取重力补偿力矩
        std::vector<std::vector<double>> gravity_torques;
        for (const auto& effort : response->efforts) {
            gravity_torques.push_back(effort.effort);
        }
        return gravity_torques;
    }

    // 失败返回零力矩
    return std::vector<std::vector<double>>(trajectory.size(),
                                           std::vector<double>(6, 0.0));
}
```

##### `saveTrajectoryToFile(...)`
保存轨迹到文件

```cpp
void saveTrajectoryToFile(
    const std::vector<JointTrajectoryPoint>& trajectory,
    const std::string& filename = "spline_points.txt")
{
    std::ofstream file(filename);

    file << "# Time(s) Joint1 Joint2 Joint3 Joint4 Joint5 Joint6 "
         << "Vel1 Vel2 Vel3 Vel4 Vel5 Vel6 "
         << "Acc1 Acc2 Acc3 Acc4 Acc5 Acc6\n";

    for (const auto& point : trajectory) {
        double time = point.time_from_start.sec +
                     point.time_from_start.nanosec * 1e-9;

        file << time;

        // 位置
        for (auto pos : point.positions) file << " " << pos;

        // 速度
        for (auto vel : point.velocities) file << " " << vel;

        // 加速度
        for (auto acc : point.accelerations) file << " " << acc;

        file << "\n";
    }

    file.close();
    RCLCPP_INFO(this->get_logger(), "轨迹已保存到 %s", filename.c_str());
}
```

#### CubicSpline（三次样条类）

**职责**:
- 三次样条插值
- 一阶导数计算（速度）
- 二阶导数计算（加速度）

**关键方法**:
```cpp
class CubicSpline {
public:
    CubicSpline(const std::vector<double>& x,
                const std::vector<double>& y);

    double evaluate(double x) const;           // 插值
    double derivative(double x) const;         // 一阶导数
    double secondDerivative(double x) const;   // 二阶导数

private:
    std::vector<double> x_, y_, a_, b_, c_, d_;  // 样条系数
    void computeCoefficients();                  // 计算系数
};
```

**三次样条公式**:
对于区间 [x_i, x_{i+1}]，样条函数为：
```
S_i(x) = a_i + b_i*(x-x_i) + c_i*(x-x_i)^2 + d_i*(x-x_i)^3
```

**边界条件**: 自然边界（二阶导数为0）

### 2.4 数据流图

```
MoveIt 规划器
    ↓ (发送轨迹目标)
FollowJointTrajectory Action Server
    ↓
RobotControl::executeTrajectory()
    ↓
┌──────────────────────────┐
│  1. 三次样条插值          │
│     (10点 -> 300点@100Hz)│
└─────────┬────────────────┘
          │
          v
┌──────────────────────────┐
│  2. 批量重力补偿计算      │
│     (调用 gravity 服务)  │
└─────────┬────────────────┘
          │
          v
┌──────────────────────────┐
│  3. 合并轨迹和力矩        │
│     (position + effort)  │
└─────────┬────────────────┘
          │
          v
/joint_trajectory 发布
    ↓
robot_driver (执行)
```

### 2.5 Action 状态机

```
IDLE (空闲)
    ↓ (收到新目标)
ACCEPTED (接受)
    ↓ (开始插值)
INTERPOLATING (插值中)
    ↓ (计算重力)
COMPUTING_GRAVITY (计算重力)
    ↓ (发布轨迹)
EXECUTING (执行中)
    ↓ (定期反馈)
    ├─> SUCCEEDED (成功)
    ├─> ABORTED (中止)
    └─> CANCELED (取消)
```

### 2.6 线程安全

```cpp
// 使用互斥锁保护共享数据
std::mutex trajectory_mutex_;

void executeTrajectory(...) {
    std::lock_guard<std::mutex> lock(trajectory_mutex_);
    is_executing_ = true;

    // 执行轨迹...

    is_executing_ = false;
}
```

---

## 三、功能包话题说明

### 3.1 订阅话题

本包主要通过 Action 接口接收数据，不订阅常规话题。

### 3.2 发布话题

| 话题名称 | 消息类型 | 频率 | 说明 |
|---------|---------|-----|------|
| `/joint_trajectory` | trajectory_msgs/JointTrajectory | 按需 | 插值后的轨迹（含重力补偿） |

### 3.3 Action Server

| Action 名称 | Action 类型 | 说明 |
|-----------|-----------|------|
| `/arm_controller/follow_joint_trajectory` | control_msgs/action/FollowJointTrajectory | 轨迹跟踪执行 |

### 3.4 Service Client

| 服务名称 | 服务类型 | 服务器 | 说明 |
|---------|---------|-------|------|
| `/compute_gravity` | robot_interfaces/ComputeGravity | gravity_compensator | 批量重力计算 |

### 3.5 详细说明

#### FollowJointTrajectory Action

**Goal**:
```yaml
trajectory:
  header:
    stamp: {sec: 0, nanosec: 0}
  joint_names: ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
  points:
    - positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
      velocities: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
      accelerations: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
      time_from_start: {sec: 0, nanosec: 0}
    - positions: [0.5, 0.5, -0.5, 0.0, 0.5, 0.0]
      time_from_start: {sec: 3, nanosec: 0}
path_tolerance: []       # 路径容差（可选）
goal_tolerance: []       # 目标容差（可选）
goal_time_tolerance: {sec: 0, nanosec: 100000000}  # 目标时间容差
```

**Feedback** (周期性发布):
```yaml
header: {stamp: ..., frame_id: ""}
joint_names: ['joint1', 'joint2', ...]
desired:        # 期望状态
  positions: [...]
  velocities: [...]
  accelerations: [...]
actual:         # 实际状态
  positions: [...]
  velocities: [...]
  accelerations: [...]
error:          # 误差
  positions: [...]
  velocities: [...]
  accelerations: [...]
```

**Result**:
```yaml
error_code: 0   # 0: SUCCESSFUL, -1: INVALID_GOAL, -2: INVALID_JOINTS, ...
error_string: "成功执行轨迹"
```

#### /joint_trajectory 话题

**消息类型**: `trajectory_msgs/JointTrajectory`

**内容**（插值后）:
```yaml
header:
  stamp: {sec: ..., nanosec: ...}
joint_names: ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
points:  # 300+ 个点 @ 100Hz
  - positions: [θ1, θ2, θ3, θ4, θ5, θ6]
    velocities: [ω1, ω2, ω3, ω4, ω5, ω6]
    accelerations: [α1, α2, α3, α4, α5, α6]
    effort: [τ_g1, τ_g2, τ_g3, τ_g4, τ_g5, τ_g6]  # 重力补偿
    time_from_start: {sec: 0, nanosec: 10000000}   # 0.01s
  - positions: [...]
    time_from_start: {sec: 0, nanosec: 20000000}   # 0.02s
  - ...
```

**订阅者**: robot_driver（通过 robot_traj_control.cpp）

### 3.6 性能指标

| 指标 | 数值 |
|-----|------|
| 插值频率 | 100Hz (0.01s 间隔) |
| 最大轨迹点数 | 无限制（受内存限制） |
| 插值算法复杂度 | O(n) per joint |
| 重力计算批量大小 | 与插值点数相同 |
| Action 响应延迟 | < 100ms |

---

## 附录

### A. 三次样条插值原理

#### 为什么需要插值？
MoveIt 规划的轨迹通常只有 10-20 个关键点，间隔较大（如 0.3s）。为了实现平滑控制，需要将轨迹密集化到 100Hz（0.01s 间隔）。

#### 三次样条优势
- **连续性**: 保证位置、速度、加速度连续
- **平滑性**: 避免突变和抖动
- **最优性**: 最小化曲率

#### 数学公式

对于 n 个数据点 $(x_i, y_i)$，在每个区间 $[x_i, x_{i+1}]$ 定义三次多项式：

$$S_i(x) = a_i + b_i(x-x_i) + c_i(x-x_i)^2 + d_i(x-x_i)^3$$

满足条件：
1. $S_i(x_i) = y_i$ （插值条件）
2. $S_i(x_{i+1}) = y_{i+1}$
3. $S'_i(x_{i+1}) = S'_{i+1}(x_{i+1})$ （一阶导数连续）
4. $S''_i(x_{i+1}) = S''_{i+1}(x_{i+1})$ （二阶导数连续）
5. $S''_0(x_0) = S''_{n-1}(x_n) = 0$ （自然边界条件）

### B. 重力补偿集成

#### 为什么批量计算？
单次计算每个点的重力会导致：
- 大量的服务调用开销
- 网络延迟累积
- 执行时间过长

批量计算优势：
- 一次服务调用完成所有点
- 减少通信开销
- 提高实时性

#### 力矩叠加
```
总控制力矩 = PD控制力矩 + 重力补偿力矩 + 摩擦补偿力矩
τ_total = τ_pd + τ_gravity + τ_friction
```

本包计算 `τ_gravity` 并添加到轨迹的 `effort` 字段。

### C. 轨迹文件格式

**spline_points.txt** 示例:
```
# Time(s) Joint1 Joint2 Joint3 Joint4 Joint5 Joint6 Vel1 Vel2 Vel3 Vel4 Vel5 Vel6 Acc1 Acc2 Acc3 Acc4 Acc5 Acc6
0.00 0.000 0.000 0.000 0.000 0.000 0.000 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0
0.01 0.001 0.005 -0.003 0.000 0.002 0.000 0.1 0.5 -0.3 0.0 0.2 0.0 0.05 0.1 -0.05 0.0 0.03 0.0
0.02 0.002 0.010 -0.006 0.000 0.004 0.000 0.1 0.5 -0.3 0.0 0.2 0.0 0.05 0.1 -0.05 0.0 0.03 0.0
...
```

用途：
- 离线分析
- 可视化
- 调试插值算法

### D. 故障排查

**Q: Action 执行失败，返回 INVALID_GOAL？**
A: 检查：
1. 轨迹点数量（至少2个点）
2. 时间戳递增
3. 关节名称匹配

**Q: 插值后轨迹抖动？**
A: 可能原因：
1. 原始轨迹点太少（增加关键点）
2. 时间间隔不均匀
3. 边界条件不合理

**Q: 重力补偿服务调用超时？**
A: 检查：
1. gravity_compensator 是否运行
2. 轨迹点数量是否过多（分批计算）
3. 网络延迟

### E. 调试命令

```bash
# 查看 Action 服务器状态
ros2 action list

# 查看 Action 接口
ros2 action show /arm_controller/follow_joint_trajectory

# 发送测试轨迹（命令行）
ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6'], \
  points: [{positions: [0,0,0,0,0,0], time_from_start: {sec: 0}}, \
  {positions: [0.5,0.5,-0.5,0,0.5,0], time_from_start: {sec: 3}}]}}"

# 监控插值后的轨迹
ros2 topic echo /joint_trajectory
```

### F. 参考资料
- 三次样条插值: https://en.wikipedia.org/wiki/Spline_interpolation
- FollowJointTrajectory: http://docs.ros.org/en/api/control_msgs/html/action/FollowJointTrajectory.html
- trajectory_msgs: https://docs.ros.org/en/humble/p/trajectory_msgs/
