# traj_smoother_py 功能包文档

## 一、功能包使用

### 1.1 功能概述
`traj_smoother_py` 使用 CSAPS (Cubic Smoothing Spline) 算法对轨迹进行平滑处理，消除轨迹中的突变和噪声，提高机械臂运动的流畅性。

**核心功能**:
- CSAPS 三次平滑样条
- 自动速度计算（一阶导数）
- 自适应平滑系数
- 轨迹点数量检查

### 1.2 启动方法

```bash
# 单独启动
ros2 launch traj_smoother_py traj_smoother.launch.py

# 通过 bringup 启动
ros2 launch robot_bringup arm620_real.launch.py
```

### 1.3 依赖项
- rclpy
- trajectory_msgs
- **scipy** (csaps)
- numpy

### 1.4 参数配置

| 参数名 | 默认值 | 说明 |
|-------|--------|------|
| `smooth` | 0.95 | 平滑系数 (0-1，越大越平滑) |
| `static_vel_threshold` | 0.01 | 静止速度阈值 (rad/s) |
| `base_smooth` | 0.01 | 基础平滑系数 |

### 1.5 使用示例

```python
# 发布原始轨迹
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

traj = JointTrajectory()
traj.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

# 添加轨迹点（至少5个）
for i in range(10):
    point = JointTrajectoryPoint()
    point.positions = [0.1*i, 0.2*i, -0.15*i, 0.0, 0.1*i, 0.0]
    point.time_from_start = rclpy.duration.Duration(seconds=i).to_msg()
    traj.points.append(point)

# 发布到 /raw_joint_trajectory
raw_traj_pub.publish(traj)

# 平滑后的轨迹会发布到 /joint_trajectory
```

---

## 二、功能包架构说明

### 2.1 包类型
- **包类型**: `ament_python`
- **编程语言**: Python 3

### 2.2 目录结构
```
traj_smoother_py/
├── setup.py
├── package.xml
├── launch/
│   └── traj_smoother.launch.py
└── traj_smoother_py/
    ├── __init__.py
    └── smoother_node.py          # 平滑节点
```

### 2.3 核心类说明

#### TrajectorySmootherNode

**关键方法**:

##### `trajectory_callback(msg)`
轨迹平滑回调

```python
def trajectory_callback(self, msg):
    # 1. 检查轨迹点数量
    if len(msg.points) < 5:
        self.get_logger().warn('轨迹点少于5个，跳过平滑')
        return

    # 2. 提取时间和位置
    times = []
    positions = [[] for _ in range(6)]

    for point in msg.points:
        t = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
        times.append(t)
        for j in range(6):
            positions[j].append(point.positions[j])

    # 3. CSAPS 平滑
    from csaps import csaps

    smoothed_traj = JointTrajectory()
    smoothed_traj.header = msg.header
    smoothed_traj.joint_names = msg.joint_names

    for i in range(len(msg.points)):
        point = JointTrajectoryPoint()

        for j in range(6):
            # 计算平滑系数
            smooth_factor = self.calculate_smooth_factor(positions[j])

            # CSAPS 平滑
            sp = csaps(times, positions[j], smooth=smooth_factor)
            point.positions.append(sp(times[i]))

            # 计算速度（一阶导数）
            if i > 0:
                dt = times[i] - times[i-1]
                vel = (point.positions[j] - smoothed_traj.points[-1].positions[j]) / dt
                point.velocities.append(vel)
            else:
                point.velocities.append(0.0)

        point.time_from_start = msg.points[i].time_from_start
        smoothed_traj.points.append(point)

    # 4. 发布平滑后的轨迹
    self.smoothed_traj_pub.publish(smoothed_traj)
```

##### `calculate_smooth_factor(positions)`
自适应平滑系数

```python
def calculate_smooth_factor(self, positions):
    """根据位置变化计算平滑系数"""
    # 计算位置变化率
    velocities = np.diff(positions)
    max_vel = np.max(np.abs(velocities))

    # 如果接近静止，使用更强平滑
    if max_vel < self.static_vel_threshold:
        return self.base_smooth

    # 否则使用标准平滑系数
    return self.smooth
```

### 2.4 CSAPS 算法原理

**三次平滑样条**:
- 结合三次样条的平滑性和数据拟合
- 通过平滑参数 `p` (0-1) 平衡拟合精度和平滑度
  - `p = 0`: 最小二乘拟合（最平滑）
  - `p = 1`: 三次样条插值（精确通过所有点）

**公式**:
$$\min_{f} \sum_{i=1}^{n} (y_i - f(x_i))^2 + p \int (f''(x))^2 dx$$

---

## 三、功能包话题说明

### 3.1 订阅话题

| 话题名称 | 消息类型 | 频率 | 说明 |
|---------|---------|-----|------|
| `/raw_joint_trajectory` | trajectory_msgs/JointTrajectory | 事件触发 | 原始轨迹（来自状态机） |

### 3.2 发布话题

| 话题名称 | 消息类型 | 频率 | 说明 |
|---------|---------|-----|------|
| `/joint_trajectory` | trajectory_msgs/JointTrajectory | 事件触发 | 平滑后的轨迹 |

### 3.3 性能指标

| 指标 | 数值 |
|-----|------|
| 最小轨迹点数 | 5 |
| 平滑延迟 | < 10ms (10个点) |
| 支持最大点数 | 1000+ |

---

## 附录

### A. 平滑系数调优

| smooth 值 | 效果 | 适用场景 |
|----------|------|---------|
| 0.99 | 极强平滑 | 噪声很大的轨迹 |
| 0.95 | 强平滑（默认） | 一般场景 |
| 0.85 | 中等平滑 | 需要保留更多细节 |
| 0.50 | 轻微平滑 | 精确轨迹跟踪 |

### B. 常见问题

**Q: 平滑后轨迹偏离原始轨迹？**
A: 减小 `smooth` 参数值，如 0.85

**Q: 平滑后仍有抖动？**
A: 增大 `smooth` 参数值，如 0.98

### C. 参考资料
- CSAPS: https://csaps.readthedocs.io/
- Scipy: https://scipy.org/
