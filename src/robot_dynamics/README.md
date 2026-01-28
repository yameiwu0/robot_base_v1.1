# robot_dynamics 功能包文档

## 一、功能包使用

### 1.1 功能概述
`robot_dynamics` 是机械臂动力学计算包,使用 Pinocchio 库进行重力补偿和运动学计算。主要功能包括:

- 实时重力补偿力矩计算
- 支持外部工具质量和质心配置
- 笛卡尔速度到关节速度的转换（逆运动学）
- 雅可比矩阵计算
- 奇异点检测

### 1.2 启动方法

#### 单独启动
```bash
# ARM620
ros2 launch robot_dynamics gravity_arm620.launch.py

# ARM620 DH
ros2 launch robot_dynamics gravity_arm620_dh.launch.py

# ARM380
ros2 launch robot_dynamics gravity_arm380.launch.py
```

#### 通过 bringup 启动（推荐）
```bash
ros2 launch robot_bringup arm620_real.launch.py
```

### 1.3 依赖项
- rclpy
- sensor_msgs
- geometry_msgs
- robot_interfaces
- **python3-pinocchio** (核心依赖)
- numpy

### 1.4 使用示例

#### 配置工具参数
```python
from robot_interfaces.msg import ToolConfig
from geometry_msgs.msg import Pose, Point

# 创建工具配置消息
tool_config = ToolConfig()
tool_config.name = "custom_gripper"
tool_config.parent_frame = "tool0"

# 设置 TCP 偏移（相对 tool0）
tool_config.tcp_offset.position.x = 0.0
tool_config.tcp_offset.position.y = 0.0
tool_config.tcp_offset.position.z = 0.15  # 150mm

# 四元数（无旋转）
tool_config.tcp_offset.orientation.w = 1.0
tool_config.tcp_offset.orientation.x = 0.0
tool_config.tcp_offset.orientation.y = 0.0
tool_config.tcp_offset.orientation.z = 0.0

# 设置工具质量和质心
tool_config.mass = 0.5  # 500g
tool_config.com.x = 0.0
tool_config.com.y = 0.0
tool_config.com.z = 0.05  # 质心相对 TCP 偏移 50mm

# 发布配置
tool_config_pub.publish(tool_config)
```

#### 笛卡尔速度控制
```python
from geometry_msgs.msg import Twist

# 创建笛卡尔速度命令
cmd = Twist()
cmd.linear.x = 0.0      # x 方向速度 (m/s)
cmd.linear.y = 0.0      # y 方向速度
cmd.linear.z = -0.02    # z 方向速度（向下 20mm/s）
cmd.angular.x = 0.0     # 绕 x 轴角速度 (rad/s)
cmd.angular.y = 0.0     # 绕 y 轴角速度
cmd.angular.z = 0.0     # 绕 z 轴角速度

cartesian_vel_pub.publish(cmd)
```

#### 批量重力补偿计算
```python
from robot_interfaces.srv import ComputeGravity
from sensor_msgs.msg import JointState

# 创建服务客户端
client = node.create_client(ComputeGravity, '/compute_gravity')

# 准备请求
request = ComputeGravity.Request()
for i in range(10):  # 10 个轨迹点
    js = JointState()
    js.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
    js.position = [0.0, 0.5*i, -0.3*i, 0.0, 0.2*i, 0.0]  # 示例轨迹
    request.joint_trajectory.append(js)

# 调用服务
future = client.call_async(request)
rclpy.spin_until_future_complete(node, future)

# 获取结果
response = future.result()
for i, effort in enumerate(response.efforts):
    print(f"点 {i}: 重力补偿 = {effort.effort}")
```

### 1.5 参数配置

| 参数名 | 默认值 | 说明 |
|-------|--------|------|
| `robot_description` | - | URDF 字符串（从参数服务器读取） |
| `dq_max` | 2.0 | 最大关节速度限幅 (rad/s) |
| `dq_singularity_threshold` | 3.0 | 奇异点检测阈值 (rad/s) |

---

## 二、功能包架构说明

### 2.1 包类型
- **包类型**: `ament_python`
- **编程语言**: Python 3
- **核心库**: Pinocchio

### 2.2 目录结构
```
robot_dynamics/
├── CMakeLists.txt
├── package.xml
├── setup.py
├── launch/
│   ├── gravity_arm620.launch.py
│   ├── gravity_arm620_dh.launch.py
│   └── gravity_arm380.launch.py
├── robot_dynamics/
│   ├── __init__.py
│   └── gravity_compensator.py      # 主节点
└── test/
```

### 2.3 核心类说明

#### GravityCompensator（主节点类）
**文件**: `gravity_compensator.py`

**主要成员变量**:
```python
self.model          # Pinocchio 模型
self.data           # Pinocchio 数据
self.q              # 当前关节位置
self.tool_mass      # 工具质量
self.tool_com       # 工具质心
self.tcp_offset_transform  # TCP 偏移变换
self.tool0_frame_id # tool0 frame ID
```

**关键方法**:

##### `__init__()`
- 从参数服务器读取 URDF
- 构建 Pinocchio 模型
- 创建订阅和发布
- 初始化工具配置

##### `joint_callback(msg: JointState)`
实时重力补偿计算（随关节状态更新）

```python
def joint_callback(self, msg: JointState):
    # 1. 更新关节位置 self.q
    # 2. 计算机械臂本体重力: g = pin.computeGeneralizedGravity(model, data, q)
    # 3. 计算工具重力贡献: tool_torque = compute_tool_gravity_torque(q)
    # 4. 总重力 = g + tool_torque
    # 5. 发布到 /gravity_torque
```

##### `compute_tool_gravity_torque(q, debug=False)`
计算外部工具的重力贡献

**算法原理**:
1. 备份 Link6 原始惯性参数
2. 计算工具质心相对 Link6 的位置
3. 计算组合质量和质心（Link6 + 工具）
4. 临时修改模型的 Link6 惯性参数
5. 计算带工具的重力
6. 恢复原始惯性参数
7. 计算不带工具的重力
8. 工具贡献 = 带工具 - 不带工具

```python
def compute_tool_gravity_torque(self, q, debug=False):
    # 备份原始惯性
    original_inertia = self.model.inertias[joint6_idx].copy()

    # 计算组合惯性
    m_total = m_link6 + m_tool
    com_total = (m_link6 * com_link6 + m_tool * com_tool) / m_total

    # 修改模型
    self.model.inertias[joint6_idx] = new_inertia
    tau_with_tool = pin.computeGeneralizedGravity(model, data, q)

    # 恢复模型
    self.model.inertias[joint6_idx] = original_inertia
    tau_without_tool = pin.computeGeneralizedGravity(model, data, q)

    return tau_with_tool - tau_without_tool
```

##### `velocity_callback(msg: Twist)`
笛卡尔速度转关节速度（逆运动学速度映射）

**算法流程**:
1. 提取笛卡尔速度 `v_ee` (6维: 线速度 + 角速度)
2. 更新正运动学: `pin.forwardKinematics(model, data, q)`
3. 计算雅可比矩阵: `J = pin.computeFrameJacobian(model, data, q, tool0_frame_id)`
4. SVD 分解计算奇异值: `s = np.linalg.svd(J)`
5. 根据可操作度自适应调整阻尼系数 `λ`
6. 阻尼最小二乘求解: `dq = J^T * (J*J^T + λ^2*I)^{-1} * v_ee`
7. 速度限幅: `dq = clip(dq, -dq_max, dq_max)`
8. 发布关节速度到 `/joint_velocity`

**奇异点处理**:
```python
# SVD 分解
s = np.linalg.svd(J, compute_uv=False)
manipulability = np.prod(s)  # 可操作度

# 自适应阻尼
if manipulability < w_threshold:
    lambda_damping = lambda_min + (lambda_max - lambda_min) * \
                   (1.0 - manipulability / w_threshold)
else:
    lambda_damping = lambda_min

# 阻尼最小二乘法
JJT = J @ J.T
damped_inverse = np.linalg.inv(JJT + lambda_damping**2 * np.eye(6))
dq = J.T @ damped_inverse @ v_ee
```

##### `tool_config_callback(msg: ToolConfig)`
更新工具配置（质量、质心、TCP偏移）

##### `handle_compute_gravity(request, response)`
批量重力补偿计算服务

### 2.4 数据流图

```
/joint_states ──> joint_callback() ──> computeGeneralizedGravity()
                        │                        │
                        │                        v
                        │               compute_tool_gravity_torque()
                        │                        │
                        v                        v
                    self.q 更新          /gravity_torque 发布
                        │
                        v
/cartesian_velocity_cmd ──> velocity_callback()
                                    │
                                    v
                          computeFrameJacobian()
                                    │
                                    v
                              SVD + 阻尼最小二乘
                                    │
                                    v
                          /joint_velocity 发布
```

### 2.5 Pinocchio 模型构建

```python
# 从 URDF 字符串构建模型
self.model = pin.buildModelFromXML(urdf_string)
self.data = self.model.createData()

# 获取 frame ID
if self.model.existFrame("tool0"):
    self.tool0_frame_id = self.model.getFrameId("tool0")
else:
    self.tool0_frame_id = self.model.getFrameId("Link6")
```

### 2.6 坐标系说明

```
base ──> Link1 ──> Link2 ──> ... ──> Link6 ──> tool0 ──> TCP
                                          │
                                          └──> gripper (外部工具)
```

- **Link6**: 机械臂最后一个连杆
- **tool0**: 工具安装法兰坐标系
- **TCP** (Tool Center Point): 工具中心点，相对 tool0 有偏移
- **质心** (COM): 相对 TCP 有偏移

---

## 三、功能包话题说明

### 3.1 订阅话题

| 话题名称 | 消息类型 | 频率 | 说明 |
|---------|---------|-----|------|
| `/joint_states` | sensor_msgs/JointState | 100Hz | 当前关节状态，用于重力计算 |
| `/tool_config` | robot_interfaces/ToolConfig | 事件触发 | 工具配置（质量、质心、TCP 偏移） |
| `/cartesian_velocity_cmd` | geometry_msgs/Twist | 按需 | 笛卡尔空间速度命令 |

### 3.2 发布话题

| 话题名称 | 消息类型 | 频率 | 说明 |
|---------|---------|-----|------|
| `/gravity_torque` | sensor_msgs/JointState | 100Hz | 重力补偿力矩（跟随 joint_states） |
| `/joint_velocity` | std_msgs/Float64MultiArray | 按需 | 关节速度命令（来自笛卡尔速度） |

### 3.3 服务

| 服务名称 | 服务类型 | 说明 |
|---------|---------|------|
| `/compute_gravity` | robot_interfaces/ComputeGravity | 批量计算轨迹点的重力补偿 |

### 3.4 话题详细说明

#### /gravity_torque（重力补偿力矩）
**消息类型**: `sensor_msgs/JointState`

**发布频率**: 100Hz（跟随 `/joint_states`）

**内容**:
```yaml
header:
  stamp: 当前时间戳
name: ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
effort: [τ_g1, τ_g2, τ_g3, τ_g4, τ_g5, τ_g6]  # 重力补偿力矩 (Nm)
```

**订阅者**:
- robot_state_machine（状态机，用于重力补偿控制）
- robot_control（轨迹控制）

**物理意义**:
`effort[i]` 表示第 i 个关节需要施加的力矩来抵消重力（包括机械臂本体和外部工具）。

#### /tool_config（工具配置）
**消息类型**: `robot_interfaces/ToolConfig`

**发布者**: 外部应用程序或配置节点

**内容示例**:
```yaml
name: "gripper_500g"
parent_frame: "tool0"
tcp_offset:
  position: {x: 0.0, y: 0.0, z: 0.15}
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
mass: 0.5  # kg
com: {x: 0.0, y: 0.0, z: 0.05}  # 相对 TCP (m)
```

#### /cartesian_velocity_cmd（笛卡尔速度命令）
**消息类型**: `geometry_msgs/Twist`

**发布者**: robot_state_machine（笛卡尔控制模式）

**内容**:
```yaml
linear:
  x: 0.01   # x 方向线速度 (m/s)
  y: 0.0    # y 方向线速度
  z: -0.02  # z 方向线速度
angular:
  x: 0.0    # 绕 x 轴角速度 (rad/s)
  y: 0.0    # 绕 y 轴角速度
  z: 0.1    # 绕 z 轴角速度
```

**坐标系**: 世界坐标系对齐（LOCAL_WORLD_ALIGNED）

#### /joint_velocity（关节速度命令）
**消息类型**: `std_msgs/Float64MultiArray`

**订阅者**: robot_state_machine

**内容**:
```yaml
data: [ω1, ω2, ω3, ω4, ω5, ω6]  # 6个关节速度 (rad/s)
```

**计算来源**: 由 `/cartesian_velocity_cmd` 通过雅可比逆运动学计算得到

### 3.5 服务详细说明

#### /compute_gravity 服务
**服务类型**: `robot_interfaces/ComputeGravity`

**服务器**: gravity_compensator

**客户端**: robot_control（轨迹控制）

**用途**: 批量计算轨迹上所有点的重力补偿力矩

**Request**:
```yaml
joint_trajectory:  # sensor_msgs/JointState[] 数组
  - name: ['joint1', ..., 'joint6']
    position: [θ1, θ2, θ3, θ4, θ5, θ6]  # 第1个点
  - name: ['joint1', ..., 'joint6']
    position: [θ1', θ2', θ3', θ4', θ5', θ6']  # 第2个点
  - ...
```

**Response**:
```yaml
efforts:  # sensor_msgs/JointState[] 数组
  - effort: [τ_g1, τ_g2, τ_g3, τ_g4, τ_g5, τ_g6]  # 第1个点的重力补偿
  - effort: [τ_g1', τ_g2', τ_g3', τ_g4', τ_g5', τ_g6']  # 第2个点
  - ...
```

---

## 四、算法原理

### 4.1 重力补偿原理

#### 动力学方程
```
τ = M(q)q̈ + C(q,q̇)q̇ + g(q) + τ_ext
```

其中:
- `τ`: 关节力矩
- `M(q)`: 质量矩阵
- `C(q,q̇)`: 科里奥利/离心力矩阵
- `g(q)`: 重力项
- `τ_ext`: 外力

#### 重力补偿
在准静态情况下（速度慢、加速度小）:
```
τ_compensation = g(q)
```

Pinocchio 计算:
```python
g = pin.computeGeneralizedGravity(model, data, q)
```

#### 外部工具重力
通过修改 Link6 的惯性参数来等效外部工具:

```python
# 组合质量
m_total = m_link6 + m_tool

# 组合质心
com_total = (m_link6 * com_link6 + m_tool * com_tool) / m_total

# 新的惯性
I_new = Inertia(m_total, com_total, I_link6)
```

### 4.2 逆运动学速度映射

#### 雅可比矩阵
定义末端执行器速度与关节速度的关系:
```
v_ee = J(q) * q̇
```

其中:
- `v_ee`: 6维笛卡尔速度 [vx, vy, vz, ωx, ωy, ωz]
- `J(q)`: 6x6 雅可比矩阵
- `q̇`: 6维关节速度

#### 逆运动学（速度层）
```
q̇ = J^{-1} * v_ee
```

#### 阻尼最小二乘法
为避免奇异点附近的数值不稳定:
```
q̇ = J^T * (J*J^T + λ^2*I)^{-1} * v_ee
```

阻尼系数 `λ` 根据可操作度自适应调整:
```python
manipulability = ∏(σi)  # 所有奇异值的乘积

if manipulability < threshold:
    λ = λ_max  # 奇异点附近增加阻尼
else:
    λ = λ_min  # 远离奇异点使用小阻尼
```

### 4.3 奇异点检测

#### 奇异值分解
```
J = U * Σ * V^T
```

其中 `Σ = diag(σ1, σ2, ..., σ6)`

#### 可操作度
```
w = σ1 * σ2 * ... * σ6
```

- `w → 0`: 接近奇异点，某些方向无法运动
- `w` 大: 远离奇异点，操作性良好

#### 条件数
```
κ = σ_max / σ_min
```

- `κ` 大: 雅可比矩阵病态，求逆不稳定

---

## 附录

### A. 工具配置最佳实践

#### 1. 测量工具参数
```bash
# 质量: 使用电子秤测量（kg）
# 质心: 通过平衡法测量相对 TCP 的位置
# TCP 偏移: 使用 CAD 或实际测量
```

#### 2. 验证配置
```python
# 发布工具配置后，查看日志
# 应显示:
# "更新工具配置: 质量=0.500kg, 质心=[0.000, 0.000, 0.050]m"

# 查看重力补偿是否合理
ros2 topic echo /gravity_torque
```

#### 3. 校验重力补偿
```python
# 在不同姿态下，关节2的重力补偿应随着臂展变化
# 水平伸展时: 重力补偿最大
# 垂直收回时: 重力补偿接近0
```

### B. 笛卡尔控制调试

#### 查看雅可比奇异值
```bash
ros2 topic echo /rosout | grep "雅可比奇异值"
```

#### 奇异点位姿示例
```
# 臂展完全伸直（σ_min → 0）
# 关节4、5、6共线（腕部奇异）
# 关节1、2、3共面（肩部奇异）
```

#### 避免奇异点
- 规划时避开奇异位姿
- 使用冗余度优化
- 增加阻尼系数

### C. 性能优化

#### 计算频率
- 实时重力补偿: 100Hz（跟随 joint_states）
- 笛卡尔速度映射: 按需（通常 10-50Hz）
- 批量重力计算: 一次性（轨迹规划时）

#### 计算时间
- 单次重力计算: < 1ms
- 单次雅可比计算: < 1ms
- 批量计算（100点）: < 100ms

### D. 常见问题

**Q: 为什么重力补偿后机械臂还有漂移？**
A: 可能原因：
1. 工具质量配置不准确
2. 摩擦力未补偿
3. 电机零位偏差
4. URDF 惯性参数不准确

**Q: 笛卡尔速度控制抖动？**
A: 可能原因：
1. 接近奇异点，增加阻尼系数
2. 速度指令频率太高
3. 关节速度限幅太小

**Q: 如何更新 URDF 惯性参数？**
A: 修改 `robot_description` 中的 URDF 文件，重新启动节点。

### E. 参考资料
- Pinocchio 文档: https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/master/doxygen-html/
- 雅可比矩阵: https://en.wikipedia.org/wiki/Jacobian_matrix_and_determinant
- 阻尼最小二乘法: Nakamura, Yoshihiko. "Advanced Robotics: Redundancy and Optimization." (1991)
