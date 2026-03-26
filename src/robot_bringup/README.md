# robot_bringup 功能包文档

## 一、功能包使用

### 1.1 功能概述
`robot_bringup` 是系统级启动配置包，提供完整的 Launch 文件集合用于启动整个机械臂控制系统。它集成了所有必要的功能包，一键启动完整系统。

**核心功能**:
- 真实机器人完整系统启动
- Gazebo 仿真环境启动
- 多机型支持（ARM620/ARM380/ARM620_DH）
- 参数化配置
- 模块化启动

### 1.2 启动方法

#### ARM620 真机启动
```bash
ros2 launch robot_bringup arm620_real.launch.py
```

#### ARM620 DH 参数版本
```bash
ros2 launch robot_bringup arm620_dh_real.launch.py
```

#### ARM380 真机启动
```bash
ros2 launch robot_bringup arm380_real.launch.py
```

#### Gazebo 仿真启动
```bash
ros2 launch robot_bringup robot_gazebo.launch.py
```

### 1.3 启动参数

| 参数名 | 默认值 | 说明 |
|-------|--------|------|
| `use_canfd` | true | 是否使用 CAN-FD 协议 |
| `use_rviz` | true | 是否启动 RViz 可视化 |
| `use_virtual_fence` | false | 是否启用虚拟围栏 |
| `use_traj_smoother` | true | 是否启用轨迹平滑 |
| `robot_model` | arm620 | 机器人型号 |

### 1.4 使用示例

#### 带参数启动
```bash
# 不使用 CAN-FD
ros2 launch robot_bringup arm620_real.launch.py use_canfd:=false

# 启用虚拟围栏
ros2 launch robot_bringup arm620_real.launch.py use_virtual_fence:=true

# 不启动 RViz
ros2 launch robot_bringup arm620_real.launch.py use_rviz:=false
```

---

## 二、功能包架构说明

### 2.1 包类型
- **包类型**: `ament_cmake`
- **编程语言**: Python (Launch 文件)

### 2.2 目录结构
```
robot_bringup/
├── CMakeLists.txt
├── package.xml
├── launch/
│   ├── arm620_real.launch.py         # ARM620 真机启动
│   ├── arm620_dh_real.launch.py      # ARM620 DH 真机启动
│   ├── arm380_real.launch.py         # ARM380 真机启动
│   ├── robot_gazebo.launch.py        # Gazebo 仿真启动
│   └── robot_real.launch.py          # 通用真机启动
└── config/
    └── (配置文件，如有)
```

### 2.3 Launch 文件说明

#### arm620_real.launch.py

**启动的节点和 Launch 文件**:

```python
def generate_launch_description():
    return LaunchDescription([
        # 1. robot_driver - CAN 驱动
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('robot_driver'),
                    'launch',
                    'robot_driver.launch.py'
                ])
            ]),
            launch_arguments={'use_canfd': use_canfd}.items()
        ),

        # 2. robot_sdk - SDK 服务
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('robot_sdk'),
                    'launch',
                    'robot_sdk.launch.py'
                ])
            ])
        ),

        # 3. robot_description - URDF
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('robot_description'),
                    'launch',
                    'robot_description.launch.py'
                ])
            ]),
            launch_arguments={'robot_model': 'arm620'}.items()
        ),

        # 4. robot_control - 轨迹控制
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('robot_control'),
                    'launch',
                    'robot_control.launch.py'
                ])
            ])
        ),

        # 5. arm620_config - MoveIt 配置
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('arm620_config'),
                    'launch',
                    'real_moveit_demo.launch.py'
                ])
            ])
        ),

        # 6. robot_state_machine - 状态机
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('robot_state_machine'),
                    'launch',
                    'robot_state_arm620.launch.py'
                ])
            ])
        ),

        # 7. robot_dynamics - 重力补偿
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('robot_dynamics'),
                    'launch',
                    'gravity_arm620.launch.py'
                ])
            ])
        ),

        # 8. traj_smoother - 轨迹平滑（可选）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('traj_smoother_py'),
                    'launch',
                    'traj_smoother.launch.py'
                ])
            ]),
            condition=IfCondition(use_traj_smoother)
        ),

        # 9. robot_virtual_fence - 虚拟围栏（可选）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('robot_virtual_fence'),
                    'launch',
                    'virtual_fence_with_obstacles.launch.py'
                ])
            ]),
            condition=IfCondition(use_virtual_fence)
        ),
    ])
```

### 2.4 启动顺序和依赖

```
启动顺序（重要性由高到低）:

1. robot_driver (CAN 驱动)
   └─> 必须最先启动，提供关节状态

2. robot_description (URDF)
   └─> 为其他模块提供机器人模型

3. robot_dynamics (重力补偿)
   └─> 依赖 robot_description 和 joint_states

4. robot_control (轨迹控制)
   └─> 依赖 robot_dynamics

5. arm620_config (MoveIt)
   └─> 依赖 robot_description

6. robot_state_machine (状态机)
   └─> 依赖 MoveIt 和其他所有模块

7. robot_sdk (SDK 服务)
   └─> 依赖 robot_state_machine

8. traj_smoother (轨迹平滑) [可选]
   └─> 依赖 robot_state_machine

9. robot_virtual_fence (虚拟围栏) [可选]
   └─> 依赖 MoveIt
```

### 2.5 系统启动流程图

```
┌──────────────────┐
│ Launch 文件启动  │
└────────┬─────────┘
         │
         v
┌──────────────────────────┐
│ 1. robot_driver          │
│    - CAN 总线初始化      │
│    - 开始 100Hz 状态发布 │
└────────┬─────────────────┘
         │
         v
┌──────────────────────────┐
│ 2. robot_description     │
│    - URDF 加载           │
│    - robot_state_pub启动 │
└────────┬─────────────────┘
         │
         v
┌──────────────────────────┐
│ 3. robot_dynamics        │
│    - Pinocchio 模型构建  │
│    - 重力补偿服务就绪    │
└────────┬─────────────────┘
         │
         v
┌──────────────────────────┐
│ 4. robot_control         │
│    - Action 服务器就绪   │
└────────┬─────────────────┘
         │
         v
┌──────────────────────────┐
│ 5. MoveIt (arm620_config)│
│    - move_group 启动     │
│    - 规划器加载          │
└────────┬─────────────────┘
         │
         v
┌──────────────────────────┐
│ 6. robot_state_machine   │
│    - 状态机初始化        │
│    - 等待模式切换        │
└────────┬─────────────────┘
         │
         v
┌──────────────────────────┐
│ 7. robot_sdk             │
│    - SDK 服务就绪        │
└────────┬─────────────────┘
         │
         v
┌──────────────────────────┐
│ 系统就绪，等待命令       │
└──────────────────────────┘
```

---

## 三、功能包话题说明

### 3.1 说明
`robot_bringup` 本身不发布或订阅话题，它只负责启动其他功能包。所有话题来自被启动的功能包。

### 3.2 系统核心话题汇总

启动后，系统会创建以下核心话题：

#### 状态反馈话题
| 话题名称 | 消息类型 | 频率 | 来源 |
|---------|---------|-----|------|
| `/joint_states` | sensor_msgs/JointState | 100Hz | robot_driver |
| `/gravity_torque` | sensor_msgs/JointState | 100Hz | robot_dynamics |

#### 控制命令话题
| 话题名称 | 消息类型 | 来源 |
|---------|---------|------|
| `/motor_control_msg` | robot_interfaces/RobotControlMsg | robot_state_machine |
| `/gripper_control_msg` | robot_interfaces/GripperControl | robot_state_machine |

#### 规划话题
| 话题名称 | 消息类型 | 来源 |
|---------|---------|------|
| `/raw_joint_trajectory` | trajectory_msgs/JointTrajectory | robot_state_machine |
| `/joint_trajectory` | trajectory_msgs/JointTrajectory | traj_smoother |

#### 模式控制话题
| 话题名称 | 消息类型 | 来源 |
|---------|---------|------|
| `/robotic_arm_control_mode` | std_msgs/UInt8 | robot_sdk/robot_input |

### 3.3 系统服务汇总

| 服务名称 | 服务类型 | 服务器 |
|---------|---------|-------|
| `/sdk_cmd` | robot_interfaces/SdkRecv | robot_sdk |
| `/compute_gravity` | robot_interfaces/ComputeGravity | robot_dynamics |

### 3.4 系统 Action 汇总

| Action 名称 | Action 类型 | 服务器 |
|-----------|-----------|-------|
| `/arm_controller/follow_joint_trajectory` | FollowJointTrajectory | robot_control |

---

## 附录

### A. 系统检查命令

#### 启动后系统检查
```bash
# 1. 检查所有节点是否运行
ros2 node list

# 预期输出:
# /robot_driver_node
# /robot_state_machine
# /robot_control
# /robot_sdk
# /gravity_compensator
# /traj_smoother
# /move_group
# ...

# 2. 检查关节状态发布
ros2 topic hz /joint_states
# 预期: 约 100Hz

# 3. 检查 TF 树
ros2 run tf2_tools view_frames
# 生成 frames.pdf

# 4. 检查服务
ros2 service list | grep -E "sdk_cmd|compute_gravity"

# 5. 检查 Action
ros2 action list
```

### B. 启动失败排查

#### 常见启动错误

**1. CAN 设备打开失败**
```
[robot_driver] 错误: 无法打开 CAN 设备 can0
```
**解决**:
```bash
# 检查 CAN 设备
ip link show can0

# 启动 CAN 接口
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up
```

**2. MoveIt 规划器加载失败**
```
[move_group] OMPL 规划器加载失败
```
**解决**: 检查 `arm620_config/config/ompl_planning.yaml` 配置

**3. 重力补偿服务不可用**
```
[robot_control] 等待 /compute_gravity 服务超时
```
**解决**: 检查 `robot_dynamics` 节点是否正常运行

### C. 最小系统启动

如果只需要基本控制，可以只启动部分模块：

```python
# minimal_bringup.launch.py
def generate_launch_description():
    return LaunchDescription([
        # 只启动驱动和描述
        IncludeLaunchDescription(..., 'robot_driver', ...),
        IncludeLaunchDescription(..., 'robot_description', ...),
    ])
```

### D. 性能优化建议

1. **减少日志输出**: 设置日志级别为 WARN
   ```bash
   ros2 launch robot_bringup arm620_real.launch.py --log-level WARN
   ```

2. **禁用不必要的模块**: 通过参数关闭
   ```bash
   ros2 launch robot_bringup arm620_real.launch.py use_rviz:=false use_virtual_fence:=false
   ```

3. **优化 MoveIt 规划时间**: 修改 `ompl_planning.yaml` 中的 `planning_time`

### E. 系统架构总览

```
应用层:  robot_sdk, robot_input, robot_test_py
          ↓
控制层:  robot_state_machine (MoveIt集成)
          ↓
规划层:  robot_control, traj_smoother, robot_virtual_fence
          ↓
动力学:  robot_dynamics (Pinocchio)
          ↓
驱动层:  robot_driver (CAN总线)
          ↓
硬件层:  电机控制器
```

### F. 常用启动组合

#### 1. 完整系统（开发/生产）
```bash
ros2 launch robot_bringup arm620_real.launch.py
```

#### 2. 仿真系统
```bash
ros2 launch robot_bringup robot_gazebo.launch.py
```

#### 3. 调试系统（无虚拟围栏）
```bash
ros2 launch robot_bringup arm620_real.launch.py use_virtual_fence:=false
```

#### 4. 远程系统（无 RViz）
```bash
ros2 launch robot_bringup arm620_real.launch.py use_rviz:=false
```

### G. 参考资料
- ROS2 Launch: https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Launch-Main.html
- Launch 文件编写: https://docs.ros.org/en/humble/How-To-Guides/Launch-file-different-formats.html
