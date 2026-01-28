# robot_input 功能包文档

## 一、功能包使用

### 1.1 功能概述
`robot_input` 提供键盘和 TCP 远程控制接口，允许用户通过键盘或网络连接来手动控制机械臂。适用于调试、演示和远程操作场景。

**核心功能**:
- 键盘控制（关节/笛卡尔空间）
- TCP 远程控制服务器
- 多种工作模式快速切换
- 示教操作
- 状态保存与加载
- 自定义通信协议

### 1.2 启动方法

#### 键盘控制
```bash
ros2 run robot_input robot_input_keyboard
```

#### TCP 控制
```bash
ros2 run robot_input robot_input_tcp --ros-args -p port:=8888
```

### 1.3 依赖项
- rclpy
- robot_interfaces
- geometry_msgs
- std_msgs
- **pynput** (Python 键盘监听库)

### 1.4 键盘控制按键映射

#### 模式切换键
| 按键 | 功能 | 说明 |
|-----|------|------|
| `F1` | 回到初始位置 | BACKTOSTART 模式 |
| `F2` | 电机失能 | DISABLE 模式 |
| `F3` | 关节控制 | JOINTCONTROL 模式 |
| `F4` | 笛卡尔控制 | CARTESIAN 模式 |
| `F5` | 示教模式 | TEACH 模式 |
| `F6` | 示教重复 | TEACHREPEAT 模式 |
| `ESC` | 退出程序 | 终止键盘控制 |

#### 关节控制模式 (F3)
| 按键 | 功能 |
|-----|------|
| `1` / `!` | 关节1 正向/反向 |
| `2` / `@` | 关节2 正向/反向 |
| `3` / `#` | 关节3 正向/反向 |
| `4` / `$` | 关节4 正向/反向 |
| `5` / `%` | 关节5 正向/反向 |
| `6` / `^` | 关节6 正向/反向 |

#### 笛卡尔控制模式 (F4)
| 按键 | 功能 | 说明 |
|-----|------|------|
| `W` / `S` | X 轴正向/反向 | 前进/后退 |
| `A` / `D` | Y 轴正向/反向 | 左移/右移 |
| `Q` / `E` | Z 轴正向/反向 | 上升/下降 |
| `I` / `K` | 绕 X 轴旋转 | Roll |
| `J` / `L` | 绕 Y 轴旋转 | Pitch |
| `U` / `O` | 绕 Z 轴旋转 | Yaw |
| `T` | 切换工具坐标系 | 工具/基座坐标系 |

#### 示教控制 (F5)
| 按键 | 功能 |
|-----|------|
| `R` | 开始录制 |
| `T` | 停止录制 |
| `Y` | 删除录制 |
| `P` | 回放示教 |

#### MoveJ/MoveL 快捷操作
| 按键 | 功能 |
|-----|------|
| `M` | MoveJ 到预设位置1 |
| `N` | MoveL 直线运动 |

### 1.5 使用示例

#### 键盘控制示例
```bash
# 1. 启动系统
ros2 launch robot_bringup arm620_real.launch.py

# 2. 启动键盘控制（新终端）
ros2 run robot_input robot_input_keyboard

# 3. 操作流程
# - 按 F1 使能并回到初始位置
# - 按 F3 进入关节控制模式
# - 按住 1 键，关节1 正向运动
# - 释放 1 键，停止运动
# - 按 F4 进入笛卡尔控制模式
# - 按住 W 键，沿 X 轴正向移动
# - 按 ESC 退出
```

#### TCP 客户端示例 (Python)
```python
import socket
import json

class RobotTCPClient:
    def __init__(self, host='localhost', port=8888):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.connect((host, port))

    def send_command(self, cmd_type, data):
        """发送命令"""
        message = {
            'type': cmd_type,
            'data': data
        }
        msg_str = json.dumps(message) + '\n'
        self.sock.sendall(msg_str.encode('utf-8'))

        # 接收响应
        response = self.sock.recv(4096).decode('utf-8')
        return json.loads(response)

    def switch_mode(self, mode):
        """切换工作模式"""
        return self.send_command('mode', {'mode': mode})

    def move_j(self, joints):
        """关节空间运动"""
        return self.send_command('movej', {'joints': joints})

    def move_l(self, offset):
        """直线运动"""
        return self.send_command('movel', {'offset': offset})

    def close(self):
        self.sock.close()

# 使用示例
client = RobotTCPClient('192.168.1.100', 8888)

# 切换到 MOVEJ 模式
client.switch_mode(5)

# 移动到指定角度
response = client.move_j([0, 30, -60, 0, 30, 0])
print(f"执行结果: {response}")

client.close()
```

---

## 二、功能包架构说明

### 2.1 包类型
- **包类型**: `ament_python`
- **编程语言**: Python 3
- **构建系统**: setuptools

### 2.2 目录结构
```
robot_input/
├── setup.py
├── package.xml
├── robot_input/
│   ├── __init__.py
│   ├── keyboard/
│   │   ├── __init__.py
│   │   ├── keyboard_controller.py    # 键盘控制主程序
│   │   ├── key_mappings.py           # 按键映射配置
│   │   └── robot_messages.py         # 消息构造器
│   ├── tcp/
│   │   ├── __init__.py
│   │   ├── tcp_controller.py         # TCP 服务器
│   │   └── tcp_handler.py            # TCP 请求处理
│   └── common/
│       ├── __init__.py
│       └── protocol.py               # 通信协议定义
└── resource/
```

### 2.3 核心模块说明

#### keyboard_controller.py（键盘控制器）

**主类**: `KeyboardController`

**主要成员**:
```python
class KeyboardController(Node):
    def __init__(self):
        super().__init__('keyboard_controller')

        # 发布者
        self.mode_pub = self.create_publisher(UInt8, '/robotic_arm_control_mode', 10)
        self.jointctrl_pub = self.create_publisher(KeyPressedAction, '/jointctrl_action', 10)
        self.cartesian_pub = self.create_publisher(KeyPressedAction, '/cartesian_action', 10)
        self.movej_pub = self.create_publisher(Float64MultiArray, '/movej_action', 10)
        self.movel_pub = self.create_publisher(Float64MultiArray, '/movel_action', 10)
        self.teach_pub = self.create_publisher(String, '/teach_action', 10)

        # 状态
        self.current_mode = 0
        self.use_tool_frame = False  # 是否使用工具坐标系
        self.key_states = {}  # 按键状态缓存

        # 键盘监听器
        from pynput import keyboard
        self.listener = keyboard.Listener(
            on_press=self.on_key_press,
            on_release=self.on_key_release)
```

**关键方法**:

##### `on_key_press(key)`
按键按下回调

```python
def on_key_press(self, key):
    """按键按下回调"""
    try:
        # 功能键处理
        if key == keyboard.Key.f1:
            self.switch_mode(0)  # BACKTOSTART
        elif key == keyboard.Key.f2:
            self.switch_mode(1)  # DISABLE
        elif key == keyboard.Key.f3:
            self.switch_mode(3)  # JOINTCONTROL
        elif key == keyboard.Key.f4:
            self.switch_mode(4)  # CARTESIAN
        elif key == keyboard.Key.f5:
            self.switch_mode(2)  # TEACH
        elif key == keyboard.Key.esc:
            print("\n按下 ESC，退出键盘控制")
            self.listener.stop()
            return False

        # 模式相关按键
        if self.current_mode == 3:  # 关节控制模式
            self.handle_joint_control(key, is_pressed=True)
        elif self.current_mode == 4:  # 笛卡尔控制模式
            self.handle_cartesian_control(key, is_pressed=True)

    except AttributeError:
        pass  # 特殊键
```

##### `on_key_release(key)`
按键释放回调

```python
def on_key_release(self, key):
    """按键释放回调"""
    if self.current_mode == 3:
        self.handle_joint_control(key, is_pressed=False)
    elif self.current_mode == 4:
        self.handle_cartesian_control(key, is_pressed=False)
```

##### `handle_joint_control(key, is_pressed)`
处理关节控制按键

```python
def handle_joint_control(self, key, is_pressed):
    """处理关节控制"""
    joint_key_map = {
        '1': (0, 1),   # 关节1 正向
        '!': (0, -1),  # 关节1 反向 (Shift+1)
        '2': (1, 1),   # 关节2 正向
        '@': (1, -1),  # 关节2 反向
        '3': (2, 1),
        '#': (2, -1),
        '4': (3, 1),
        '$': (3, -1),
        '5': (4, 1),
        '%': (4, -1),
        '6': (5, 1),
        '^': (5, -1),
    }

    key_char = getattr(key, 'char', None)
    if key_char in joint_key_map:
        joint_idx, direction = joint_key_map[key_char]

        msg = KeyPressedAction()
        msg.key_code = joint_idx
        msg.is_pressed = is_pressed
        # direction 通过速度符号传递

        self.jointctrl_pub.publish(msg)

        if is_pressed:
            print(f"关节{joint_idx+1} {'正向' if direction > 0 else '反向'}运动")
        else:
            print(f"关节{joint_idx+1} 停止")
```

##### `handle_cartesian_control(key, is_pressed)`
处理笛卡尔控制按键

```python
def handle_cartesian_control(self, key, is_pressed):
    """处理笛卡尔控制"""
    cartesian_key_map = {
        'w': 0,  # +X
        's': 1,  # -X
        'a': 2,  # +Y
        'd': 3,  # -Y
        'q': 4,  # +Z
        'e': 5,  # -Z
        'i': 6,  # +Rx (Roll)
        'k': 7,  # -Rx
        'j': 8,  # +Ry (Pitch)
        'l': 9,  # -Ry
        'u': 10, # +Rz (Yaw)
        'o': 11, # -Rz
    }

    key_char = getattr(key, 'char', None)

    # 切换坐标系
    if key_char == 't':
        self.use_tool_frame = not self.use_tool_frame
        frame = "工具坐标系" if self.use_tool_frame else "基座坐标系"
        print(f"切换到 {frame}")
        return

    if key_char in cartesian_key_map:
        direction = cartesian_key_map[key_char]

        msg = KeyPressedAction()
        msg.key_code = direction
        msg.is_pressed = is_pressed
        msg.use_tool_frame = self.use_tool_frame

        self.cartesian_pub.publish(msg)

        if is_pressed:
            axis_names = ['X+', 'X-', 'Y+', 'Y-', 'Z+', 'Z-',
                         'Rx+', 'Rx-', 'Ry+', 'Ry-', 'Rz+', 'Rz-']
            print(f"笛卡尔运动: {axis_names[direction]}")
```

##### `switch_mode(mode)`
切换工作模式

```python
def switch_mode(self, mode):
    """切换工作模式"""
    if self.current_mode != mode:
        msg = UInt8()
        msg.data = mode
        self.mode_pub.publish(msg)
        self.current_mode = mode

        mode_names = {
            0: "回到初始位置",
            1: "电机失能",
            2: "示教模式",
            3: "关节控制",
            4: "笛卡尔控制"
        }
        print(f"\n=== 切换到: {mode_names.get(mode, '未知模式')} ===")
```

#### tcp_controller.py（TCP 服务器）

**主类**: `TCPController`

**主要成员**:
```python
class TCPController(Node):
    def __init__(self):
        super().__init__('tcp_controller')

        # 参数
        self.declare_parameter('port', 8888)
        self.port = self.get_parameter('port').value

        # 发布者（同键盘控制）
        self.mode_pub = self.create_publisher(...)
        # ...

        # TCP 服务器
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server_socket.bind(('0.0.0.0', self.port))
        self.server_socket.listen(5)

        # 启动服务线程
        self.server_thread = threading.Thread(target=self.accept_clients)
        self.server_thread.start()
```

**关键方法**:

##### `accept_clients()`
接受客户端连接

```python
def accept_clients(self):
    """接受客户端连接"""
    self.get_logger().info(f'TCP 服务器启动，监听端口: {self.port}')

    while rclpy.ok():
        try:
            client_socket, address = self.server_socket.accept()
            self.get_logger().info(f'客户端连接: {address}')

            # 为每个客户端创建新线程
            client_thread = threading.Thread(
                target=self.handle_client,
                args=(client_socket, address))
            client_thread.start()

        except Exception as e:
            self.get_logger().error(f'接受连接失败: {e}')
```

##### `handle_client(socket, address)`
处理客户端请求

```python
def handle_client(self, client_socket, address):
    """处理单个客户端"""
    try:
        while True:
            # 接收数据
            data = client_socket.recv(4096)
            if not data:
                break

            # 解析 JSON
            message = json.loads(data.decode('utf-8'))
            cmd_type = message.get('type')
            cmd_data = message.get('data', {})

            # 处理命令
            response = self.process_command(cmd_type, cmd_data)

            # 发送响应
            response_str = json.dumps(response) + '\n'
            client_socket.sendall(response_str.encode('utf-8'))

    except Exception as e:
        self.get_logger().error(f'客户端 {address} 错误: {e}')
    finally:
        client_socket.close()
        self.get_logger().info(f'客户端 {address} 断开')
```

##### `process_command(cmd_type, data)`
处理命令

```python
def process_command(self, cmd_type, data):
    """处理命令"""
    if cmd_type == 'mode':
        # 切换模式
        mode = data.get('mode', 0)
        self.switch_mode(mode)
        return {'success': True, 'message': f'切换到模式 {mode}'}

    elif cmd_type == 'movej':
        # 关节运动
        joints = data.get('joints', [])
        msg = Float64MultiArray()
        msg.data = joints
        self.movej_pub.publish(msg)
        return {'success': True, 'message': 'MoveJ 命令已发送'}

    elif cmd_type == 'movel':
        # 直线运动
        offset = data.get('offset', [])
        msg = Float64MultiArray()
        msg.data = offset
        self.movel_pub.publish(msg)
        return {'success': True, 'message': 'MoveL 命令已发送'}

    elif cmd_type == 'query':
        # 查询状态
        return self.query_state()

    else:
        return {'success': False, 'message': f'未知命令: {cmd_type}'}
```

### 2.4 数据流图

```
键盘/TCP 输入
    ↓
KeyboardController / TCPController
    ↓
┌─────────────────────────────┐
│  解析输入（按键/网络消息）   │
└──────────┬──────────────────┘
           │
           v
    ┌──────┴──────┬──────┬──────┐
    │             │      │      │
    v             v      v      v
模式切换     关节控制  笛卡尔控制  示教操作
    │             │      │      │
    v             v      v      v
发布对应话题
    │
    v
robot_state_machine (处理)
```

---

## 三、功能包话题说明

### 3.1 订阅话题
无（纯输入节点）

### 3.2 发布话题

| 话题名称 | 消息类型 | 说明 |
|---------|---------|------|
| `/robotic_arm_control_mode` | std_msgs/UInt8 | 工作模式切换 |
| `/jointctrl_action` | robot_interfaces/KeyPressedAction | 关节控制动作 |
| `/cartesian_action` | robot_interfaces/KeyPressedAction | 笛卡尔控制动作 |
| `/movej_action` | std_msgs/Float64MultiArray | MoveJ 目标 |
| `/movel_action` | std_msgs/Float64MultiArray | MoveL 偏移 |
| `/movec_action` | robot_interfaces/MoveCAction | MoveC 圆弧 |
| `/teach_action` | std_msgs/String | 示教操作 |
| `/teachrepeat_action` | std_msgs/String | 示教重复 |
| `/sd_state_action` | robot_interfaces/StateAction | 状态保存/删除 |
| `/loadstate_action` | std_msgs/String | 加载状态 |

### 3.3 TCP 协议说明

#### 通信格式
- **编码**: UTF-8
- **格式**: JSON
- **分隔符**: 换行符 `\n`

#### 请求格式
```json
{
    "type": "command_type",
    "data": {
        "param1": value1,
        "param2": value2
    }
}
```

#### 响应格式
```json
{
    "success": true/false,
    "message": "执行结果消息",
    "data": {
        "result_key": result_value
    }
}
```

#### 支持的命令类型

##### 1. mode - 切换模式
**请求**:
```json
{
    "type": "mode",
    "data": {"mode": 5}
}
```

##### 2. movej - 关节运动
**请求**:
```json
{
    "type": "movej",
    "data": {"joints": [0, 30, -60, 0, 30, 0]}
}
```

##### 3. movel - 直线运动
**请求**:
```json
{
    "type": "movel",
    "data": {"offset": [0.1, 0, 0, 0, 0, 0]}
}
```

##### 4. query - 查询状态
**请求**:
```json
{
    "type": "query",
    "data": {}
}
```

**响应**:
```json
{
    "success": true,
    "data": {
        "current_mode": 5,
        "joint_angles": [0, 30, -60, 0, 30, 0],
        "cartesian_pose": [0.3, 0.1, 0.4, 0, 1.57, 0]
    }
}
```

---

## 附录

### A. 完整按键映射表

```python
# key_mappings.py

KEY_MAPPINGS = {
    # 模式切换
    'F1': {'type': 'mode', 'value': 0, 'description': '回到初始位置'},
    'F2': {'type': 'mode', 'value': 1, 'description': '电机失能'},
    'F3': {'type': 'mode', 'value': 3, 'description': '关节控制'},
    'F4': {'type': 'mode', 'value': 4, 'description': '笛卡尔控制'},
    'F5': {'type': 'mode', 'value': 2, 'description': '示教模式'},
    'F6': {'type': 'mode', 'value': 8, 'description': '示教重复'},
    'ESC': {'type': 'exit', 'description': '退出程序'},

    # 关节控制（F3 模式）
    '1': {'type': 'joint', 'joint': 0, 'direction': 1},
    '!': {'type': 'joint', 'joint': 0, 'direction': -1},
    '2': {'type': 'joint', 'joint': 1, 'direction': 1},
    '@': {'type': 'joint', 'joint': 1, 'direction': -1},
    # ...

    # 笛卡尔控制（F4 模式）
    'W': {'type': 'cartesian', 'axis': 'X', 'direction': 1},
    'S': {'type': 'cartesian', 'axis': 'X', 'direction': -1},
    'A': {'type': 'cartesian', 'axis': 'Y', 'direction': 1},
    'D': {'type': 'cartesian', 'axis': 'Y', 'direction': -1},
    # ...
}
```

### B. 安全注意事项

1. **紧急停止**: 按 `F2` 立即失能电机
2. **工作空间**: 确保机械臂周围无障碍物
3. **速度控制**: 首次使用时降低速度
4. **权限**: TCP 控制建议设置认证

### C. 故障排查

**Q: 键盘无响应？**
A: 检查：
1. pynput 库是否安装：`pip3 install pynput`
2. 终端是否获得焦点
3. robot_state_machine 是否运行

**Q: TCP 连接失败？**
A: 检查：
1. 端口是否被占用：`netstat -tuln | grep 8888`
2. 防火墙设置
3. IP 地址和端口是否正确

### D. 参考资料
- pynput 文档: https://pynput.readthedocs.io/
- Python socket: https://docs.python.org/3/library/socket.html
