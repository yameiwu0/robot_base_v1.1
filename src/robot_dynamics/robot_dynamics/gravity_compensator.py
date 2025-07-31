import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

import pinocchio as pin
from pinocchio.robot_wrapper import RobotWrapper

import numpy as np
import os
import tempfile

class GravityCompensator(Node):
    def __init__(self):
        super().__init__('gravity_compensator')

        # === 从参数服务器读取 robot_description（URDF 字符串）===
        self.declare_parameter('robot_description', '')
        urdf_string = self.get_parameter('robot_description').get_parameter_value().string_value
        
        if not urdf_string:
            self.get_logger().error(" 参数 'robot_description' 未设置！")
            return

        try:
            self.model = pin.buildModelFromXML(urdf_string)
            self.data = self.model.createData()
            
            # 获取关节名称
            self.joint_names = [
                name for idx, name in enumerate(self.model.names)
                if idx > 0 and self.model.joints[idx].nq > 0
            ]
            
            self.get_logger().info(f"成功加载模型，关节数量: {len(self.joint_names)}")
            
        except Exception as e:
            self.get_logger().error(f"模型构建失败: {str(e)}")
            return


        # === 订阅与发布 ===
        self.create_subscription(JointState, '/joint_states', self.joint_callback, 10)
        self.torque_pub = self.create_publisher(JointState, '/gravity_torque', 10)

        self.get_logger().info("Gravity compensator node started with robot_description.")

    def joint_callback(self, msg: JointState):
        try:
            q = np.zeros(self.model.nq)

            for i, name in enumerate(self.joint_names):
                if name in msg.name:
                    idx = msg.name.index(name)
                    q[i] = msg.position[idx]
               
            g = pin.computeGeneralizedGravity(self.model, self.data, q)

            torque_msg = JointState()
            torque_msg.header.stamp = self.get_clock().now().to_msg()
            torque_msg.name = self.joint_names
            torque_msg.effort = g.tolist()
            self.torque_pub.publish(torque_msg)

        except Exception as e:
            self.get_logger().error(f"关节状态处理失败: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = GravityCompensator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

