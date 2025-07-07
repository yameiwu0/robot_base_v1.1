import time
from enum import IntEnum

import numpy as np

import rclpy
from rclpy.node import Node
from robot_interfaces.msg import QtRecv
from geometry_msgs.msg import Pose
from std_msgs.msg import Int32MultiArray, UInt8MultiArray, MultiArrayLayout, Float64MultiArray

class WorkMode(IntEnum):
    BACKTOSTART             = 0
    DISABLE                 = 1
    JOINTCONTROL            = 2
    CARTESIAN               = 3
    MOVEJ                   = 4
    MOVEL                   = 5
    MOVEC                   = 6
    TEACH                   = 7
    TEACHREPEAT             = 8
    STATEOPERATION          = 9
    LOADSTATE               = 10
    BACKTOINITIAL           = 11
    MOTORZEROPOSITIONSET    = 12
    GRIPPERCONTROL          = 13
    TEACHSTOP               = 14

class Arm(Node):
    def __init__(self):
        super().__init__('arm_qt_cmd')
        self.publisher_ = self.create_publisher(QtRecv, 'qt_cmd', 10)
        times_since_last_log = 0
        while self.publisher_.get_subscription_count() < 1:
            if not times_since_last_log:
                print('Waiting...')
            times_since_last_log = (times_since_last_log + 1) % 10
            time.sleep(0.1)

    def DisableArm(self):
        arm_ctrl_msg = QtRecv()
        arm_ctrl_msg.working_mode = WorkMode.DISABLE
        self.publisher_.publish(arm_ctrl_msg)

    def ResetArm(self):
        arm_ctrl_msg = QtRecv()
        arm_ctrl_msg.working_mode = WorkMode.BACKTOSTART
        self.publisher_.publish(arm_ctrl_msg)
    
    def MoveWithPoseGoal(self, pose : np.ndarray):
        if pose.size != 6:
            print("poision command invalid")
        arm_ctrl_msg = QtRecv()
        arm_ctrl_msg.working_mode = WorkMode.MOVEL
        arm_ctrl_msg.arm_pose_goal.data = pose.tolist()
        self.publisher_.publish(arm_ctrl_msg)

    def MoveWithJointAngle(self, joint_angles : np.ndarray):
        if joint_angles.size != 6:
            print("joint_angles length invalid")
        arm_ctrl_msg = QtRecv()
        arm_ctrl_msg.working_mode = WorkMode.MOVEJ
        arm_ctrl_msg.joint_angles_goal.data = joint_angles.tolist()

        self.publisher_.publish(arm_ctrl_msg)
            
    def GripperControl(self, gripper_cmd : np.ndarray):
        if gripper_cmd.size != 4:
            print("gripper_cmd length invalid")
        arm_ctrl_msg = QtRecv()
        arm_ctrl_msg.working_mode = WorkMode.GRIPPERCONTROL

        arm_ctrl_msg.gripper_goal = gripper_cmd

        self.publisher_.publish(arm_ctrl_msg)
            
    def JOINT_Print(self):
        arm_ctrl_msg = QtRecv()
        arm_ctrl_msg.working_mode = WorkMode.JOINT_PRINT
        self.publisher_.publish(arm_ctrl_msg)

    def SwitchWorkMode(work_mode : WorkMode):
        pass
