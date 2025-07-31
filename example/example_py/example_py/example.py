import time
import numpy as np

from arm import Arm
import rclpy

def main():
    rclpy.init(args=None)
    self_arm = Arm()
    
    ####################################
    #gripper
    # self_arm.GripperControl(np.array([1,100,40,100]))
    
    #movj
    while 1 :
    	array = np.array([160.78, 32.23, 61.13, 32.51, -87.63, 0], dtype=np.float64)
    	self_arm.MoveWithJointAngle(array)
    	array = np.array([160.78, 47.23, 0, 32.51, 0, 0], dtype=np.float64)
    	time.sleep(3)
    	self_arm.MoveWithJointAngle(array)
    	time.sleep(3)
    

    #print
    # self_arm.JOINTPrint()
    
    #disable
    # self_arm.DisableArm()
    # time.sleep(3)
    
    #reset
    # self_arm.ResetArm()
    # time.sleep(3)
    
    #movl
    # pose = np.array([-0.2, 0.0, 0.4, 0, 0, 0], dtype=np.float64)  
    # self_arm.MoveWithPoseGoal(pose)

    #gripper_control
    # grippr_pose = np.array([0, 100, 50, 50], dtype=np.float64)  
    # self_arm.UsrParamSet(grippr_pose)
    
    #usr_param
    # usr_param =[1, 8, 170] 
    # self_arm.UsrParamSet(usr_param)
    
    ####################################

    rclpy.shutdown()
    
main()
