import time
import numpy as np

from arm import Arm
import rclpy

def main():
    rclpy.init(args=None)
    self_arm = Arm()
    
    ####################################
    #gripper
    #self_arm.GripperControl(np.array([1,100,40,100]))
    
    #movj
    array = np.array([20, 0, 0, 0, 0, 0], dtype=np.float64)
    self_arm.MoveWithJointAngle(array)
    array = np.array([100, 0, 0, 0, 0, 0], dtype=np.float64)
    time.sleep(3)
    self_arm.MoveWithJointAngle(array)
    time.sleep(3)
    

    #print
    #self_arm.JOINT_Print()
    
    #disable
    #self_arm.DisableArm()
    #time.sleep(3)
    
    #enable
    #self_arm.EnableArm()
    #time.sleep(3)
    
    #reset
    #self_arm.ResetArm()
    #time.sleep(3)
    
    #movl
    #pose = np.array([-0.2, 0.0, 0.4, 0, 0, 0], dtype=np.float64)  
    #self_arm.MoveWithPoseGoal(pose)
    
    ####################################

    rclpy.shutdown()
    
main()
