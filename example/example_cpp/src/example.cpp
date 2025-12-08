#include <chrono>
#include <thread>
#include <memory>
#include <iostream>

#include "rclcpp/rclcpp.hpp"
#include "example_cpp/arm.hpp"  

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto arm = std::make_shared<Arm>();

    /**************************/
    // 1. RESET
    arm->ResetArm();
    std::this_thread::sleep_for(std::chrono::seconds(3));

    // 2. DISABLE
    arm->DisableArm();
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 3. JOINT CONTROL
    arm->JointCtrlArm(4, 1);
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 4. JOINT STOP
    arm->JointStop();
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 5. MOVEJ
    std::vector<double> joint_angles = {0.0, 20.0, -20.0, 0, 0, 0};
    arm->MoveWithJointAngle(joint_angles);
    std::this_thread::sleep_for(std::chrono::seconds(3));

    // 6. MOVEL
    std::vector<double> pose = {0.1, 0.2, 0.3, 0, 0, 0};
    arm->MoveWithPoseGoal(pose);
    std::this_thread::sleep_for(std::chrono::seconds(3));

    // 7. TEACH
    arm->Teach();
    std::this_thread::sleep_for(std::chrono::seconds(3));

    // 8. TEACH STOP
    arm->TeachStop();
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 9. TEACH REPEAT
    arm->TeachRepeat();
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 10. GRIPPER CONTROL
    std::vector<double> gripper_cmd1 = {1, 100.0, 40.0, 100.0};
    arm->GripperControl(gripper_cmd1);

    std::vector<double> gripper_cmd2 = {2, 0x01, 0x06, 0x01, 0x03, 0x01, 0xF4, 0x78};
    arm->GripperControl(gripper_cmd2);

    // 11. ZERO POSITION SET
    arm->ZeroPositionSet();
    std::this_thread::sleep_for(std::chrono::seconds(3));

    // 12. BACK TO INITIAL
    arm->BackToInitial();
    std::this_thread::sleep_for(std::chrono::seconds(3));

    // 13. USER PARAM SET
    arm->UsrParamSet(1, 8, 170);
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 14. USER PARAM GET
    uint8_t joint_id = 4;
    arm->UsrParamGet(joint_id);
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 15. JOINT PRINT
    arm->JOINTPrint();
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 16. SPEED CONFIG
    std::vector<double> motion_config = {0.3, 0.3};
    arm->SetMotionProfile(motion_config);
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 17. FORWARD KINEMATICS (正解)
    std::vector<double> fk_joint_angles = {0.0, 30.0, -45.0, 0.0, 15.0, 0.0};
    auto fk_pose = arm->ForwardKinematics(fk_joint_angles);
    if (!fk_pose.empty()) {
        std::cout << "正解结果: [" << fk_pose[0] << ", " << fk_pose[1] << ", "
                  << fk_pose[2] << ", " << fk_pose[3] << ", " << fk_pose[4]
                  << ", " << fk_pose[5] << "]" << std::endl;
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 18. INVERSE KINEMATICS (逆解)
    std::vector<double> ik_target_pose = {0.3, 0.0, 0.5, 0.0, 0.0, 90.0};
    auto ik_joint_angles = arm->InverseKinematics(ik_target_pose);
    if (!ik_joint_angles.empty()) {
        std::cout << "逆解结果: [" << ik_joint_angles[0] << ", " << ik_joint_angles[1]
                  << ", " << ik_joint_angles[2] << ", " << ik_joint_angles[3]
                  << ", " << ik_joint_angles[4] << ", " << ik_joint_angles[5]
                  << "]" << std::endl;
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));

    /***************************/
    rclcpp::shutdown();
    return 0;
}

