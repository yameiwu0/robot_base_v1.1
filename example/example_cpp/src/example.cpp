#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "example_cpp/arm.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  Arm arm;
  
  /**************************/
  //movj
  float angles[6]={0.0, 20.0, -20.0, 0, 0, 0};
  arm.MoveWithJointAngle(angles);
  std::this_thread::sleep_for(std::chrono::seconds(3));
  
  //disable
  arm.DisableArm();
  std::this_thread::sleep_for(std::chrono::seconds(1));
    
  //movl
  float goals[6];
  arm.MoveWithPoseGoal(goals);
  std::this_thread::sleep_for(std::chrono::seconds(1));
  
   //reset
  arm.ResetArm();
  
  /**************************/
  
  rclcpp::shutdown();
  return 0;
}
