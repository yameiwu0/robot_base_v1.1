

# <span style="color:#FCDB72;">使用说明</span>
* 使用如下命令进行环境安装及配置
```
mkdir -p {Your_WorkSpace}/ && cd {Your_WorkSpace}/
git clone --recurse-submodules http://gitlab.raytrontek.com/09798/robot_base_v1.1.git
cd robot_base_v1.1/autoinstall_script/
chmod +x install.sh
./install.sh
```
# <span style="color:#FCDB72;">编译功能包</span>
```
cd {Your_WorkSpace}/
colcon build
source install/setup.bash
```
# <span style="color:#FCDB72;">机械臂运行</span>
* 使用如下命令进行机械臂仿真（ARM架构主控不支持gazebo仿真，请使用x86架构主控）
```
ros2 launch robot_bringup arm620_gazebo.launch.py   # TG63-620机械臂
ros2 launch robot_bringup arm380_gazebo.launch.py   # TG62-380机械臂
```
* 真机控制方式一
```
ros2 launch robot_bringup arm620_real.launch.py     # TG63-620机械臂
ros2 launch robot_bringup arm380_real.launch.py     # TG62-380机械臂
```
* 真机控制方式二
```
cd {Your_WorkSpace}/autoinstall_script/
./start_working.sh
```
然后根据提示选择即可
