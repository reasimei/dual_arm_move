# dual_arm_demo

![dual arm](https://github.com/bi3ri/dual_arm_demo/blob/main/dual_arm_demo.gif?raw=true)

Small demo project planning and executing random poses for two UR robots simultaneously. 

Tested successfully under noetic.

## Installation
```bash
mkdir -p ~/dual_arm2_ws/src
cd ~/dual_arm2_ws/src
git clone https://github.com/bi3ri/dual_arm_demo.git
git submodule update --init --recursive
catkin build && source ~/dual_arm2_ws/devel/setup.bash

#run in two shells
roslaunch dual_arm_demo app.launch  #启动gazebo和rviz
rosrun dual_arm_demo moveit_demo

#搬运物体
rosrun dual_arm_demo dual_arm_transport_demo #运行搬运物体demo

```

环境：ubuntu20.04 ros1-noetic moveit
rviz：
将pick and place分为5个动作，位置控制通过planDualArmToPoses函数实现，附着物体时改变Collision矩阵和允许触碰（末端link和object）
gazebo：
需要加入力控，尚未完成

