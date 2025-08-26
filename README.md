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

https://github.com/reasimei/dual_arm_move
环境：ubuntu20.04 ros1-noetic moveit
(不要在虚拟环境下运行，先conda deactivate)

rviz：
将pick and place分为5个动作，位置控制通过planDualArmToPoses函数实现，附着物体时改变Collision矩阵和允许触碰（末端link和object）
gazebo：
需要加入力控，尚未测试完成
1.robot_controller.yaml中将最后两个关节也设置为力控effort_controllers/JointEffortController
2.设置摩擦系数（物体及机械臂）搜索<mu
3.dual_arm_transport_demo.cpp中添加力控发布ros::Publisher pub_rocket,pub_groot
4.发布力矩pub_rocket.publish(effort)

当前问题：
1.rviz目前是把物体attach到了一个机械臂末端，但另一个机械臂末端没有附着物体，会穿模（现实中物体是实体可能没事）
2.gazebo中是真实物理引擎，力控还没调好，夹不住物体
3.换自己的urdf模型，需要考虑以下方面：
①dual_arm_demo/urdf路径下，单个机械臂模型和两个机械臂总模型，建议保留现在的名字方便替换（左-groot，右-rocket，总体rng_group_interface）
②修改moveit配置dual_arm_moveit/config下的文件，主要是srdf和yaml
建议用[MoveIt Setup Assistant](https://ros-planning.github.io/moveit_tutorials/doc/setup_assistant/setup_assistant_tutorial.html) 重新生成：

```bash
roslaunch moveit_setup_assistant setup_assistant.launch
```



