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

导入新的机器人模型
1.将urdf文件解压到universal_robot文件夹下
2.执行catkin build && source ~/dual_arm2_ws/devel/setup.bash，将包纳入工作空间
3.在MoveIt Setup Assistant中导入新机器人模型，生成新的config，launch文件保存在my_arm_moveit中
4.添加虚拟 world_link 在 seag2.urdf.xacro 或 .urdf 文件中：
```bash
<link name="world"/>

<joint name="world_to_base" type="fixed">
    <parent link="world"/>
    <child link="base_link"/>
    <origin xyz="0 0 1" rpy="0 0 0"/>
</joint>
```
5.srdf
```bash     
    <group name="rocket_and_groot">
        <group name="right_rocket"/>
        <group name="left_groot"/>
    </group>
```
6.urdf hardware_interface/EffortJointInterface替换成hardware_interface/PositionJointInterface（不会抖了）


问题：关节容差设置无效？constraints-goal
[WARN] [1756381863.338562627, 261.101000000]: Controller '/left_groot_controller' failed with error GOAL_TOLERANCE_VIOLATED: L_shoulder_pitch_Joint goal error -0.000163
[WARN] [1756381863.338610141, 261.101000000]: Controller handle /left_groot_controller reports status ABORTED
解决：修改ros_controllers.yaml文件
stopped_velocity_tolerance: 0 # 速度小于这个值认为停止，之前为0.02，还没到达目标就停止了

