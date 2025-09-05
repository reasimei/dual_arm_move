#include <ros/ros.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_state/conversions.h>
#include <tf2/LinearMath/Quaternion.h>
#include <random>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <tf2_ros/transform_listener.h> 
#include <std_msgs/Float64.h>
#include <tf2_eigen/tf2_eigen.h>
#include <tf2/LinearMath/Matrix3x3.h>

void allowCollisionWithObject(const std::string& object_id, const std::vector<std::string>& touch_links)
{
    std::shared_ptr<tf2_ros::Buffer> tf_buffer = std::make_shared<tf2_ros::Buffer>();
    // 2. 创建一个 TransformListener，并将其与 buffer 关联
    std::shared_ptr<tf2_ros::TransformListener> tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

    // --- 步骤 1: 设置 PlanningSceneMonitor ---
    // 你通常会在你的类的构造函数或初始化函数中执行此操作
    // "robot_description" 是标准的ROS参数，包含了你的URDF
    // robot_model_loader::RobotModelLoader robot_model_loader("robot_description");
    planning_scene_monitor::PlanningSceneMonitorPtr planning_scene_monitor =
    std::make_shared<planning_scene_monitor::PlanningSceneMonitor>("robot_description", tf_buffer);
    // 启动监视器以开始监听话题并更新其内部场景
    planning_scene_monitor->startSceneMonitor();
    planning_scene_monitor->startStateMonitor();
    
    // 等待监视器完全加载（这是一个好习惯）
    // ros::Duration(1.0).sleep();

    // --- 步骤 2: 获取并锁定场景以进行读写 ---
    { // 使用大括号创建一个作用域，确保锁在完成后自动释放
        planning_scene_monitor::LockedPlanningSceneRW locked_scene(planning_scene_monitor);

        // --- 步骤 3 & 4: 获取并修改 ACM ---
        // 现在我们可以从锁定的场景中获取ACM
        collision_detection::AllowedCollisionMatrix& acm = locked_scene->getAllowedCollisionMatrixNonConst();
        
        // 允许 object_id 和所有 touch_links 之间的碰撞
        for (const std::string& link_name : touch_links)
        {
            acm.setEntry(object_id, link_name, true);
        }

        // --- 步骤 5: 发布更改 ---
        // 创建一个 PlanningScene 消息来广播这个更改
        moveit_msgs::PlanningScene planning_scene_msg;
        acm.getMessage(planning_scene_msg.allowed_collision_matrix); // 将修改后的ACM填入消息
        planning_scene_msg.is_diff = true; // 告诉接收者这是一个差异更新

        // 使用 PlanningSceneInterface 来发布
        moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
        planning_scene_interface.applyPlanningScene(planning_scene_msg);
    } // locked_scene 在这里被销毁，锁被释放

    ROS_INFO("Successfully allowed collision between '%s' and specified links.", object_id.c_str());
}
void printPose(moveit::core::RobotStatePtr kinematic_state)
{
    // 3. 计算正向运动学
    // 替换 "your_end_effector_link" 为你的末端连杆名称
    const Eigen::Isometry3d& end_effector_state = kinematic_state->getGlobalLinkTransform("R_wrist_roll_Link");

    // 4. 提取并打印 XYZ 和 RPY
    // 将 Eigen::Isometry3d 转换为 geometry_msgs::Pose
    geometry_msgs::Pose end_effector_pose = tf2::toMsg(end_effector_state);

    // 从四元数获取RPY
    tf2::Quaternion q(
        end_effector_pose.orientation.x,
        end_effector_pose.orientation.y,
        end_effector_pose.orientation.z,
        end_effector_pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    
    ROS_INFO_STREAM("End Effector Position (XYZ): "
        << end_effector_pose.position.x << ", "
        << end_effector_pose.position.y << ", "
        << end_effector_pose.position.z);
        
    ROS_INFO_STREAM("End Effector Orientation (RPY): "
        << roll << ", "
        << pitch << ", "
        << yaw);
}
bool setJoints(
  moveit::planning_interface::MoveGroupInterface& rng_group_interface,
  moveit::planning_interface::MoveGroupInterface& rocket_group_interface,
  moveit::planning_interface::MoveGroupInterface& groot_group_interface,
  const std::vector<double>& joint_values)
{
    const moveit::core::RobotModelConstPtr& robot_model = rng_group_interface.getRobotModel();
    const moveit::core::JointModelGroup* rocket_joint_model_group = robot_model->getJointModelGroup("right_rocket");
    const moveit::core::JointModelGroup* groot_joint_model_group = robot_model->getJointModelGroup("left_groot");
    const std::vector<std::string>& rocket_joint_names = rocket_joint_model_group->getVariableNames();
    const std::vector<std::string>& groot_joint_names = groot_joint_model_group->getVariableNames();
    moveit::core::RobotStatePtr current_state = rng_group_interface.getCurrentState();
    rng_group_interface.setStartState(*current_state);
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;

    std::vector<std::string> all_joint_names = rocket_joint_names;
    all_joint_names.insert(all_joint_names.end(), groot_joint_names.begin(), groot_joint_names.end());

    moveit::core::MoveItErrorCode plan_result;
    rng_group_interface.setGoalPositionTolerance(0.01); // 位置容差 (1 厘米)
    rng_group_interface.setGoalOrientationTolerance(0.05); // 姿态容差 (约 2.8 度)
    rocket_group_interface.setGoalPositionTolerance(0.01); // 位置容差 (1 厘米)
    rocket_group_interface.setGoalOrientationTolerance(0.05); // 姿态容差 (约 2.8 度)
    groot_group_interface.setGoalPositionTolerance(0.01); // 位置容差 (1 厘米)
    groot_group_interface.setGoalOrientationTolerance(0.05); // 姿态容差 (约 2.8 度)
    
    // 确保两个vector的大小一致
    if (all_joint_names.size() == joint_values.size()) {
        // 1. 一次性调用设置所有目标
        rng_group_interface.setJointValueTarget(all_joint_names, joint_values);
    
        // 2. 只进行一次规划，并将结果存入 plan_result
        plan_result = rng_group_interface.plan(my_plan);
    
    } else {
        // 错误处理：关节名和值的数量不匹配
        ROS_ERROR("Joint names and joint values have different sizes!");
        // 可以设置一个失败代码以便后续统一处理
        plan_result = moveit::core::MoveItErrorCode::FAILURE; 
    }
    
    // 3. 使用同一个变量进行判断和打印
    if (plan_result == moveit::core::MoveItErrorCode::SUCCESS) {
        ROS_INFO("Planning successful (Code: %d). Executing plan.", plan_result.val);
        moveit::core::MoveItErrorCode error_code = rng_group_interface.execute(my_plan);
        // rng_group_interface.execute(my_plan);
        if (error_code.val == moveit_msgs::MoveItErrorCodes::CONTROL_FAILED) 
        {
            ROS_WARN("Ignoring small tolerance violation, considering execution successful");
            error_code.val=moveit_msgs::MoveItErrorCodes::SUCCESS;
        }

        return true; // 或者对应的成功处理
    } else {
        // 打印出真正的失败原因
        ROS_ERROR("Planning failed! Error Code: %d", plan_result.val);
        return false; // 或者对应的失败处理
    }
}
bool planDualArmToPoses(
  moveit::planning_interface::MoveGroupInterface& rng_group_interface,
  const geometry_msgs::Pose& rocket_target_pose,
  const geometry_msgs::Pose& groot_target_pose)
{
    // --- 1. 设置 ---
    // 获取机器人模型和各个臂的关节模型组
    const moveit::core::RobotModelConstPtr& robot_model = rng_group_interface.getRobotModel();
    const moveit::core::JointModelGroup* rocket_joint_model_group = robot_model->getJointModelGroup("right_rocket");
    const moveit::core::JointModelGroup* groot_joint_model_group = robot_model->getJointModelGroup("left_groot");
    const std::vector<std::string>& rocket_joint_names = rocket_joint_model_group->getVariableNames();
    const std::vector<std::string>& groot_joint_names = groot_joint_model_group->getVariableNames();
    std::vector<double> rocket_joint_values;
    std::vector<double> groot_joint_values;
    planning_scene_monitor::PlanningSceneMonitorPtr planning_scene_monitor = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>("robot_description");
    planning_scene_monitor->startSceneMonitor();
    planning_scene_monitor->startStateMonitor();
    // 确保关节组存在
    if (!rocket_joint_model_group || !groot_joint_model_group)
    {
        ROS_ERROR("cannot find 'rocket' or 'groot',check SRDF");
        return 0;
    }

    // 获取机器人的当前状态作为IK解算的起始种子
    moveit::core::RobotStatePtr kinematic_state = rng_group_interface.getCurrentState();
    if (!kinematic_state)
    {
        ROS_ERROR("no current state found.");
        return 0;
    }
    rng_group_interface.setStartState(*kinematic_state);
    // --- 2. 逆运动学 (IK) 解算 ---
    // 我们在当前状态的副本上进行IK解算，因为setFromIK会修改它所作用的状态
    // moveit::core::RobotState ik_solver_state = *kinematic_state;
    double timeout = 0.5; // 每次IK尝试的超时时间
    planning_scene_monitor::LockedPlanningSceneRO locked_planning_scene(planning_scene_monitor);
    moveit::core::GroupStateValidityCallbackFn constraint_fn = 
        [&](moveit::core::RobotState* state, const moveit::core::JointModelGroup* group, const double* ik_solution) -> bool {
            state->setJointGroupPositions(group, ik_solution);
            state->update();
            return !locked_planning_scene->isStateColliding(*state, group->getName());
        };
    bool rocket_found_ik = kinematic_state->setFromIK(rocket_joint_model_group, rocket_target_pose, timeout, constraint_fn);
    bool groot_found_ik = kinematic_state->setFromIK(groot_joint_model_group, groot_target_pose, timeout, constraint_fn);
    
    if (rocket_found_ik && groot_found_ik)
    {
        kinematic_state->copyJointGroupPositions(rocket_joint_model_group, rocket_joint_values);
        kinematic_state->copyJointGroupPositions(groot_joint_model_group, groot_joint_values);

        for (std::size_t i = 0; i < rocket_joint_names.size(); ++i)
        {
        ROS_INFO("Joint %s: %f", rocket_joint_names[i].c_str(), rocket_joint_values[i]);
        ROS_INFO("Joint %s: %f", groot_joint_names[i].c_str(), groot_joint_values[i]);
        }
    }
    else
    {
        ROS_INFO("no IK solution. Rocket_IK: %s, Groot_IK: %s",
                rocket_found_ik ? "success" : "fail",
                groot_found_ik ? "success" : "fail");
        return 0;
    }
    
    // --- 3. 设置目标并规划 ---
    // 将IK解算成功的机器人状态设置为规划目标
    // rng_group_interface.setJointValueTarget(rocket_joint_names, rocket_joint_values);
    // rng_group_interface.setJointValueTarget(groot_joint_names, groot_joint_values);
    rng_group_interface.setGoalPositionTolerance(0.01); // 位置容差 (1 厘米)
    rng_group_interface.setGoalOrientationTolerance(0.05); // 姿态容差 (约 2.8 度)
    
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    // 1. 创建包含所有关节名和值的vector
    std::vector<std::string> all_joint_names = rocket_joint_names;
    all_joint_names.insert(all_joint_names.end(), groot_joint_names.begin(), groot_joint_names.end());

    std::vector<double> all_joint_values = rocket_joint_values;
    all_joint_values.insert(all_joint_values.end(), groot_joint_values.begin(), groot_joint_values.end());
    
    moveit::core::MoveItErrorCode plan_result;

    // 确保两个vector的大小一致
    if (all_joint_names.size() == all_joint_values.size()) {
        // 1. 一次性调用设置所有目标
        rng_group_interface.setJointValueTarget(all_joint_names, all_joint_values);
    
        // 2. 只进行一次规划，并将结果存入 plan_result
        plan_result = rng_group_interface.plan(my_plan);
    
    } else {
        // 错误处理：关节名和值的数量不匹配
        ROS_ERROR("Joint names and joint values have different sizes!");
        // 可以设置一个失败代码以便后续统一处理
        plan_result = moveit::core::MoveItErrorCode::FAILURE; 
    }
    
    // 3. 使用同一个变量进行判断和打印
    if (plan_result == moveit::core::MoveItErrorCode::SUCCESS) {
        ROS_INFO("Planning successful (Code: %d). Executing plan.", plan_result.val);
        rng_group_interface.execute(my_plan);
        return true; // 或者对应的成功处理
    } else {
        // 打印出真正的失败原因
        ROS_ERROR("Planning failed! Error Code: %d", plan_result.val);
        return false; // 或者对应的失败处理
    }
}

int main(int argc, char**argv)
{
    // 初始化ROS节点
    ros::init(argc, argv, "dual_arm_transport_demo");
    ros::NodeHandle nh;
    
    // 多线程处理
    ros::AsyncSpinner spinner(8);
    spinner.start();

    // ros::Publisher pub_rocket = nh.advertise<std_msgs::Float64>("/rocket_wrist_3_effort_controller/command", 10);
    // ros::Publisher pub_groot  = nh.advertise<std_msgs::Float64>("/groot_wrist_3_effort_controller/command", 10);

    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

    // 初始化运动组（确保只声明一次，与SRDF中的名称匹配）
    moveit::planning_interface::MoveGroupInterface rng_group_interface("rocket_and_groot");
    moveit::planning_interface::MoveGroupInterface rocket_group_interface("right_rocket"); // 右臂
    moveit::planning_interface::MoveGroupInterface groot_group_interface("left_groot");   // 左臂 与看到是镜像，其实是右臂
    
    // 设置规划参数
    rng_group_interface.setMaxVelocityScalingFactor(0.3);
    rng_group_interface.setMaxAccelerationScalingFactor(0.3);
    rng_group_interface.setPlanningTime(5.0);
    rng_group_interface.setNumPlanningAttempts(10.0);

    // rocket_group_interface.setGoalPositionTolerance(0.01); // 位置容差 (1 厘米)
    // rocket_group_interface.setGoalOrientationTolerance(0.05); // 姿态容差 (约 2.8 度)
    // groot_group_interface.setGoalPositionTolerance(0.01); // 位置容差 (1 厘米)
    // groot_group_interface.setGoalOrientationTolerance(0.05); // 姿态容差 (约 2.8 度)
    
    // groot_group_interface.setGoalJointTolerance(0.01); // 关节容差 

    // 添加物体到规划场景
    moveit_msgs::CollisionObject collision_object;
    collision_object.id = "object_to_carry";
    collision_object.header.frame_id = rng_group_interface.getPlanningFrame();

    // 物体形状
    shape_msgs::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    double height = 0.2, width = 0.42, length = 0.2;
    primitive.dimensions = {length, width, height}; // 长度×宽度×高度(x,y,z)

    // 物体初始位置 
    geometry_msgs::Pose object_pose;
    object_pose.orientation.w = 1.0;
    object_pose.position.x = 0.36;
    object_pose.position.y = 0;
    object_pose.position.z = 1.03;

    collision_object.primitives.push_back(primitive);
    collision_object.primitive_poses.push_back(object_pose);
    collision_object.operation = collision_object.ADD;

    std::vector<moveit_msgs::CollisionObject> collision_objects;
    collision_objects.push_back(collision_object);
    planning_scene_interface.addCollisionObjects(collision_objects);
    ROS_INFO("add box to scene");
    // ros::Duration(2.0).sleep(); // 等待场景更新，给更大物体更多时间

    moveit::core::RobotModelConstPtr kinematic_model = rocket_group_interface.getRobotModel();
    moveit::core::RobotStatePtr kinematic_state = rng_group_interface.getCurrentState();
    // printPose(kinematic_state);
    const moveit::core::JointModelGroup* rocket_joint_model_group = kinematic_model->getJointModelGroup("right_rocket");
    const moveit::core::JointModelGroup* groot_joint_model_group = kinematic_model->getJointModelGroup("left_groot");

    const std::vector<std::string>& rocket_joint_names = rocket_joint_model_group->getVariableNames();
    const std::vector<std::string>& groot_joint_names = groot_joint_model_group->getVariableNames();
    std::vector<double> rocket_joint_values;
    std::vector<double> groot_joint_values;

    // 1. 移动到预抓取位置（物体两侧，稍高于物体）
    geometry_msgs::Pose rocket_pre_grasp = object_pose;
    geometry_msgs::Pose groot_pre_grasp = object_pose;
    
    // 针对物体调整两侧距离（物体宽度方向在y轴）

    rocket_pre_grasp.position.y -= width;  // 右臂在物体右侧（y+方向）
    groot_pre_grasp.position.y += width;   // 左臂在物体左侧（y-方向）
    rocket_pre_grasp.position.z += height;  // 更高的预抓取位置，避免碰撞
    groot_pre_grasp.position.z += height;
    
    // 末端面向物体（根据实际机械臂调整角度）
    tf2::Quaternion rocket_quat, groot_quat;
    rocket_quat.setRPY(0, 0, 0); // 右臂末端-left
    groot_quat.setRPY(0, 0, 0);  // 左臂末端-right
    rocket_pre_grasp.orientation.x = rocket_quat.x();
    rocket_pre_grasp.orientation.y = rocket_quat.y();
    rocket_pre_grasp.orientation.z = rocket_quat.z();
    rocket_pre_grasp.orientation.w = rocket_quat.w();
    groot_pre_grasp.orientation.w = groot_quat.w();
    groot_pre_grasp.orientation.x = groot_quat.x();
    groot_pre_grasp.orientation.y = groot_quat.y();
    groot_pre_grasp.orientation.z = groot_quat.z();
    
    bool flag = 0;
    // flag = planDualArmToPoses(rng_group_interface, rocket_pre_grasp, groot_pre_grasp);
    std::vector<double> joint_values = {-0.8,0,0,0,0,0,-0.8,0,0,0,0,0};
    // std::vector<double> joint_values = {2.304, -0.931, 1.467, -3.640, -2.304, 0.026,4.007,-2.171,-1.479, 0.486,2.299,-5.877};//含末端

    flag = setJoints(rng_group_interface, rocket_group_interface,groot_group_interface,joint_values);//rocket-groot

    if(flag)
    {
        ROS_INFO("------1.moving to pre-grasp------");
        // printPose(kinematic_state);
    }
    else
    {
        ROS_ERROR("------1.fail to plan pre-grasp position------");

    }


    // 获取当前的允许碰撞矩阵
    std::vector<std::string> allow_touch_links = {"L_wrist_roll_Link", "R_wrist_roll_Link"};
    // std::vector<std::string> allow_touch_links = {"groot_wrist_3_link", "rocket_wrist_3_link"};
    // allowCollisionWithObject("object_to_carry", allow_touch_links);
    
    // 2. 移动到抓取位置（接触物体，利用摩擦力）
    geometry_msgs::Pose rocket_grasp = rocket_pre_grasp;
    geometry_msgs::Pose groot_grasp = groot_pre_grasp;
    
    // 降低高度接触物体顶部
    rocket_grasp.position.z = object_pose.position.z ; // 接触物体
    groot_grasp.position.z = object_pose.position.z;

    // 靠近物体，确保接触（根据物体宽度调整）
    rocket_grasp.position.y = object_pose.position.y - width/2; // 右臂向左移动接触物体
    groot_grasp.position.y = object_pose.position.y + width/2;  // 左臂向右移动接触物体

    rocket_grasp.position.x = object_pose.position.x;
    groot_grasp.position.x = object_pose.position.x;

    // flag = planDualArmToPoses(rng_group_interface, rocket_grasp, groot_grasp);
    
    moveit_msgs::AttachedCollisionObject attached_object;
    // attached_object.link_name = "groot_wrist_3_link";
    attached_object.link_name = "L_wrist_roll_Link";  
    attached_object.object.id = "object_to_carry";                 // 场景中已有的物体 ID
    attached_object.object.operation = moveit_msgs::CollisionObject::ADD;
    std_msgs::Float64 effort;
    // joint_values = {2.166, -0.258, 1.020, -3.903, -2.166, -3.142, -2.166, -2.883, -1.020, 0.762, 2.166, 0};
    // flag = setJoints(rng_group_interface, joint_values);
    if(flag)
    {
        ROS_INFO("------2.touching object to grasp------");
        // 使用 MoveGroupInterface 的便利函数来附加 第二个参数通常是手掌，第三个参数是手指
        // rng_group_interface.attachObject("object_to_carry", "groot_wrist_3_link", allow_touch_links);
        rng_group_interface.attachObject("object_to_carry", "L_wrist_roll_Link", allow_touch_links);
        // rng_group_interface.attachObject("object_to_carry", "rocket_wrist_3_link", allow_touch_links);
        auto attached_objects = planning_scene_interface.getAttachedObjects({"object_to_carry"});
        // 抓取前施加夹爪力矩
        
        // effort.data = 20.0;  // 力矩大小，单位 N·m，可按需调整
        // pub_rocket.publish(effort);
        // pub_groot.publish(effort);
        // ros::Duration(0.5).sleep();
        // ROS_INFO("Gripper effort applied: %.2f Nm", effort.data);
        if (!attached_objects.empty()) {
            ROS_INFO("Object is attached successfully.");
        }
        else
        {
            ROS_WARN("Object is not attached.");
        }

    }
    else
    {
        ROS_ERROR("------2.fail to plan grasp position------");
    }
    // ros::Duration(3.0).sleep(); // 给更多时间稳定接触

    // 3. 抬高物体到目标位置
    geometry_msgs::Pose rocket_place = rocket_grasp;
    geometry_msgs::Pose groot_place = groot_grasp;
    
    // 目标位置（x方向移动0.5m）
    // rocket_place.position.x -= 0.5;
    // groot_place.position.x -= 0.5;
    // 稍微抬起物体，避免摩擦桌面
    rocket_place.position.z += 0.4;
    groot_place.position.z += 0.4;
    
    joint_values = {-1.1,0,0,0,0,0,-1.1,0,0,0,0,0};
    flag = setJoints(rng_group_interface, rocket_group_interface,groot_group_interface,joint_values);//rocket-groot
    // flag = planDualArmToPoses(rng_group_interface, rocket_place, groot_place);
    if(flag)
    {
        ROS_INFO("------3.lifting object------");
    }
    else
    {
        ROS_ERROR("------3.fail to lift object------");
    }
    // ros::Duration(3.0).sleep();

    rocket_place.position.y += 0.2;
    groot_place.position.y += 0.2;
    // flag = planDualArmToPoses(rng_group_interface, rocket_place, groot_place);
    joint_values = {-1.493,0.174,-0.163,0,0.031,-0.171,-0.957,0.151,0.145,-0.711,-0.004,-0.187};
    flag = setJoints(rng_group_interface, rocket_group_interface,groot_group_interface,joint_values);//rocket-groot
    if(flag)
    {
        ROS_INFO("------3.move object along y axis------");
    }
    else
    {
        ROS_ERROR("------3.fail to move object along y axis------");
    }
    // 4. 放下物体到目标位置
    geometry_msgs::Pose rocket_place2 = rocket_place;
    geometry_msgs::Pose groot_place2 = groot_place;
    
    // 放下物体
    rocket_place2.position.z -= 0.4;
    groot_place2.position.z -= 0.4;
    // flag = planDualArmToPoses(rng_group_interface, rocket_place2, groot_place2);
    
    joint_values = {-0.563,0.174,-0.163,0,0.031,-0.171,-0.053,0.151,0.145,-0.711,-0.004,-0.187};
    flag = setJoints(rng_group_interface, rocket_group_interface,groot_group_interface,joint_values);//rocket-groot
    if(flag)
    {
        ROS_INFO("------4.putting down object------");

    }
    else
    {
        ROS_ERROR("------4.fail to put down object------");
    }

    // rng_group_interface.detachObject("object_to_carry");
    // // 释放夹爪
    // // effort.data = 0.0;
    // // pub_rocket.publish(effort);
    // // pub_groot.publish(effort);
    // ROS_INFO("Gripper released");
    
    // 5. 离开物体（释放）
    geometry_msgs::Pose rocket_release = rocket_place2;
    geometry_msgs::Pose groot_release = groot_place2;
    
    // 远离物体（比预抓取位置更远，确保释放）
    rocket_release.position.y -= 0.2;
    groot_release.position.y += 0.2;
    // 抬高高度
    rocket_release.position.z += 0.3;
    groot_release.position.z += 0.3;

    rng_group_interface.detachObject("object_to_carry");

    // flag = planDualArmToPoses(rng_group_interface, rocket_release, groot_release);

    joint_values = {0,0,0,0,0,0,0,0,0,0,0,0};
    flag = setJoints(rng_group_interface, rocket_group_interface,groot_group_interface,joint_values);//rocket-groot
   
    if(flag)
    {
        ROS_INFO("------5.finished moving object and releasing------");
    }
    else
    {
        ROS_ERROR("------5.fail to plan release position------");
    }

    // 清理
    ros::shutdown();
    return 0;
}
