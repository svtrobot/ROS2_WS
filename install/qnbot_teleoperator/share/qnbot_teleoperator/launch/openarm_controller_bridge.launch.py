#!/usr/bin/env python3
"""
启动 OpenArm 控制桥接节点的 Launch 文件

用法示例：
    ros2 launch qnbot_teleoperator openarm_controller_bridge.launch.py

可选参数：
  - use_sim_time: 是否使用仿真时间 (默认: false)
  - left_joint_command_topic: 左臂 JointState 话题 (默认: /left_arm/joint_command)
  - right_joint_command_topic: 右臂 JointState 话题 (默认: /right_arm/joint_command)
  - left_position_command_topic: 左臂 ForwardCommandController 命令话题 (默认: /left_forward_position_controller/commands)
  - right_position_command_topic: 右臂 ForwardCommandController 命令话题 (默认: /right_forward_position_controller/commands)
  - left_gripper_action_name: 左夹爪 GripperCommand Action 名称 (默认: /left_gripper_controller/gripper_cmd)
  - right_gripper_action_name: 右夹爪 GripperCommand Action 名称 (默认: /right_gripper_controller/gripper_cmd)
  - gripper_max_opening: 夹爪最大开合距离（米）(默认: 0.044)
  - gripper_max_effort: 夹爪最大力（牛）(默认: 10.0)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    # ---------------- Launch 参数声明 ----------------
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="使用仿真时间",
    )

    left_joint_cmd_arg = DeclareLaunchArgument(
        "left_joint_command_topic",
        default_value="/left_arm/joint_command",
        description="左臂 JointState 命令话题",
    )
    right_joint_cmd_arg = DeclareLaunchArgument(
        "right_joint_command_topic",
        default_value="/right_arm/joint_command",
        description="右臂 JointState 命令话题",
    )

    left_pos_cmd_arg = DeclareLaunchArgument(
        "left_position_command_topic",
        default_value="/left_forward_position_controller/commands",
        description="左臂 ForwardCommandController 命令话题",
    )
    right_pos_cmd_arg = DeclareLaunchArgument(
        "right_position_command_topic",
        default_value="/right_forward_position_controller/commands",
        description="右臂 ForwardCommandController 命令话题",
    )

    left_gripper_action_arg = DeclareLaunchArgument(
        "left_gripper_action_name",
        default_value="/left_gripper_controller/gripper_cmd",
        description="左夹爪 GripperCommand Action 名称",
    )
    right_gripper_action_arg = DeclareLaunchArgument(
        "right_gripper_action_name",
        default_value="/right_gripper_controller/gripper_cmd",
        description="右夹爪 GripperCommand Action 名称",
    )

    gripper_max_opening_arg = DeclareLaunchArgument(
        "gripper_max_opening",
        default_value="0.044",
        description="夹爪最大开合距离（米）",
    )
    gripper_max_effort_arg = DeclareLaunchArgument(
        "gripper_max_effort",
        default_value="10.0",
        description="夹爪最大力（牛）",
    )

    # ---------------- LaunchConfiguration 绑定 ----------------
    use_sim_time = LaunchConfiguration("use_sim_time")
    left_joint_command_topic = LaunchConfiguration("left_joint_command_topic")
    right_joint_command_topic = LaunchConfiguration("right_joint_command_topic")
    left_position_command_topic = LaunchConfiguration("left_position_command_topic")
    right_position_command_topic = LaunchConfiguration("right_position_command_topic")
    left_gripper_action_name = LaunchConfiguration("left_gripper_action_name")
    right_gripper_action_name = LaunchConfiguration("right_gripper_action_name")
    gripper_max_opening = LaunchConfiguration("gripper_max_opening")
    gripper_max_effort = LaunchConfiguration("gripper_max_effort")

    # ---------------- 桥接节点 ----------------
    bridge_node = Node(
        package="qnbot_teleoperator",
        executable="openarm_controller_bridge_node",
        name="openarm_controller_bridge_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "left_joint_command_topic": left_joint_command_topic,
                "right_joint_command_topic": right_joint_command_topic,
                "left_position_command_topic": left_position_command_topic,
                "right_position_command_topic": right_position_command_topic,
                "left_gripper_action_name": left_gripper_action_name,
                "right_gripper_action_name": right_gripper_action_name,
                "gripper_max_opening": gripper_max_opening,
                "gripper_max_effort": gripper_max_effort,
            }
        ],
    )

    return LaunchDescription(
        [
            use_sim_time_arg,
            left_joint_cmd_arg,
            right_joint_cmd_arg,
            left_pos_cmd_arg,
            right_pos_cmd_arg,
            left_gripper_action_arg,
            right_gripper_action_arg,
            gripper_max_opening_arg,
            gripper_max_effort_arg,
            bridge_node,
        ]
    )


