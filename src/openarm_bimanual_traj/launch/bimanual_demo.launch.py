#!/usr/bin/env python3
"""
One-command simulation launch for OpenArm v2.0 Bimanual Coordinated Trajectory Planning.

Launches:
  - robot_state_publisher & ros2_control (fake hardware by default)
  - joint_state_broadcaster + left/right arm & gripper trajectory controllers
  - MoveIt move_group (openarm_bimanual_moveit_config)
  - RViz2 with pre-configured Bimanual Live Trails / Planned Paths / Scene MarkerArray displays
  - bimanual_scene_manager (world-frame stations, obstacle, movable objects)
  - trajectory_visualizer (real-time 3D grasp trails + inter-hand link)

Usage:
  ros2 launch openarm_bimanual_traj bimanual_demo.launch.py
  ros2 launch openarm_bimanual_traj bimanual_demo.launch.py launch_rviz:=false
"""

import os
import yaml
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def _generate_robot_description(use_fake_hardware: str) -> str:
    desc_share = get_package_share_directory("openarm_description")
    xacro_path = os.path.join(
        desc_share, "assets", "robot", "openarm_v2.0", "urdf", "openarm_v20.urdf.xacro"
    )
    return xacro.process_file(
        xacro_path,
        mappings={
            "arm_type": "openarm_v2.0",
            "bimanual": "true",
            "use_fake_hardware": use_fake_hardware,
            "ros2_control": "true",
            "left_can_interface": "can1",
            "right_can_interface": "can0",
            "can_fd": "true",
        },
    ).toprettyxml(indent="  ")


def _build_nodes(context: LaunchContext, use_fake_hardware, launch_rviz, controllers_file):
    use_fake_str = context.perform_substitution(use_fake_hardware)
    launch_rviz_str = context.perform_substitution(launch_rviz).lower()
    controllers_file_str = context.perform_substitution(controllers_file)

    desc_share = get_package_share_directory("openarm_description")
    moveit_share = get_package_share_directory("openarm_bimanual_moveit_config")
    pkg_share = get_package_share_directory("openarm_bimanual_traj")

    xacro_path = os.path.join(
        desc_share, "assets", "robot", "openarm_v2.0", "urdf", "openarm_v20.urdf.xacro"
    )
    robot_description = _generate_robot_description(use_fake_str)
    robot_description_param = {"robot_description": robot_description}

    moveit_config = (
        MoveItConfigsBuilder("openarm", package_name="openarm_bimanual_moveit_config")
        .robot_description(
            file_path=xacro_path,
            mappings={
                "arm_type": "openarm_v2.0",
                "bimanual": "true",
                "use_fake_hardware": use_fake_str,
                "ros2_control": "true",
                "left_can_interface": "can1",
                "right_can_interface": "can0",
                "can_fd": "true",
            },
        )
        .robot_description_semantic(file_path="config/openarm_v2.0/openarm_bimanual.srdf")
        .robot_description_kinematics(file_path="config/openarm_v2.0/kinematics.yaml")
        .joint_limits(file_path="config/openarm_v2.0/joint_limits.yaml")
        .trajectory_execution(file_path="config/openarm_v2.0/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )

    moveit_params = moveit_config.to_dict()
    pilz_path = os.path.join(moveit_share, "config", "openarm_v2.0", "pilz_cartesian_limits.yaml")
    if os.path.exists(pilz_path):
        with open(pilz_path, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
            if cfg and "cartesian_limits" in cfg:
                moveit_params.setdefault("robot_description_planning", {}).update(cfg)

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[robot_description_param],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            output="both",
            parameters=[robot_description_param, controllers_file_str],
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[moveit_params],
        ),
    ]

    if launch_rviz_str in ("true", "1", "yes"):
        rviz_cfg = os.path.join(pkg_share, "rviz", "bimanual_traj.rviz")
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="log",
                arguments=["-d", rviz_cfg],
                parameters=[moveit_params],
            )
        )

    return nodes


def generate_launch_description():
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    launch_rviz = LaunchConfiguration("launch_rviz")

    controllers_file = PathJoinSubstitution(
        [
            FindPackageShare("openarm_bringup"),
            "config",
            "controllers",
            "openarm_bimanual_moveit_controllers.yaml",
        ]
    )
    scene_file = PathJoinSubstitution(
        [FindPackageShare("openarm_bimanual_traj"), "config", "bimanual_scene.yaml"]
    )

    arm_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "left_joint_trajectory_controller",
            "right_joint_trajectory_controller",
            "-c",
            "/controller_manager",
        ],
    )
    gripper_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "left_gripper_controller",
            "right_gripper_controller",
            "-c",
            "/controller_manager",
        ],
    )
    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    scene_node = Node(
        package="openarm_bimanual_traj",
        executable="bimanual_scene_manager",
        name="bimanual_scene_manager",
        output="screen",
        parameters=[{"scene_file": scene_file, "publish_period_sec": 3.0}],
    )
    viz_node = Node(
        package="openarm_bimanual_traj",
        executable="trajectory_visualizer",
        name="bimanual_trajectory_visualizer",
        output="screen",
        parameters=[{"world_frame": "world", "max_trail_points": 600, "publish_rate_hz": 20.0}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_fake_hardware", default_value="true"),
            DeclareLaunchArgument("launch_rviz", default_value="true"),
            OpaqueFunction(
                function=_build_nodes,
                args=[use_fake_hardware, launch_rviz, controllers_file],
            ),
            TimerAction(period=1.0, actions=[arm_spawner, gripper_spawner]),
            TimerAction(period=2.0, actions=[jsb_spawner]),
            TimerAction(period=3.5, actions=[scene_node, viz_node]),
        ]
    )
