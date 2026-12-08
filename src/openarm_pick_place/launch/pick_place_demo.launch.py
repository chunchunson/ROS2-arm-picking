#!/usr/bin/env python3
# Copyright 2026 Xu Chunsong
# Apache-2.0
"""
Launch OpenArm MoveIt demo (fake hardware by default) + station scene publisher.

Usage:
  ros2 launch openarm_pick_place pick_place_demo.launch.py
  ros2 launch openarm_pick_place pick_place_demo.launch.py arm_type:=v2.0 use_fake_hardware:=true

Then in another terminal:
  ros2 run openarm_pick_place pick_place_node
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    arm_type = LaunchConfiguration("arm_type")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    right_can_interface = LaunchConfiguration("right_can_interface")
    left_can_interface = LaunchConfiguration("left_can_interface")

    openarm_moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("openarm_bimanual_moveit_config"),
                    "launch",
                    "demo.launch.py",
                ]
            )
        ),
        launch_arguments={
            "arm_type": arm_type,
            "use_fake_hardware": use_fake_hardware,
            "right_can_interface": right_can_interface,
            "left_can_interface": left_can_interface,
        }.items(),
    )

    stations_file = PathJoinSubstitution(
        [FindPackageShare("openarm_pick_place"), "config", "stations.yaml"]
    )

    scene_node = Node(
        package="openarm_pick_place",
        executable="scene_publisher",
        name="openarm_scene_publisher",
        output="screen",
        parameters=[
            {
                "stations_file": stations_file,
                "use_primitives": True,
                "publish_period_sec": 10.0,
            }
        ],
    )

    # Delay scene so move_group / planning scene monitor is up
    delayed_scene = TimerAction(period=4.0, actions=[scene_node])

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "arm_type",
                default_value="v2.0",
                description="OpenArm version: v1.0 or v2.0",
            ),
            DeclareLaunchArgument(
                "use_fake_hardware",
                default_value="true",
                description="true = mock hardware (simulation); false = real CAN arm",
            ),
            DeclareLaunchArgument(
                "right_can_interface",
                default_value="can0",
                description="CAN interface for right arm (real hardware)",
            ),
            DeclareLaunchArgument(
                "left_can_interface",
                default_value="can1",
                description="CAN interface for left arm (real hardware)",
            ),
            openarm_moveit,
            delayed_scene,
        ]
    )
