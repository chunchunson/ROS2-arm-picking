#!/usr/bin/env python3
"""Publish stations into an already-running OpenArm MoveIt demo."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    stations_file = LaunchConfiguration("stations_file")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "stations_file",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("openarm_pick_place"), "config", "stations.yaml"]
                ),
            ),
            Node(
                package="openarm_pick_place",
                executable="scene_publisher",
                name="openarm_scene_publisher",
                output="screen",
                parameters=[{"stations_file": stations_file, "publish_period_sec": 2.0}],
            ),
        ]
    )
