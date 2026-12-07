#!/usr/bin/env python3
# Copyright 2026 Xu Chunsong
# Apache-2.0
"""
Publish pick/place stations + fixture as MoveIt PlanningScene collision objects
in the shared arm-base frame, and publish static TF frames for each station.

Does not require SolidWorks/Creo at runtime: uses box primitives (and optional
mesh filenames from stations.yaml for documentation / RViz URDF).
"""

from __future__ import annotations

import math
import os
from typing import Dict, List

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.msg import CollisionObject, PlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped


def rpy_to_quat(roll: float, pitch: float, yaw: float) -> Quaternion:
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


def load_stations_yaml(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


class ScenePublisher(Node):
    def __init__(self) -> None:
        super().__init__("openarm_scene_publisher")
        self.declare_parameter("stations_file", "")
        self.declare_parameter("use_primitives", True)
        self.declare_parameter("publish_period_sec", 2.0)

        stations_file = self.get_parameter("stations_file").get_parameter_value().string_value
        if not stations_file:
            share = get_package_share_directory("openarm_pick_place")
            stations_file = os.path.join(share, "config", "stations.yaml")

        self.cfg = load_stations_yaml(stations_file)
        self.base_frame = self.cfg["arm_base_frame"]
        self.use_primitives = (
            self.get_parameter("use_primitives").get_parameter_value().bool_value
        )
        period = self.get_parameter("publish_period_sec").get_parameter_value().double_value

        self.scene_pub = self.create_publisher(PlanningScene, "/planning_scene", 10)
        self.co_pub = self.create_publisher(CollisionObject, "/collision_object", 10)
        self.tf_broadcaster = StaticTransformBroadcaster(self)

        self._publish_static_tfs()
        self._timer = self.create_timer(period, self._publish_scene)
        self.get_logger().info(
            f"Scene publisher ready. Frame={self.base_frame}, config={stations_file}"
        )
        # First publish soon
        self._publish_scene()

    def _publish_static_tfs(self) -> None:
        stamps: List[TransformStamped] = []
        now = self.get_clock().now().to_msg()
        for name, st in self.cfg.get("stations", {}).items():
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.base_frame
            t.child_frame_id = f"station_{name}"
            xyz = st["xyz"]
            rpy = st.get("rpy", [0.0, 0.0, 0.0])
            t.transform.translation.x = float(xyz[0])
            t.transform.translation.y = float(xyz[1])
            t.transform.translation.z = float(xyz[2])
            t.transform.rotation = rpy_to_quat(*[float(v) for v in rpy])
            stamps.append(t)
        # Named grasp frames for A/B from poses
        for key, child in (("pick_a", "pose_pick_a"), ("place_b", "pose_place_b"),
                           ("approach_a", "pose_approach_a"), ("approach_b", "pose_approach_b")):
            pose = self.cfg.get("poses", {}).get(key)
            if not pose or "xyz" not in pose:
                continue
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.base_frame
            t.child_frame_id = child
            xyz = pose["xyz"]
            rpy = pose.get("rpy", [0.0, 0.0, 0.0])
            t.transform.translation.x = float(xyz[0])
            t.transform.translation.y = float(xyz[1])
            t.transform.translation.z = float(xyz[2])
            t.transform.rotation = rpy_to_quat(*[float(v) for v in rpy])
            stamps.append(t)
        if stamps:
            self.tf_broadcaster.sendTransform(stamps)
            self.get_logger().info(f"Published {len(stamps)} static station/pose TFs")

    def _make_collision_object(self, name: str, st: Dict) -> CollisionObject:
        co = CollisionObject()
        co.id = name
        co.header.frame_id = self.base_frame
        co.header.stamp = self.get_clock().now().to_msg()
        co.operation = CollisionObject.ADD

        pose = Pose()
        xyz = st["xyz"]
        rpy = st.get("rpy", [0.0, 0.0, 0.0])
        pose.position.x = float(xyz[0])
        pose.position.y = float(xyz[1])
        pose.position.z = float(xyz[2])
        pose.orientation = rpy_to_quat(*[float(v) for v in rpy])

        size = st.get("size", [0.1, 0.1, 0.1])
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [float(size[0]), float(size[1]), float(size[2])]
        co.primitives.append(prim)
        co.primitive_poses.append(pose)
        return co

    def _publish_scene(self) -> None:
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        for name, st in self.cfg.get("stations", {}).items():
            # Keep sample_block as a movable collision object; stations are fixed.
            co = self._make_collision_object(name, st)
            scene.world.collision_objects.append(co)
            self.co_pub.publish(co)
        self.scene_pub.publish(scene)
        self.get_logger().debug(
            f"Published {len(scene.world.collision_objects)} collision objects"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScenePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
