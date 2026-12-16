#!/usr/bin/env python3
"""
Unified world-frame PlanningScene manager & reusable SceneHelper for OpenArm v2.0 bimanual tasks.

Publishes:
  - MoveIt /planning_scene (diff) & /collision_object for collision checking
  - /bimanual_scene_markers (visualization_msgs/MarkerArray) for colorful RViz rendering
  - Static TF frames for stations and obstacles
"""

from __future__ import annotations

import os
from typing import Dict, List, Optional, Sequence

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, Pose, Quaternion, TransformStamped, Vector3
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


LEFT_TOUCH_LINKS = [
    "openarm_left_ee_base_link",
    "openarm_left_ee_link1",
    "openarm_left_ee_link2",
    "openarm_left_link6",
]

RIGHT_TOUCH_LINKS = [
    "openarm_right_ee_base_link",
    "openarm_right_ee_link1",
    "openarm_right_ee_link2",
    "openarm_right_link6",
]


def rpy_to_quat_msg(rpy: Sequence[float]) -> Quaternion:
    q = Rotation.from_euler("xyz", [float(v) for v in rpy]).as_quat()
    return Quaternion(x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3]))


def make_box_collision_object(
    obj_id: str,
    frame_id: str,
    xyz: Sequence[float],
    rpy: Sequence[float],
    size: Sequence[float],
    stamp=None,
) -> CollisionObject:
    co = CollisionObject()
    co.id = obj_id
    co.header.frame_id = frame_id
    if stamp is not None:
        co.header.stamp = stamp
    co.operation = CollisionObject.ADD

    prim = SolidPrimitive()
    prim.type = SolidPrimitive.BOX
    prim.dimensions = [float(size[0]), float(size[1]), float(size[2])]

    pose = Pose()
    pose.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
    pose.orientation = rpy_to_quat_msg(rpy)

    co.primitives.append(prim)
    co.primitive_poses.append(pose)
    return co


class SceneHelper:
    """Reusable helper for task scripts to add, remove, attach, detach, or hand over objects."""

    def __init__(self, node: Node, world_frame: str = "world") -> None:
        self.node = node
        self.world_frame = world_frame
        self._scene_pub = node.create_publisher(PlanningScene, "/planning_scene", 10)
        self._co_pub = node.create_publisher(CollisionObject, "/collision_object", 10)

    def _publish_scene_diff(self, scene: PlanningScene, repeats: int = 3) -> None:
        scene.is_diff = True
        scene.robot_state.is_diff = True
        for _ in range(repeats):
            self._scene_pub.publish(scene)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def add_box(
        self,
        obj_id: str,
        xyz: Sequence[float],
        size: Sequence[float],
        rpy: Sequence[float] = (0.0, 0.0, 0.0),
        frame_id: Optional[str] = None,
    ) -> None:
        frame = frame_id or self.world_frame
        stamp = self.node.get_clock().now().to_msg()
        co = make_box_collision_object(obj_id, frame, xyz, rpy, size, stamp=stamp)
        scene = PlanningScene()
        scene.world.collision_objects.append(co)
        self._co_pub.publish(co)
        self._publish_scene_diff(scene)

    def remove_object(self, obj_id: str) -> None:
        co = CollisionObject()
        co.id = obj_id
        co.header.frame_id = self.world_frame
        co.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.world.collision_objects.append(co)
        self._co_pub.publish(co)
        self._publish_scene_diff(scene)

    def attach_box(
        self,
        obj_id: str,
        link_name: str,
        xyz_in_link: Sequence[float],
        size: Sequence[float],
        rpy_in_link: Sequence[float] = (0.0, 0.0, 0.0),
        touch_links: Optional[List[str]] = None,
    ) -> None:
        """Attach a box collision object to a robot link and remove its world copy."""
        if touch_links is None:
            if "left" in link_name:
                touch_links = list(LEFT_TOUCH_LINKS)
            elif "right" in link_name:
                touch_links = list(RIGHT_TOUCH_LINKS)
            else:
                touch_links = [link_name]

        stamp = self.node.get_clock().now().to_msg()
        aco = AttachedCollisionObject()
        aco.link_name = link_name
        aco.touch_links = touch_links
        aco.object = make_box_collision_object(
            obj_id, link_name, xyz_in_link, rpy_in_link, size, stamp=stamp
        )

        # Remove world copy simultaneously so MoveIt transfers ownership cleanly
        rem = CollisionObject()
        rem.id = obj_id
        rem.header.frame_id = self.world_frame
        rem.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.world.collision_objects.append(rem)
        scene.robot_state.attached_collision_objects.append(aco)
        self._publish_scene_diff(scene)

    def detach_object(
        self,
        obj_id: str,
        link_name: str,
        place_in_world: Optional[Dict] = None,
    ) -> None:
        """Detach object from robot link, optionally placing it back into the world scene."""
        aco = AttachedCollisionObject()
        aco.link_name = link_name
        aco.object.id = obj_id
        aco.object.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.robot_state.attached_collision_objects.append(aco)

        if place_in_world is not None:
            stamp = self.node.get_clock().now().to_msg()
            co = make_box_collision_object(
                obj_id,
                self.world_frame,
                place_in_world["xyz"],
                place_in_world.get("rpy", (0.0, 0.0, 0.0)),
                place_in_world["size"],
                stamp=stamp,
            )
            scene.world.collision_objects.append(co)

        self._publish_scene_diff(scene)

    def transfer_object(
        self,
        obj_id: str,
        from_link: str,
        to_link: str,
        xyz_in_to_link: Sequence[float],
        size: Sequence[float],
        rpy_in_to_link: Sequence[float] = (0.0, 0.0, 0.0),
        both_hands_touch: bool = True,
    ) -> None:
        """Transfer an attached object from one hand to the other during bimanual handover."""
        self.detach_object(obj_id, from_link)
        touch = (
            list(LEFT_TOUCH_LINKS) + list(RIGHT_TOUCH_LINKS)
            if both_hands_touch
            else (LEFT_TOUCH_LINKS if "left" in to_link else RIGHT_TOUCH_LINKS)
        )
        self.attach_box(
            obj_id=obj_id,
            link_name=to_link,
            xyz_in_link=xyz_in_to_link,
            size=size,
            rpy_in_link=rpy_in_to_link,
            touch_links=touch,
        )


class BimanualSceneManager(Node):
    """Node that continuously publishes static world-frame scene objects and colored RViz markers."""

    def __init__(self) -> None:
        super().__init__("bimanual_scene_manager")
        self.declare_parameter("scene_file", "")
        self.declare_parameter("publish_period_sec", 3.0)

        scene_file = self.get_parameter("scene_file").get_parameter_value().string_value
        if not scene_file:
            share = get_package_share_directory("openarm_bimanual_traj")
            scene_file = os.path.join(share, "config", "bimanual_scene.yaml")

        with open(scene_file, "r", encoding="utf-8") as f:
            self.cfg = yaml.safe_load(f)

        self.world_frame = str(self.cfg.get("world_frame", "world"))
        period = self.get_parameter("publish_period_sec").get_parameter_value().double_value

        self._scene_pub = self.create_publisher(PlanningScene, "/planning_scene", 10)
        self._co_pub = self.create_publisher(CollisionObject, "/collision_object", 10)
        self._marker_pub = self.create_publisher(MarkerArray, "/bimanual_scene_markers", 10)
        self._tf_broadcaster = StaticTransformBroadcaster(self)

        self._movable_publish_count = 0
        self._publish_static_tfs()
        self._publish_all()
        self._timer = self.create_timer(period, self._publish_all)

        self.get_logger().info(
            f"BimanualSceneManager ready (frame={self.world_frame}, config={scene_file})."
        )

    def _publish_static_tfs(self) -> None:
        now = self.get_clock().now().to_msg()
        transforms: List[TransformStamped] = []
        for name, spec in self.cfg.get("static_objects", {}).items():
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.world_frame
            t.child_frame_id = f"scene_{name}"
            xyz = spec["xyz"]
            rpy = spec.get("rpy", [0.0, 0.0, 0.0])
            t.transform.translation.x = float(xyz[0])
            t.transform.translation.y = float(xyz[1])
            t.transform.translation.z = float(xyz[2])
            t.transform.rotation = rpy_to_quat_msg(rpy)
            transforms.append(t)
        if transforms:
            self._tf_broadcaster.sendTransform(transforms)

    def _make_marker(self, idx: int, name: str, spec: Dict, stamp) -> Marker:
        m = Marker()
        m.header.frame_id = self.world_frame
        m.header.stamp = stamp
        m.ns = "bimanual_scene"
        m.id = idx
        m.type = Marker.CUBE
        m.action = Marker.ADD
        xyz = spec["xyz"]
        rpy = spec.get("rpy", [0.0, 0.0, 0.0])
        size = spec["size"]
        rgba = spec.get("rgba", [0.5, 0.5, 0.5, 0.9])
        m.pose.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
        m.pose.orientation = rpy_to_quat_msg(rpy)
        m.scale = Vector3(x=float(size[0]), y=float(size[1]), z=float(size[2]))
        m.color = ColorRGBA(
            r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3])
        )
        return m

    def _publish_all(self) -> None:
        stamp = self.get_clock().now().to_msg()
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        markers = MarkerArray()

        idx = 0
        for name, spec in self.cfg.get("static_objects", {}).items():
            co = make_box_collision_object(
                name, self.world_frame, spec["xyz"], spec.get("rpy", [0, 0, 0]), spec["size"], stamp
            )
            scene.world.collision_objects.append(co)
            self._co_pub.publish(co)
            markers.markers.append(self._make_marker(idx, name, spec, stamp))
            idx += 1

        # Publish initial movable objects only the first few cycles so task scripts can freely move/attach them later
        if self._movable_publish_count < 3:
            for name, spec in self.cfg.get("movable_objects", {}).items():
                if not spec.get("publish_on_startup", False):
                    continue
                co = make_box_collision_object(
                    name,
                    self.world_frame,
                    spec["xyz"],
                    spec.get("rpy", [0, 0, 0]),
                    spec["size"],
                    stamp,
                )
                scene.world.collision_objects.append(co)
                self._co_pub.publish(co)
            self._movable_publish_count += 1

        self._scene_pub.publish(scene)
        self._marker_pub.publish(markers)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BimanualSceneManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
