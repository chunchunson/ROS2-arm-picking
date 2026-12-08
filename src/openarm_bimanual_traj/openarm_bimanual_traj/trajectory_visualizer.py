#!/usr/bin/env python3
"""
Real-time 3D trajectory trail visualizer & planned path publisher for RViz.

Subscribes to:
  - /joint_states -> computes live left & right grasp poses via OpenArmV2Kinematics

Publishes:
  - /bimanual_traj_markers (MarkerArray):
      * Cyan   LINE_STRIP: Left grasp actual trail
      * Orange LINE_STRIP: Right grasp actual trail
      * Green  LINE_STRIP: Midpoint trail (between left & right grasp frames)
      * Magenta LINE_LIST + SPHERE_LIST: Live inter-hand span link

Services:
  - /bimanual/clear_trails (std_srvs/Trigger): clears accumulated live trails
"""

from __future__ import annotations

from collections import deque
from typing import Deque, Dict, Optional, Sequence

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Vector3
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from openarm_bimanual_traj.openarm_kinematics import (
    LEFT_ARM_SPEC,
    OpenArmV2Kinematics,
    RIGHT_ARM_SPEC,
)


def _pt(xyz: Sequence[float]) -> Point:
    return Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))


class PlannedPathPublisher:
    """Helper used by planning/task scripts to render planned reference paths in RViz."""

    def __init__(self, node: Node, world_frame: str = "world") -> None:
        self.node = node
        self.world_frame = world_frame
        self._pub = node.create_publisher(MarkerArray, "/bimanual_planned_markers", 10)
        self._clear_cli = node.create_client(Trigger, "/bimanual/clear_trails")

    def clear_live_trails(self, timeout_sec: float = 1.0) -> None:
        if self._clear_cli.wait_for_service(timeout_sec=timeout_sec):
            fut = self._clear_cli.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout_sec)

    def clear_planned_paths(self) -> None:
        arr = MarkerArray()
        m = Marker()
        m.action = Marker.DELETEALL
        arr.markers.append(m)
        for _ in range(2):
            self._pub.publish(arr)
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def publish_planned_paths(
        self,
        left_points: Optional[np.ndarray] = None,
        right_points: Optional[np.ndarray] = None,
        object_points: Optional[np.ndarray] = None,
    ) -> None:
        """Publish planned 3D paths (each shape (N, 3)) as translucent reference ribbons."""
        stamp = self.node.get_clock().now().to_msg()
        arr = MarkerArray()

        specs = [
            (0, "planned_left", left_points, (0.20, 0.90, 1.00, 0.55), 0.006),
            (1, "planned_right", right_points, (1.00, 0.65, 0.20, 0.55), 0.006),
            (2, "planned_object", object_points, (0.30, 1.00, 0.35, 0.80), 0.009),
        ]
        for mid, ns, pts, rgba, width in specs:
            if pts is None or len(pts) < 2:
                continue
            m = Marker()
            m.header.frame_id = self.world_frame
            m.header.stamp = stamp
            m.ns = ns
            m.id = mid
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale = Vector3(x=width, y=0.0, z=0.0)
            m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
            m.points = [_pt(p) for p in pts]
            arr.markers.append(m)

        for _ in range(3):
            self._pub.publish(arr)
            rclpy.spin_once(self.node, timeout_sec=0.02)


class TrajectoryVisualizer(Node):
    """RViz live trajectory trail renderer for both arms and midpoint."""

    def __init__(self) -> None:
        super().__init__("bimanual_trajectory_visualizer")
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("max_trail_points", 600)
        self.declare_parameter("min_step_m", 0.004)
        self.declare_parameter("publish_rate_hz", 20.0)

        self.world_frame = self.get_parameter("world_frame").get_parameter_value().string_value
        max_pts = self.get_parameter("max_trail_points").get_parameter_value().integer_value
        self.min_step_m = self.get_parameter("min_step_m").get_parameter_value().double_value
        rate_hz = self.get_parameter("publish_rate_hz").get_parameter_value().double_value

        self.kin = OpenArmV2Kinematics()
        self._joint_map: Dict[str, float] = {}
        self._has_state = False

        self._left_trail: Deque[np.ndarray] = deque(maxlen=max_pts)
        self._right_trail: Deque[np.ndarray] = deque(maxlen=max_pts)
        self._mid_trail: Deque[np.ndarray] = deque(maxlen=max_pts)
        self._latest_left: Optional[np.ndarray] = None
        self._latest_right: Optional[np.ndarray] = None

        self._js_sub = self.create_subscription(JointState, "/joint_states", self._on_js, 30)
        self._pub = self.create_publisher(MarkerArray, "/bimanual_traj_markers", 10)
        self._clear_srv = self.create_service(Trigger, "/bimanual/clear_trails", self._on_clear)
        self._timer = self.create_timer(1.0 / max(1.0, rate_hz), self._publish_markers)

        self.get_logger().info("TrajectoryVisualizer listening on /joint_states -> /bimanual_traj_markers")

    def _on_clear(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        self._left_trail.clear()
        self._right_trail.clear()
        self._mid_trail.clear()
        arr = MarkerArray()
        m = Marker()
        m.action = Marker.DELETEALL
        arr.markers.append(m)
        self._pub.publish(arr)
        resp.success = True
        resp.message = "Cleared live bimanual trajectory trails."
        return resp

    def _on_js(self, msg: JointState) -> None:
        for name, pos in zip(msg.name, msg.position):
            self._joint_map[name] = float(pos)

        if not (
            all(j in self._joint_map for j in LEFT_ARM_SPEC.joint_names)
            and all(j in self._joint_map for j in RIGHT_ARM_SPEC.joint_names)
        ):
            return

        q_l = [self._joint_map[j] for j in LEFT_ARM_SPEC.joint_names]
        q_r = [self._joint_map[j] for j in RIGHT_ARM_SPEC.joint_names]
        p_l = self.kin.fk("left", q_l, tip="grasp")[:3, 3]
        p_r = self.kin.fk("right", q_r, tip="grasp")[:3, 3]
        p_m = 0.5 * (p_l + p_r)

        self._latest_left = p_l
        self._latest_right = p_r
        self._has_state = True

        if not self._left_trail or np.linalg.norm(p_l - self._left_trail[-1]) >= self.min_step_m:
            self._left_trail.append(p_l)
        if not self._right_trail or np.linalg.norm(p_r - self._right_trail[-1]) >= self.min_step_m:
            self._right_trail.append(p_r)
        if not self._mid_trail or np.linalg.norm(p_m - self._mid_trail[-1]) >= self.min_step_m:
            self._mid_trail.append(p_m)

    def _make_strip(self, mid: int, ns: str, pts: Deque[np.ndarray], rgba, width: float, stamp) -> Marker:
        m = Marker()
        m.header.frame_id = self.world_frame
        m.header.stamp = stamp
        m.ns = ns
        m.id = mid
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale = Vector3(x=width, y=0.0, z=0.0)
        m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
        m.points = [_pt(p) for p in pts]
        return m

    def _publish_markers(self) -> None:
        if not self._has_state or self._latest_left is None or self._latest_right is None:
            return
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        if len(self._left_trail) >= 2:
            arr.markers.append(
                self._make_strip(0, "actual_left", self._left_trail, (0.0, 0.85, 1.0, 0.95), 0.008, stamp)
            )
        if len(self._right_trail) >= 2:
            arr.markers.append(
                self._make_strip(1, "actual_right", self._right_trail, (1.0, 0.45, 0.0, 0.95), 0.008, stamp)
            )
        if len(self._mid_trail) >= 2:
            arr.markers.append(
                self._make_strip(2, "actual_midpoint", self._mid_trail, (0.2, 0.95, 0.3, 0.85), 0.006, stamp)
            )

        # Live inter-hand bar + grasp point spheres
        span = Marker()
        span.header.frame_id = self.world_frame
        span.header.stamp = stamp
        span.ns = "inter_hand_span"
        span.id = 10
        span.type = Marker.LINE_LIST
        span.action = Marker.ADD
        span.scale = Vector3(x=0.006, y=0.0, z=0.0)
        span.color = ColorRGBA(r=0.95, g=0.20, b=0.85, a=0.90)
        span.points = [_pt(self._latest_left), _pt(self._latest_right)]
        arr.markers.append(span)

        tips = Marker()
        tips.header.frame_id = self.world_frame
        tips.header.stamp = stamp
        tips.ns = "grasp_tips"
        tips.id = 11
        tips.type = Marker.SPHERE_LIST
        tips.action = Marker.ADD
        tips.scale = Vector3(x=0.022, y=0.022, z=0.022)
        tips.points = [_pt(self._latest_left), _pt(self._latest_right)]
        tips.colors = [
            ColorRGBA(r=0.0, g=0.85, b=1.0, a=1.0),
            ColorRGBA(r=1.0, g=0.45, b=0.0, a=1.0),
        ]
        arr.markers.append(tips)

        self._pub.publish(arr)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TrajectoryVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
