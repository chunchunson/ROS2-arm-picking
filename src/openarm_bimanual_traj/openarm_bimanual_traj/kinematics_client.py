#!/usr/bin/env python3
"""
ROS 2 MoveIt kinematics & state-validity client integrated with analytical OpenArmV2Kinematics.

Provides:
  - 14-DOF + gripper RobotState construction for MoveIt services
  - /check_state_validity calls (full MoveIt PlanningScene collision + self-collision check)
  - /compute_fk verification against MoveIt's URDF model
  - /compute_ik calls with optional hybrid continuity-aware analytical DLS IK
"""

from __future__ import annotations

from typing import Optional, Sequence, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from moveit_msgs.msg import MoveItErrorCodes, PositionIKRequest, RobotState
from moveit_msgs.srv import GetPositionFK, GetPositionIK, GetStateValidity
from rclpy.node import Node
from sensor_msgs.msg import JointState

from openarm_bimanual_traj.openarm_kinematics import (
    LEFT_ARM_SPEC,
    OpenArmV2Kinematics,
    RIGHT_ARM_SPEC,
    matrix_to_pose,
    pose_to_matrix,
)


def matrix_to_pose_msg(T: np.ndarray) -> Pose:
    xyz, quat = matrix_to_pose(T)
    p = Pose()
    p.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
    p.orientation = Quaternion(
        x=float(quat[0]), y=float(quat[1]), z=float(quat[2]), w=float(quat[3])
    )
    return p


def pose_msg_to_matrix(pose: Pose) -> np.ndarray:
    return pose_to_matrix(
        [pose.position.x, pose.position.y, pose.position.z],
        [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w],
    )


class BimanualKinematicsClient:
    """Hybrid MoveIt service + analytical kinematics interface for bimanual OpenArm v2.0."""

    def __init__(self, node: Node, world_frame: str = "world") -> None:
        self.node = node
        self.world_frame = world_frame
        self.analytical = OpenArmV2Kinematics()

        self._ik_cli = node.create_client(GetPositionIK, "/compute_ik")
        self._fk_cli = node.create_client(GetPositionFK, "/compute_fk")
        self._sv_cli = node.create_client(GetStateValidity, "/check_state_validity")

    def wait_for_services(self, timeout_sec: float = 15.0) -> bool:
        """Wait for MoveIt kinematics and state-validity services."""
        ok = True
        for name, cli in (
            ("/compute_ik", self._ik_cli),
            ("/compute_fk", self._fk_cli),
            ("/check_state_validity", self._sv_cli),
        ):
            if not cli.wait_for_service(timeout_sec=timeout_sec):
                self.node.get_logger().error(
                    f"MoveIt service '{name}' not available. "
                    "Make sure bimanual_demo.launch.py is running."
                )
                ok = False
        return ok

    def build_robot_state(
        self,
        q_left: Sequence[float],
        q_right: Sequence[float],
        left_gripper: float = 0.0,
        right_gripper: float = 0.0,
    ) -> RobotState:
        """Build a full 16-DOF MoveIt RobotState (both arms + both grippers)."""
        rs = RobotState()
        js = JointState()
        js.name = (
            list(LEFT_ARM_SPEC.joint_names)
            + list(RIGHT_ARM_SPEC.joint_names)
            + [LEFT_ARM_SPEC.gripper_joint, RIGHT_ARM_SPEC.gripper_joint]
        )
        js.position = (
            [float(v) for v in q_left]
            + [float(v) for v in q_right]
            + [float(left_gripper), float(right_gripper)]
        )
        rs.joint_state = js
        rs.is_diff = False
        return rs

    def check_bimanual_state_validity(
        self,
        q_left: Sequence[float],
        q_right: Sequence[float],
        left_gripper: float = 0.0,
        right_gripper: float = 0.0,
        min_analytical_clearance: float = 0.015,
        timeout_sec: float = 2.0,
    ) -> Tuple[bool, str]:
        """
        Validate a full 14-DOF bimanual configuration using:
          1. Fast analytical joint limits & capsule self-collision clearance check
          2. MoveIt /check_state_validity against the live PlanningScene (meshes, stations, obstacles)
        """
        if not self.analytical.within_limits("left", q_left):
            return False, "left_arm joint limit violation"
        if not self.analytical.within_limits("right", q_right):
            return False, "right_arm joint limit violation"

        clearance, pair = self.analytical.check_self_collision_clearance(q_left, q_right)
        if clearance < min_analytical_clearance:
            return (
                False,
                f"analytical self-collision margin too small ({clearance*1000:.1f} mm between {pair})",
            )

        if not self._sv_cli.service_is_ready():
            return True, "valid (analytical only; /check_state_validity unavailable)"

        rs = self.build_robot_state(q_left, q_right, left_gripper, right_gripper)

        # Check both groups against the full robot state + planning scene
        for group_name in ("left_arm", "right_arm"):
            req = GetStateValidity.Request()
            req.robot_state = rs
            req.group_name = group_name
            fut = self._sv_cli.call_async(req)
            rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout_sec)
            resp = fut.result()
            if resp is None:
                return False, f"/check_state_validity timed out for {group_name}"
            if not resp.valid:
                contacts = [
                    f"{c.contact_body_1}<->{c.contact_body_2}" for c in resp.contacts[:3]
                ]
                return False, f"MoveIt collision ({group_name}): {', '.join(contacts) or 'invalid'}"

        return True, f"valid (clearance={clearance*1000:.1f} mm)"

    def compute_fk_moveit(
        self,
        side: str,
        q_side: Sequence[float],
        q_other: Optional[Sequence[float]] = None,
        timeout_sec: float = 2.0,
    ) -> Optional[np.ndarray]:
        """Query MoveIt /compute_fk for ee_base_link in world frame."""
        if not self._fk_cli.service_is_ready():
            return None
        spec = self.analytical.get_spec(side)
        other = [0.0] * 7 if q_other is None else list(q_other)
        q_l = q_side if side == "left" else other
        q_r = q_side if side == "right" else other

        req = GetPositionFK.Request()
        req.header.frame_id = self.world_frame
        req.fk_link_names = [spec.ee_link]
        req.robot_state = self.build_robot_state(q_l, q_r)

        fut = self._fk_cli.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout_sec)
        resp = fut.result()
        if (
            resp is None
            or resp.error_code.val != MoveItErrorCodes.SUCCESS
            or not resp.pose_stamped
        ):
            return None
        return pose_msg_to_matrix(resp.pose_stamped[0].pose)

    def compute_ik_moveit(
        self,
        side: str,
        T_world_ee_base: np.ndarray,
        q_seed: Sequence[float],
        avoid_collisions: bool = True,
        timeout_sec: float = 0.2,
    ) -> Optional[np.ndarray]:
        """Query MoveIt /compute_ik for ee_base_link target in world frame."""
        if not self._ik_cli.service_is_ready():
            return None
        spec = self.analytical.get_spec(side)

        ps = PoseStamped()
        ps.header.frame_id = self.world_frame
        ps.pose = matrix_to_pose_msg(T_world_ee_base)

        ik_req = PositionIKRequest()
        ik_req.group_name = spec.planning_group
        ik_req.ik_link_name = spec.ee_link
        ik_req.pose_stamped = ps
        ik_req.avoid_collisions = avoid_collisions
        ik_req.timeout.sec = int(timeout_sec)
        ik_req.timeout.nanosec = int((timeout_sec - int(timeout_sec)) * 1e9)

        seed_l = q_seed if side == "left" else [0.0] * 7
        seed_r = q_seed if side == "right" else [0.0] * 7
        ik_req.robot_state = self.build_robot_state(seed_l, seed_r)

        req = GetPositionIK.Request()
        req.ik_request = ik_req
        fut = self._ik_cli.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=max(1.0, timeout_sec + 1.0))
        resp = fut.result()
        if resp is None or resp.error_code.val != MoveItErrorCodes.SUCCESS:
            return None

        name_to_pos = dict(
            zip(resp.solution.joint_state.name, resp.solution.joint_state.position)
        )
        try:
            return np.array([name_to_pos[jn] for jn in spec.joint_names], dtype=float)
        except KeyError:
            return None

    def solve_ik(
        self,
        side: str,
        T_target: np.ndarray,
        q_seed: Sequence[float],
        tip: str = "grasp",
        prefer_analytical: bool = True,
        q_nominal: Optional[Sequence[float]] = None,
    ) -> Tuple[bool, np.ndarray, float, float]:
        """
        Solve continuity-aware IK for target pose in 'world' frame.

        By default uses smooth 7-DOF null-space DLS analytical IK (prevents elbow flips
        along dense Cartesian paths) and falls back to MoveIt KDL IK if needed.
        """
        if prefer_analytical:
            ok, q_sol, pos_err, rot_err = self.analytical.ik_dls(
                side=side,
                T_target=T_target,
                q_seed=q_seed,
                tip=tip,
                q_nominal=q_nominal,
            )
            if ok:
                return True, q_sol, pos_err, rot_err

        # Fallback: convert grasp target to ee_base target and query MoveIt KDL
        spec = self.analytical.get_spec(side)
        if tip == "grasp":
            T_ee_target = T_target @ np.linalg.inv(spec.ee_to_grasp_T)
        else:
            T_ee_target = T_target

        q_kdl = self.compute_ik_moveit(side, T_ee_target, q_seed, avoid_collisions=False)
        if q_kdl is not None:
            # Polish KDL seed with analytical DLS to guarantee sub-mm continuity
            return self.analytical.ik_dls(
                side=side,
                T_target=T_target,
                q_seed=q_kdl,
                tip=tip,
                q_nominal=q_seed,
            )

        return False, np.asarray(q_seed, dtype=float), float("inf"), float("inf")
