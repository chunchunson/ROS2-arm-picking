#!/usr/bin/env python3
# Copyright 2026 Xu Chunsong
# Apache-2.0
"""
Short task-list node for OpenArm pick-and-place.

Task list (default):
  1) open gripper
  2) approach A
  3) pick A
  4) close gripper
  5) lift (approach A)
  6) approach B
  7) place B
  8) open gripper
  9) wait
 10) return home

Calls MoveIt via moveit_msgs/action/MoveGroup. On any planning/execution
failure: stop immediately and log a clear ERROR.
"""

from __future__ import annotations

import math
import os
import sys
import time
from typing import List, Optional, Sequence, Tuple

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration, Time
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    MotionPlanRequest,
    MoveItErrorCodes,
    OrientationConstraint,
    PlanningOptions,
    PositionConstraint,
)
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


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


MOVEIT_ERROR_NAMES = {
    MoveItErrorCodes.SUCCESS: "SUCCESS",
    MoveItErrorCodes.FAILURE: "FAILURE",
    MoveItErrorCodes.PLANNING_FAILED: "PLANNING_FAILED",
    MoveItErrorCodes.INVALID_MOTION_PLAN: "INVALID_MOTION_PLAN",
    MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE: "MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE",
    MoveItErrorCodes.CONTROL_FAILED: "CONTROL_FAILED",
    MoveItErrorCodes.UNABLE_TO_AQUIRE_SENSOR_DATA: "UNABLE_TO_AQUIRE_SENSOR_DATA",
    MoveItErrorCodes.TIMED_OUT: "TIMED_OUT",
    MoveItErrorCodes.PREEMPTED: "PREEMPTED",
    MoveItErrorCodes.START_STATE_IN_COLLISION: "START_STATE_IN_COLLISION",
    MoveItErrorCodes.START_STATE_VIOLATES_PATH_CONSTRAINTS: "START_STATE_VIOLATES_PATH_CONSTRAINTS",
    MoveItErrorCodes.GOAL_IN_COLLISION: "GOAL_IN_COLLISION",
    MoveItErrorCodes.GOAL_VIOLATES_PATH_CONSTRAINTS: "GOAL_VIOLATES_PATH_CONSTRAINTS",
    MoveItErrorCodes.GOAL_CONSTRAINTS_VIOLATED: "GOAL_CONSTRAINTS_VIOLATED",
    MoveItErrorCodes.INVALID_GROUP_NAME: "INVALID_GROUP_NAME",
    MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS: "INVALID_GOAL_CONSTRAINTS",
    MoveItErrorCodes.INVALID_ROBOT_STATE: "INVALID_ROBOT_STATE",
    MoveItErrorCodes.INVALID_LINK_NAME: "INVALID_LINK_NAME",
    MoveItErrorCodes.INVALID_OBJECT_NAME: "INVALID_OBJECT_NAME",
    MoveItErrorCodes.FRAME_TRANSFORM_FAILURE: "FRAME_TRANSFORM_FAILURE",
    MoveItErrorCodes.COLLISION_CHECKING_UNAVAILABLE: "COLLISION_CHECKING_UNAVAILABLE",
    MoveItErrorCodes.ROBOT_STATE_STALE: "ROBOT_STATE_STALE",
    MoveItErrorCodes.SENSOR_INFO_STALE: "SENSOR_INFO_STALE",
    MoveItErrorCodes.NO_IK_SOLUTION: "NO_IK_SOLUTION",
}


class PickPlaceNode(Node):
    def __init__(self) -> None:
        super().__init__("openarm_pick_place_node")
        self.cb_group = ReentrantCallbackGroup()

        self.declare_parameter("stations_file", "")
        self.declare_parameter("arm_side", "right")  # right | left
        self.declare_parameter("dry_run", False)  # plan only if True
        self.declare_parameter("skip_gripper", False)

        stations_file = self.get_parameter("stations_file").get_parameter_value().string_value
        if not stations_file:
            share = get_package_share_directory("openarm_pick_place")
            stations_file = os.path.join(share, "config", "stations.yaml")
        with open(stations_file, "r", encoding="utf-8") as f:
            self.cfg = yaml.safe_load(f)

        side = self.get_parameter("arm_side").get_parameter_value().string_value
        if side == "left":
            self.cfg["arm_base_frame"] = "openarm_left_base_link"
            self.cfg["ee_link"] = "openarm_left_ee_base_link"
            self.cfg["planning_group"] = "left_arm"
            self.cfg["planning_frame"] = "openarm_left_base_link"
            self.cfg["gripper_action"] = "/left_gripper_controller/follow_joint_trajectory"
            self.cfg["gripper_joint"] = "openarm_left_finger_joint1"

        self.dry_run = self.get_parameter("dry_run").get_parameter_value().bool_value
        self.skip_gripper = self.get_parameter("skip_gripper").get_parameter_value().bool_value

        self.move_client = ActionClient(
            self, MoveGroup, "move_action", callback_group=self.cb_group
        )
        self.gripper_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.cfg["gripper_action"].lstrip("/"),
            callback_group=self.cb_group,
        )

        self.get_logger().info(
            f"Pick-place node configured: group={self.cfg['planning_group']}, "
            f"base={self.cfg['arm_base_frame']}, ee={self.cfg['ee_link']}, "
            f"dry_run={self.dry_run}"
        )

    # ---- helpers ----
    def _wait_servers(self, timeout_sec: float = 30.0) -> bool:
        self.get_logger().info("Waiting for MoveIt move_action server...")
        if not self.move_client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().error(
                "MoveIt action server 'move_action' not available. "
                "Launch OpenArm MoveIt first:\n"
                "  ros2 launch openarm_bimanual_moveit_config demo.launch.py arm_type:=v2.0"
            )
            return False
        if not self.skip_gripper:
            self.get_logger().info(
                f"Waiting for gripper action {self.cfg['gripper_action']}..."
            )
            if not self.gripper_client.wait_for_server(timeout_sec=timeout_sec):
                self.get_logger().error(
                    f"Gripper action '{self.cfg['gripper_action']}' not available. "
                    "Check that gripper controllers were spawned, or restart with "
                    "-p skip_gripper:=true to exercise arm motion only."
                )
                return False
        return True

    def _pose_from_cfg(self, name: str) -> PoseStamped:
        p = self.cfg["poses"][name]
        ps = PoseStamped()
        ps.header.frame_id = self.cfg["planning_frame"]
        # Zero stamp = latest TF; a 'now' stamp can fail if the tree is slightly stale.
        ps.header.stamp = Time()
        xyz = p["xyz"]
        rpy = p.get("rpy", [0.0, 0.0, 0.0])
        ps.pose.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
        ps.pose.orientation = rpy_to_quat(*[float(v) for v in rpy])
        return ps

    def _error_name(self, code: int) -> str:
        return MOVEIT_ERROR_NAMES.get(code, f"UNKNOWN({code})")

    def move_to_pose(self, step_name: str, pose: PoseStamped) -> bool:
        """Plan (+ optionally execute) a pose goal. Returns False on failure."""
        self.get_logger().info(
            f"[{step_name}] Pose goal in {pose.header.frame_id}: "
            f"xyz=({pose.pose.position.x:.3f}, {pose.pose.position.y:.3f}, "
            f"{pose.pose.position.z:.3f})"
        )

        req = MotionPlanRequest()
        req.group_name = self.cfg["planning_group"]
        req.num_planning_attempts = 5
        req.allowed_planning_time = float(self.cfg.get("planning_time", 5.0))
        req.max_velocity_scaling_factor = float(
            self.cfg.get("max_velocity_scaling", 0.3)
        )
        req.max_acceleration_scaling_factor = float(
            self.cfg.get("max_acceleration_scaling", 0.3)
        )
        req.pipeline_id = str(self.cfg.get("pipeline_id") or "ompl")

        # Position constraint (sphere around target)
        pc = PositionConstraint()
        pc.header = pose.header
        pc.link_name = self.cfg["ee_link"]
        pc.constraint_region.primitives.append(
            SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.02])
        )
        pc.constraint_region.primitive_poses.append(pose.pose)
        pc.weight = 1.0

        oc = OrientationConstraint()
        oc.header = pose.header
        oc.link_name = self.cfg["ee_link"]
        oc.orientation = pose.pose.orientation
        oc.absolute_x_axis_tolerance = 0.2
        oc.absolute_y_axis_tolerance = 0.2
        oc.absolute_z_axis_tolerance = 0.2
        oc.weight = 1.0

        goal_constraints = Constraints()
        goal_constraints.position_constraints.append(pc)
        goal_constraints.orientation_constraints.append(oc)
        req.goal_constraints.append(goal_constraints)

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = bool(self.dry_run)
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3
        # Required: otherwise MoveIt treats the empty scene as complete and
        # plans from a zero/empty robot state, often returning FAILURE (99999).
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        send_future = self.move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=60.0)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f"[{step_name}] MoveGroup goal REJECTED")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=120.0)
        result = result_future.result()
        if result is None:
            self.get_logger().error(f"[{step_name}] MoveGroup returned no result")
            return False

        code = result.result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f"[{step_name}] FAILED: {self._error_name(code)} (code={code}). "
                "Stopping task list."
            )
            return False

        self.get_logger().info(f"[{step_name}] OK ({'plan-only' if self.dry_run else 'executed'})")
        return True


    def move_to_joints(self, step_name: str, positions) -> bool:
        """Plan/execute a 7-DOF joint-space goal (no Cartesian IK)."""
        names = [f"openarm_{'right' if 'right' in self.cfg['planning_group'] else 'left'}_joint{i}" for i in range(1, 8)]
        self.get_logger().info(
            f"[{step_name}] Joint goal: " + ", ".join(f"{n.split('_')[-1]}={v:.3f}" for n, v in zip(names, positions))
        )
        return self._move_joint_constraints(step_name, list(zip(names, positions)))

    def _pose_or_joints(self, step_name: str, pose_key: str) -> bool:
        if bool(self.cfg.get("use_joint_targets", False)) and pose_key in self.cfg.get("joint_targets", {}):
            return self.move_to_joints(step_name, self.cfg["joint_targets"][pose_key])
        return self.move_to_pose(step_name, self._pose_from_cfg(pose_key))


    def _move_joint_constraints(self, step_name: str, joint_values) -> bool:
        from moveit_msgs.msg import JointConstraint

        req = MotionPlanRequest()
        req.group_name = self.cfg["planning_group"]
        req.num_planning_attempts = 5
        req.allowed_planning_time = float(self.cfg.get("planning_time", 10.0))
        req.max_velocity_scaling_factor = float(self.cfg.get("max_velocity_scaling", 0.3))
        req.max_acceleration_scaling_factor = float(
            self.cfg.get("max_acceleration_scaling", 0.3)
        )
        req.pipeline_id = str(self.cfg.get("pipeline_id") or "ompl")

        constraints = Constraints()
        for jn, val in joint_values:
            jc = JointConstraint()
            jc.joint_name = jn
            jc.position = float(val)
            jc.tolerance_above = 0.02
            jc.tolerance_below = 0.02
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        req.goal_constraints.append(constraints)

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = bool(self.dry_run)
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        send_future = self.move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=60.0)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f"[{step_name}] MoveGroup goal REJECTED")
            return False
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=120.0)
        result = result_future.result()
        if result is None:
            self.get_logger().error(f"[{step_name}] MoveGroup returned no result")
            return False
        code = result.result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f"[{step_name}] FAILED: {self._error_name(code)} (code={code}). "
                "Stopping task list."
            )
            return False
        self.get_logger().info(f"[{step_name}] OK")
        return True

    def move_to_named_state(self, step_name: str, state_name: str) -> bool:
        """Plan/execute to an SRDF group_state (e.g. home)."""
        self.get_logger().info(f"[{step_name}] Named state '{state_name}'")
        req = MotionPlanRequest()
        req.group_name = self.cfg["planning_group"]
        req.num_planning_attempts = 5
        req.allowed_planning_time = float(self.cfg.get("planning_time", 5.0))
        req.max_velocity_scaling_factor = float(self.cfg.get("max_velocity_scaling", 0.3))
        req.max_acceleration_scaling_factor = float(
            self.cfg.get("max_acceleration_scaling", 0.3)
        )
        req.pipeline_id = str(self.cfg.get("pipeline_id") or "ompl")

        # Empty goal_constraints + start_state with named state via workspace? 
        # MoveIt named targets are set via request pipeline differently in action API.
        # Use JointConstraint-free approach: set goal via robot_state with joint values
        # from SRDF is hard without parsing SRDF. Prefer pose-less JointConstraint zeros.
        # Practical approach for Humble MoveGroup action: use "pipeline" named joint goal
        # through motion plan request's workspace — not available.
        # Fallback: ask for joint state all zeros (SRDF home for OpenArm).
        from moveit_msgs.msg import JointConstraint, RobotState
        from sensor_msgs.msg import JointState

        side = "right" if "right" in self.cfg["planning_group"] else "left"
        joints = [f"openarm_{side}_joint{i}" for i in range(1, 8)]
        if state_name == "home":
            positions = [0.0] * 7
        elif state_name == "hands_up":
            positions = [0.0, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0]
        else:
            self.get_logger().error(f"Unknown named state '{state_name}'")
            return False

        constraints = Constraints()
        for jn, val in zip(joints, positions):
            jc = JointConstraint()
            jc.joint_name = jn
            jc.position = float(val)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        req.goal_constraints.append(constraints)

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = bool(self.dry_run)
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3
        # Required: otherwise MoveIt treats the empty scene as complete and
        # plans from a zero/empty robot state, often returning FAILURE (99999).
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        send_future = self.move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=60.0)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f"[{step_name}] MoveGroup goal REJECTED")
            return False
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=120.0)
        result = result_future.result()
        if result is None:
            self.get_logger().error(f"[{step_name}] MoveGroup returned no result")
            return False
        code = result.result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f"[{step_name}] FAILED: {self._error_name(code)} (code={code}). "
                "Stopping task list."
            )
            return False
        self.get_logger().info(f"[{step_name}] OK")
        return True

    def set_gripper(self, step_name: str, position: float) -> bool:
        if self.skip_gripper:
            self.get_logger().warn(f"[{step_name}] skipped (skip_gripper:=true)")
            return True
        self.get_logger().info(f"[{step_name}] gripper -> {position:.4f}")
        traj = JointTrajectory()
        traj.joint_names = [self.cfg["gripper_joint"]]
        pt = JointTrajectoryPoint()
        pt.positions = [float(position)]
        pt.time_from_start = Duration(sec=1, nanosec=0)
        traj.points.append(pt)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        send_future = self.gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=30.0)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f"[{step_name}] gripper goal REJECTED. Stopping.")
            return False
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=30.0)
        result = result_future.result()
        if result is None:
            self.get_logger().error(f"[{step_name}] gripper returned no result. Stopping.")
            return False
        # error_code 0 = successful
        err = result.result.error_code
        if err != 0:
            self.get_logger().error(
                f"[{step_name}] gripper FAILED error_code={err}. Stopping."
            )
            return False
        self.get_logger().info(f"[{step_name}] OK")
        return True

    def run_task_list(self) -> int:
        if not self._wait_servers():
            return 1

        open_pos = float(self.cfg.get("gripper_open", 0.04))
        closed_pos = float(self.cfg.get("gripper_closed", 0.0))
        wait_sec = float(self.cfg.get("wait_after_place_sec", 2.0))

        steps = [
            ("1_open_gripper", lambda: self.set_gripper("1_open_gripper", open_pos)),
            # Joint-space first (no IK). If this fails, MoveIt itself is the problem;
            # if it works but Cartesian steps fail, the pose/IK is the problem.
            ("2_hands_up", lambda: self.move_to_named_state("2_hands_up", "hands_up")),
            ("3_approach_A", lambda: self._pose_or_joints("3_approach_A", "approach_a")),
            ("3_pick_A", lambda: self._pose_or_joints("3_pick_A", "pick_a")),
            ("4_close_gripper", lambda: self.set_gripper("4_close_gripper", closed_pos)),
            ("5_lift_A", lambda: self._pose_or_joints("5_lift_A", "approach_a")),
            ("6_approach_B", lambda: self._pose_or_joints("6_approach_B", "approach_b")),
            ("7_place_B", lambda: self._pose_or_joints("7_place_B", "place_b")),
            ("8_open_gripper", lambda: self.set_gripper("8_open_gripper", open_pos)),
            ("9_wait", lambda: self._wait_step("9_wait", wait_sec)),
            ("10_return_home", lambda: self.move_to_named_state("10_return_home", "home")),
        ]

        self.get_logger().info("===== START pick-place task list =====")
        for name, fn in steps:
            ok = fn()
            if not ok:
                self.get_logger().error(
                    f"Task ABORTED at step '{name}'. Fix planning/scene/gripper and re-run."
                )
                return 2
        self.get_logger().info("===== DONE: pick A -> place B -> home =====")
        return 0

    def _wait_step(self, step_name: str, sec: float) -> bool:
        self.get_logger().info(f"[{step_name}] waiting {sec:.1f}s")
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info(f"[{step_name}] OK")
        return True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PickPlaceNode()
    # Use a single-threaded spin pattern inside helpers via spin_until_future_complete.
    code = 1
    try:
        code = node.run_task_list()
    except KeyboardInterrupt:
        node.get_logger().warn("Interrupted")
        code = 130
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
