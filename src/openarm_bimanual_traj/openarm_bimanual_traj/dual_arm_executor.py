#!/usr/bin/env python3
"""
Synchronized Dual-Arm Trajectory Executor for OpenArm v2.0.

Dispatches time-aligned FollowJointTrajectory goals to:
  - /left_joint_trajectory_controller/follow_joint_trajectory
  - /right_joint_trajectory_controller/follow_joint_trajectory
  - /left_gripper_controller/follow_joint_trajectory
  - /right_gripper_controller/follow_joint_trajectory

Key guarantees:
  1. Both arm trajectories share the exact same future `header.stamp = now + start_delay`,
     so both 100 Hz JointTrajectoryControllers start spline execution on the same clock tick.
  2. Safety interlock: if either arm goal is rejected, aborted, or times out, the partner
     arm's active goal is immediately cancelled.
  3. Tracks live 16-DOF robot joint state via /joint_states.
"""

from __future__ import annotations

import time
from typing import Dict, Optional, Sequence, Tuple

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration, Time
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from openarm_bimanual_traj.openarm_kinematics import LEFT_ARM_SPEC, RIGHT_ARM_SPEC


def seconds_to_duration(sec: float) -> Duration:
    sec = max(0.0, float(sec))
    whole = int(sec)
    nanosec = int(round((sec - whole) * 1e9))
    if nanosec >= 1_000_000_000:
        whole += 1
        nanosec -= 1_000_000_000
    return Duration(sec=whole, nanosec=nanosec)


def build_joint_trajectory(
    joint_names: Sequence[str],
    times: np.ndarray,
    positions: np.ndarray,
    velocities: Optional[np.ndarray] = None,
    accelerations: Optional[np.ndarray] = None,
    start_stamp: Optional[Time] = None,
) -> JointTrajectory:
    """Pack numpy arrays (N, D) into a ROS 2 JointTrajectory message."""
    traj = JointTrajectory()
    traj.joint_names = list(joint_names)
    if start_stamp is not None:
        traj.header.stamp = start_stamp

    n_pts = len(times)
    for k in range(n_pts):
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in positions[k]]
        if velocities is not None:
            pt.velocities = [float(v) for v in velocities[k]]
        if accelerations is not None:
            pt.accelerations = [float(v) for v in accelerations[k]]
        pt.time_from_start = seconds_to_duration(float(times[k]))
        traj.points.append(pt)
    return traj


def quintic_joint_trajectory(
    q_start: Sequence[float],
    q_goal: Sequence[float],
    duration_sec: float,
    num_samples: int = 50,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    Minimum-jerk (5th-order polynomial) joint-space trajectory with zero vel & acc at endpoints.

    Returns:
        (times[N], positions[N,D], velocities[N,D], accelerations[N,D])
    """
    q0 = np.asarray(q_start, dtype=float)
    q1 = np.asarray(q_goal, dtype=float)
    dq = q1 - q0
    T = max(0.1, float(duration_sec))
    times = np.linspace(0.0, T, max(2, int(num_samples)))
    tau = times / T

    s = 10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5
    ds = (30.0 * tau**2 - 60.0 * tau**3 + 30.0 * tau**4) / T
    dds = (60.0 * tau - 180.0 * tau**2 + 120.0 * tau**3) / (T * T)

    pos = q0[None, :] + s[:, None] * dq[None, :]
    vel = ds[:, None] * dq[None, :]
    acc = dds[:, None] * dq[None, :]
    return times, pos, vel, acc


class DualArmExecutor:
    """High-level synchronized dual-arm & dual-gripper trajectory executor."""

    def __init__(self, node: Node) -> None:
        self.node = node
        self._joint_positions: Dict[str, float] = {}
        self._last_js_time: float = 0.0

        self._js_sub = node.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 20
        )

        self._left_arm_cli = ActionClient(
            node,
            FollowJointTrajectory,
            "/left_joint_trajectory_controller/follow_joint_trajectory",
        )
        self._right_arm_cli = ActionClient(
            node,
            FollowJointTrajectory,
            "/right_joint_trajectory_controller/follow_joint_trajectory",
        )
        self._left_grip_cli = ActionClient(
            node,
            FollowJointTrajectory,
            "/left_gripper_controller/follow_joint_trajectory",
        )
        self._right_grip_cli = ActionClient(
            node,
            FollowJointTrajectory,
            "/right_gripper_controller/follow_joint_trajectory",
        )

    def _on_joint_state(self, msg: JointState) -> None:
        for name, pos in zip(msg.name, msg.position):
            self._joint_positions[name] = float(pos)
        self._last_js_time = time.monotonic()

    def wait_for_ready(self, timeout_sec: float = 20.0) -> bool:
        """Wait for all 4 trajectory action servers and initial /joint_states."""
        servers = [
            ("left_arm", self._left_arm_cli),
            ("right_arm", self._right_arm_cli),
            ("left_gripper", self._left_grip_cli),
            ("right_gripper", self._right_grip_cli),
        ]
        for label, cli in servers:
            self.node.get_logger().info(f"Waiting for {label} action server...")
            if not cli.wait_for_server(timeout_sec=timeout_sec):
                self.node.get_logger().error(
                    f"Action server '{label}' not ready after {timeout_sec}s."
                )
                return False

        # Spin until we receive all 14 arm joint positions
        required = set(LEFT_ARM_SPEC.joint_names) | set(RIGHT_ARM_SPEC.joint_names)
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if required.issubset(self._joint_positions.keys()):
                return True

        self.node.get_logger().error("Timed out waiting for complete 14-DOF /joint_states.")
        return False

    def get_current_joints(self) -> Tuple[np.ndarray, np.ndarray]:
        """Spin briefly to refresh /joint_states and return (q_left[7], q_right[7])."""
        for _ in range(3):
            rclpy.spin_once(self.node, timeout_sec=0.02)
        q_l = np.array([self._joint_positions.get(n, 0.0) for n in LEFT_ARM_SPEC.joint_names])
        q_r = np.array([self._joint_positions.get(n, 0.0) for n in RIGHT_ARM_SPEC.joint_names])
        return q_l, q_r

    def get_current_grippers(self) -> Tuple[float, float]:
        rclpy.spin_once(self.node, timeout_sec=0.02)
        return (
            self._joint_positions.get(LEFT_ARM_SPEC.gripper_joint, 0.0),
            self._joint_positions.get(RIGHT_ARM_SPEC.gripper_joint, 0.0),
        )

    def _future_stamp(self, delay_sec: float) -> Time:
        now_ns = self.node.get_clock().now().nanoseconds
        target_ns = now_ns + int(max(0.0, delay_sec) * 1e9)
        return Time(sec=int(target_ns // 1_000_000_000), nanosec=int(target_ns % 1_000_000_000))

    def execute_synchronized(
        self,
        left_traj: JointTrajectory,
        right_traj: JointTrajectory,
        start_delay_sec: float = 0.25,
        timeout_margin_sec: float = 15.0,
    ) -> bool:
        """
        Dispatch left & right JointTrajectories simultaneously with a shared start timestamp.
        Cancels partner arm immediately on rejection/failure (safety interlock).
        """
        sync_stamp = self._future_stamp(start_delay_sec)
        left_traj.header.stamp = sync_stamp
        right_traj.header.stamp = sync_stamp

        goal_l = FollowJointTrajectory.Goal(trajectory=left_traj)
        goal_r = FollowJointTrajectory.Goal(trajectory=right_traj)

        fut_send_l = self._left_arm_cli.send_goal_async(goal_l)
        fut_send_r = self._right_arm_cli.send_goal_async(goal_r)

        deadline = time.monotonic() + 10.0
        while not (fut_send_l.done() and fut_send_r.done()):
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if time.monotonic() > deadline:
                self.node.get_logger().error("Timed out sending dual-arm goals.")
                return False

        handle_l = fut_send_l.result()
        handle_r = fut_send_r.result()
        ok_l = handle_l is not None and handle_l.accepted
        ok_r = handle_r is not None and handle_r.accepted

        if not (ok_l and ok_r):
            self.node.get_logger().error(
                f"Dual-arm goal acceptance failed (left={ok_l}, right={ok_r}). Cancelling active arm."
            )
            if ok_l:
                handle_l.cancel_goal_async()
            if ok_r:
                handle_r.cancel_goal_async()
            rclpy.spin_once(self.node, timeout_sec=0.1)
            return False

        # Estimate max trajectory duration
        def _traj_dur(tr: JointTrajectory) -> float:
            if not tr.points:
                return 0.0
            d = tr.points[-1].time_from_start
            return float(d.sec) + float(d.nanosec) * 1e-9

        expected_dur = max(_traj_dur(left_traj), _traj_dur(right_traj))
        fut_res_l = handle_l.get_result_async()
        fut_res_r = handle_r.get_result_async()

        exec_deadline = time.monotonic() + start_delay_sec + expected_dur + timeout_margin_sec
        t_done_l: Optional[float] = None
        t_done_r: Optional[float] = None

        while not (fut_res_l.done() and fut_res_r.done()):
            rclpy.spin_once(self.node, timeout_sec=0.02)
            now = time.monotonic()

            if fut_res_l.done() and t_done_l is None:
                t_done_l = now
                res_l = fut_res_l.result()
                if res_l is None or res_l.result.error_code != 0:
                    self.node.get_logger().error(
                        "Left arm execution failed! Triggering safety interlock cancel on right arm."
                    )
                    handle_r.cancel_goal_async()
                    rclpy.spin_once(self.node, timeout_sec=0.1)
                    return False

            if fut_res_r.done() and t_done_r is None:
                t_done_r = now
                res_r = fut_res_r.result()
                if res_r is None or res_r.result.error_code != 0:
                    self.node.get_logger().error(
                        "Right arm execution failed! Triggering safety interlock cancel on left arm."
                    )
                    handle_l.cancel_goal_async()
                    rclpy.spin_once(self.node, timeout_sec=0.1)
                    return False

            if now > exec_deadline:
                self.node.get_logger().error("Dual-arm execution timed out! Cancelling both arms.")
                handle_l.cancel_goal_async()
                handle_r.cancel_goal_async()
                rclpy.spin_once(self.node, timeout_sec=0.1)
                return False

        if t_done_l is None:
            t_done_l = time.monotonic()
        if t_done_r is None:
            t_done_r = time.monotonic()

        res_l = fut_res_l.result()
        res_r = fut_res_r.result()
        code_l = -999 if res_l is None else res_l.result.error_code
        code_r = -999 if res_r is None else res_r.result.error_code
        skew_ms = abs(t_done_l - t_done_r) * 1000.0

        if code_l == 0 and code_r == 0:
            self.node.get_logger().info(
                f"Dual-arm trajectory succeeded (duration={expected_dur:.2f}s, "
                f"completion skew={skew_ms:.1f} ms)."
            )
            return True

        self.node.get_logger().error(
            f"Dual-arm execution finished with error: left={code_l}, right={code_r}"
        )
        return False

    def move_to_joints_sync(
        self,
        q_left_goal: Sequence[float],
        q_right_goal: Sequence[float],
        duration_sec: float = 3.0,
        num_samples: int = 60,
        start_delay_sec: float = 0.2,
    ) -> bool:
        """Move both arms synchronously from current joints to target joints with minimum-jerk profile."""
        q_l0, q_r0 = self.get_current_joints()
        times_l, pos_l, vel_l, acc_l = quintic_joint_trajectory(
            q_l0, q_left_goal, duration_sec, num_samples=num_samples
        )
        times_r, pos_r, vel_r, acc_r = quintic_joint_trajectory(
            q_r0, q_right_goal, duration_sec, num_samples=num_samples
        )

        # Ensure first point starts at small non-zero time if controller expects strictly increasing t>0
        # Include t=0 at current position so JointTrajectoryController interpolates seamlessly
        traj_l = build_joint_trajectory(LEFT_ARM_SPEC.joint_names, times_l, pos_l, vel_l, acc_l)
        traj_r = build_joint_trajectory(RIGHT_ARM_SPEC.joint_names, times_r, pos_r, vel_r, acc_r)
        return self.execute_synchronized(traj_l, traj_r, start_delay_sec=start_delay_sec)

    def set_grippers(
        self,
        left_open: Optional[bool] = None,
        right_open: Optional[bool] = None,
        duration_sec: float = 0.8,
        left_ratio: Optional[float] = None,
        right_ratio: Optional[float] = None,
    ) -> bool:
        """
        Synchronously command left and/or right pinch grippers.

        Uses OpenArm v2.0 mirrored revolute gripper limits:
          - Left  finger_joint1: 0.0 (closed) .. +0.60 rad (open)
          - Right finger_joint1: 0.0 (closed) .. -0.60 rad (open)
        Pass `left_ratio`/`right_ratio` in [0.0 (closed), 1.0 (open)] for partial grip.
        """
        targets = []
        sync_stamp = self._future_stamp(0.1)

        if left_ratio is not None or left_open is not None:
            ratio = float(left_ratio) if left_ratio is not None else (1.0 if left_open else 0.0)
            ratio = float(np.clip(ratio, 0.0, 1.0))
            pos = LEFT_ARM_SPEC.gripper_closed_rad + ratio * (
                LEFT_ARM_SPEC.gripper_open_rad - LEFT_ARM_SPEC.gripper_closed_rad
            )
            tr = JointTrajectory()
            tr.header.stamp = sync_stamp
            tr.joint_names = [LEFT_ARM_SPEC.gripper_joint]
            pt = JointTrajectoryPoint(
                positions=[pos], time_from_start=seconds_to_duration(duration_sec)
            )
            tr.points = [pt]
            targets.append(("left_gripper", self._left_grip_cli, FollowJointTrajectory.Goal(trajectory=tr)))

        if right_ratio is not None or right_open is not None:
            ratio = float(right_ratio) if right_ratio is not None else (1.0 if right_open else 0.0)
            ratio = float(np.clip(ratio, 0.0, 1.0))
            pos = RIGHT_ARM_SPEC.gripper_closed_rad + ratio * (
                RIGHT_ARM_SPEC.gripper_open_rad - RIGHT_ARM_SPEC.gripper_closed_rad
            )
            tr = JointTrajectory()
            tr.header.stamp = sync_stamp
            tr.joint_names = [RIGHT_ARM_SPEC.gripper_joint]
            pt = JointTrajectoryPoint(
                positions=[pos], time_from_start=seconds_to_duration(duration_sec)
            )
            tr.points = [pt]
            targets.append(("right_gripper", self._right_grip_cli, FollowJointTrajectory.Goal(trajectory=tr)))

        if not targets:
            return True

        send_futs = [(name, cli.send_goal_async(goal)) for name, cli, goal in targets]
        deadline = time.monotonic() + 5.0
        while not all(f.done() for _, f in send_futs):
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if time.monotonic() > deadline:
                self.node.get_logger().error("Timed out sending gripper goals.")
                return False

        res_futs = []
        for name, f in send_futs:
            handle = f.result()
            if handle is None or not handle.accepted:
                self.node.get_logger().error(f"{name} goal rejected.")
                return False
            res_futs.append((name, handle.get_result_async()))

        deadline = time.monotonic() + duration_sec + 5.0
        while not all(f.done() for _, f in res_futs):
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if time.monotonic() > deadline:
                self.node.get_logger().error("Timed out waiting for gripper completion.")
                return False

        ok = True
        for name, f in res_futs:
            res = f.result()
            if res is None or res.result.error_code != 0:
                code = -999 if res is None else res.result.error_code
                self.node.get_logger().error(f"{name} failed with error_code={code}")
                ok = False
        return ok
