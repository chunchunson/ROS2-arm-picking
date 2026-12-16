#!/usr/bin/env python3
"""
Phase 1 Demo: 双臂左右运动一遍 + 夹爪开合一次。

流程:
  1. 等待双臂/夹爪 FollowJointTrajectory action 就绪
  2. （可选）解析 FK vs MoveIt FK 交叉校验
  3. IK 求左右张开 / 中间抬高关键帧，并做双臂合法性检查
  4. 执行: 张开夹爪 → hands_up → 左右张开 → 向中间 → 回 hands_up → 闭合夹爪
"""

from __future__ import annotations

import sys
import numpy as np
import rclpy
from rclpy.node import Node

from openarm_bimanual_traj.dual_arm_executor import DualArmExecutor
from openarm_bimanual_traj.kinematics_client import BimanualKinematicsClient
from openarm_bimanual_traj.openarm_kinematics import (
    make_transform,
    mirror_joints,
    pose_error_6d,
)
from openarm_bimanual_traj.trajectory_visualizer import PlannedPathPublisher


def run_demo(node: Node) -> int:
    executor = DualArmExecutor(node)
    kin_cli = BimanualKinematicsClient(node)
    viz = PlannedPathPublisher(node)

    if not executor.wait_for_ready(timeout_sec=20.0):
        return 1

    moveit_ok = kin_cli.wait_for_services(timeout_sec=10.0)
    if moveit_ok:
        # Cross-check analytical FK against MoveIt's URDF FK on a non-trivial pose
        q_test_r = np.array([0.35, 0.20, -0.15, 1.35, 0.10, 0.15, -0.20])
        q_test_l = mirror_joints(q_test_r)
        for side, q_test in (("left", q_test_l), ("right", q_test_r)):
            T_ana = kin_cli.analytical.fk(side, q_test, tip="ee_base")
            T_mov = kin_cli.compute_fk_moveit(side, q_test)
            if T_mov is not None:
                err = pose_error_6d(T_ana, T_mov)
                pos_mm = float(np.linalg.norm(err[:3])) * 1000.0
                rot_deg = float(np.degrees(np.linalg.norm(err[3:])))
                node.get_logger().info(
                    f"[FK Check] {side}_arm analytical vs MoveIt URDF: "
                    f"pos_err={pos_mm:.3f} mm, rot_err={rot_deg:.3f} deg"
                )
            else:
                node.get_logger().warn(f"[FK Check] /compute_fk returned None for {side}_arm")

    viz.clear_live_trails()
    viz.clear_planned_paths()

    # Define reachable symmetric keyframes in 'world' frame via IK
    q_hands_up = np.array([0.0, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0])

    # Keyframe 1: Wide ready pose (arms symmetrically spread above stations)
    T_wide_r = make_transform([0.33, -0.22, 0.46], [0.0, 0.0, 0.0])
    T_wide_l = make_transform([0.33, +0.22, 0.46], [0.0, 0.0, 0.0])
    ok_r, q_wide_r, _, _ = kin_cli.solve_ik("right", T_wide_r, q_hands_up)
    ok_l, q_wide_l, _, _ = kin_cli.solve_ik("left", T_wide_l, q_hands_up)

    # Keyframe 2: Elevated central carry pose (above central obstacle, 28 cm grasp span)
    T_high_r = make_transform([0.34, -0.14, 0.54], [0.0, 0.0, 0.0])
    T_high_l = make_transform([0.34, +0.14, 0.54], [0.0, 0.0, 0.0])
    ok_r2, q_high_r, _, _ = kin_cli.solve_ik("right", T_high_r, q_wide_r)
    ok_l2, q_high_l, _, _ = kin_cli.solve_ik("left", T_high_l, q_wide_l)

    if not (ok_r and ok_l and ok_r2 and ok_l2):
        node.get_logger().error("IK failed for Phase 1 sync test keyframes!")
        return 2

    # Validate bimanual collision safety before moving
    for label, ql, qr in (
        ("hands_up", q_hands_up, q_hands_up),
        ("wide_ready", q_wide_l, q_wide_r),
        ("center_high", q_high_l, q_high_r),
    ):
        valid, reason = kin_cli.check_bimanual_state_validity(ql, qr)
        node.get_logger().info(f"[Validity Check] {label}: valid={valid} ({reason})")
        if not valid:
            node.get_logger().error(f"Aborting: keyframe '{label}' failed validity check.")
            return 3

    node.get_logger().info("===== Left-Right + Gripper Demo START =====")

    # 左右运动一遍 + 夹爪开合一次（开→动→合）
    steps = [
        ("1. Open both grippers", lambda: executor.set_grippers(left_open=True, right_open=True)),
        ("2. Sync move -> hands_up", lambda: executor.move_to_joints_sync(q_hands_up, q_hands_up, duration_sec=2.5)),
        ("3. Sync move -> wide (left-right spread)", lambda: executor.move_to_joints_sync(q_wide_l, q_wide_r, duration_sec=2.5)),
        ("4. Sync move -> center_high", lambda: executor.move_to_joints_sync(q_high_l, q_high_r, duration_sec=2.5)),
        ("5. Sync return -> hands_up", lambda: executor.move_to_joints_sync(q_hands_up, q_hands_up, duration_sec=2.5)),
        ("6. Close both grippers", lambda: executor.set_grippers(left_open=False, right_open=False)),
    ]

    for title, action in steps:
        node.get_logger().info(f"--- {title} ---")
        if not action():
            node.get_logger().error(f"Step failed: {title}")
            return 4

    node.get_logger().info("===== Left-Right + Gripper Demo PASSED =====")
    return 0


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Node("demo_sync_test")
    code = 1
    try:
        code = run_demo(node)
    except KeyboardInterrupt:
        code = 130
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
