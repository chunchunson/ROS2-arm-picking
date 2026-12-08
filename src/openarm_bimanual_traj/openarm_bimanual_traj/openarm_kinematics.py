#!/usr/bin/env python3
"""
Exact analytical kinematics, Jacobian, continuity-aware Damped-Least-Squares IK,
and capsule-based self-collision clearance model for OpenArm v2.0 bimanual robot.

All parameters match:
  - openarm_description/presets/v2/default_bimanual.yaml
  - openarm_description/assets/body/v2.0/config/struct/reference_points.yaml
  - openarm_description/assets/arm/openarm_v2.0/config/joint/{joint_origins,joint_axes,joint_limits}.yaml
  - openarm_description/assets/end_effector/pinch_gripper/config/struct/reference_points.yaml
  - openarm_bimanual_moveit_config/config/openarm_v2.0/joint_limits.yaml

Root frame is 'world'. Pure NumPy/SciPy (no ROS runtime required for unit tests).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.spatial.transform import Rotation


def make_transform(
    xyz: Sequence[float],
    rpy: Sequence[float] = (0.0, 0.0, 0.0),
) -> np.ndarray:
    """Create a 4x4 homogeneous transform matrix from xyz and extrinsic XYZ (URDF rpy)."""
    T = np.eye(4, dtype=float)
    T[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    T[:3, 3] = np.asarray(xyz, dtype=float)
    return T


def axis_angle_transform(axis: np.ndarray, angle: float) -> np.ndarray:
    """Create a 4x4 pure rotation matrix around unit axis by angle [rad]."""
    T = np.eye(4, dtype=float)
    if abs(angle) > 1e-12:
        T[:3, :3] = Rotation.from_rotvec(axis * angle).as_matrix()
    return T


def pose_to_matrix(xyz: Sequence[float], quat_xyzw: Sequence[float]) -> np.ndarray:
    """Convert position [x,y,z] + quaternion [x,y,z,w] to 4x4 transform."""
    T = np.eye(4, dtype=float)
    T[:3, :3] = Rotation.from_quat(quat_xyzw).as_matrix()
    T[:3, 3] = np.asarray(xyz, dtype=float)
    return T


def matrix_to_pose(T: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Convert 4x4 transform to (xyz[3], quat_xyzw[4])."""
    xyz = T[:3, 3].copy()
    quat_xyzw = Rotation.from_matrix(T[:3, :3]).as_quat()
    return xyz, quat_xyzw


def pose_error_6d(T_current: np.ndarray, T_target: np.ndarray) -> np.ndarray:
    """Compute 6D spatial error [dp_world(3), dtheta_world(3)] from T_current to T_target."""
    dp = T_target[:3, 3] - T_current[:3, 3]
    R_err = T_target[:3, :3] @ T_current[:3, :3].T
    dtheta = Rotation.from_matrix(R_err).as_rotvec()
    return np.concatenate([dp, dtheta])


def segment_to_segment_distance(
    p1: np.ndarray, p2: np.ndarray, q1: np.ndarray, q2: np.ndarray
) -> float:
    """Exact minimum Euclidean distance between 3D line segments [p1, p2] and [q1, q2]."""
    u = p2 - p1
    v = q2 - q1
    w = p1 - q1
    a = float(np.dot(u, u))
    b = float(np.dot(u, v))
    c = float(np.dot(v, v))
    d = float(np.dot(u, w))
    e = float(np.dot(v, w))
    D = a * c - b * b
    eps = 1e-9

    if D < eps:
        sN = 0.0
        sD = 1.0
        tN = e
        tD = c
    else:
        sN = b * e - c * d
        tN = a * e - b * d
        sD = D
        tD = D
        if sN < 0.0:
            sN = 0.0
            tN = e
            tD = c
        elif sN > sD:
            sN = sD
            tN = e + b
            tD = c

    if tN < 0.0:
        tN = 0.0
        if -d < 0.0:
            sN = 0.0
        elif -d > a:
            sN = sD
        else:
            sN = -d
            sD = a
    elif tN > tD:
        tN = tD
        if (-d + b) < 0.0:
            sN = 0.0
        elif (-d + b) > a:
            sN = sD
        else:
            sN = -d + b
            sD = a

    sc = 0.0 if abs(sN) < eps else sN / sD
    tc = 0.0 if abs(tN) < eps else tN / tD
    diff = w + sc * u - tc * v
    return float(np.linalg.norm(diff))


@dataclass(frozen=True)
class ArmSpec:
    """Kinematic specification for one 7-DOF OpenArm v2.0 arm in 'world' frame."""

    side: str
    base_link: str
    ee_link: str
    planning_group: str
    joint_names: Tuple[str, ...]
    gripper_joint: str
    gripper_open_rad: float
    gripper_closed_rad: float
    mount_T: np.ndarray
    joint_origins: Tuple[np.ndarray, ...]  # 7 x (4,4)
    joint_axes: Tuple[np.ndarray, ...]  # 7 x (3,)
    lower_limits: np.ndarray  # (7,)
    upper_limits: np.ndarray  # (7,)
    max_velocity: np.ndarray  # (7,)
    max_acceleration: np.ndarray  # (7,)
    ee_to_grasp_T: np.ndarray  # (4,4)


# Shared OpenArm v2.0 kinematic constants
_MAX_VEL = np.array([16.754666, 16.754666, 5.445426, 5.445426, 20.943946, 20.943946, 20.943946])
_MAX_ACC = np.array([5.0, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0])

# pinch_gripper base_frame_shift (x=0.0205, pitch=+pi/2) composed with grasp_frame (x=0.138, z=-0.02193)
_T_EE_BASE_TO_GRASP = make_transform([0.0205, 0.0, 0.0], [0.0, math.pi / 2.0, 0.0]) @ make_transform(
    [0.138, 0.0, -0.02193], [0.0, 0.0, 0.0]
)

RIGHT_ARM_SPEC = ArmSpec(
    side="right",
    base_link="openarm_right_base_link",
    ee_link="openarm_right_ee_base_link",
    planning_group="right_arm",
    joint_names=tuple(f"openarm_right_joint{i}" for i in range(1, 8)),
    gripper_joint="openarm_right_finger_joint1",
    gripper_open_rad=-0.60,
    gripper_closed_rad=0.0,
    mount_T=make_transform([0.0, -0.030, 0.697]),
    joint_origins=(
        make_transform([0.0, -0.0625, 0.0]),
        make_transform([0.0, -0.0600, 0.0]),
        make_transform([0.0, 0.0, -0.06625]),
        make_transform([0.0, 0.0, -0.15375]),
        make_transform([0.0, 0.0, -0.0955]),
        make_transform([0.0, 0.0, -0.1205]),
        make_transform([0.0, 0.0, 0.0]),
    ),
    joint_axes=(
        np.array([0.0, -1.0, 0.0]),
        np.array([-1.0, 0.0, 0.0]),
        np.array([0.0, 0.0, -1.0]),
        np.array([0.0, -1.0, 0.0]),
        np.array([0.0, 0.0, -1.0]),
        np.array([0.0, 1.0, 0.0]),
        np.array([1.0, 0.0, 0.0]),
    ),
    lower_limits=np.array([-1.3963, -0.17453, -1.5708, 0.0, -1.5708, -0.7854, -1.5708]),
    upper_limits=np.array([3.4907, 3.3161, 1.5708, 2.4435, 1.5708, 0.7854, 1.5708]),
    max_velocity=_MAX_VEL.copy(),
    max_acceleration=_MAX_ACC.copy(),
    ee_to_grasp_T=_T_EE_BASE_TO_GRASP.copy(),
)

LEFT_ARM_SPEC = ArmSpec(
    side="left",
    base_link="openarm_left_base_link",
    ee_link="openarm_left_ee_base_link",
    planning_group="left_arm",
    joint_names=tuple(f"openarm_left_joint{i}" for i in range(1, 8)),
    gripper_joint="openarm_left_finger_joint1",
    gripper_open_rad=0.60,
    gripper_closed_rad=0.0,
    mount_T=make_transform([0.0, 0.030, 0.697]),
    joint_origins=(
        make_transform([0.0, 0.0625, 0.0]),
        make_transform([0.0, 0.0600, 0.0]),
        make_transform([0.0, 0.0, -0.06625]),
        make_transform([0.0, 0.0, -0.15375]),
        make_transform([0.0, 0.0, -0.0955]),
        make_transform([0.0, 0.0, -0.1205]),
        make_transform([0.0, 0.0, 0.0]),
    ),
    # Joints 1,2,3,5,6,7 are Y-reflected (axis y *= -1, limit sign mirrored); joint 4 is NOT reflected.
    joint_axes=(
        np.array([0.0, 1.0, 0.0]),
        np.array([-1.0, 0.0, 0.0]),
        np.array([0.0, 0.0, -1.0]),
        np.array([0.0, -1.0, 0.0]),
        np.array([0.0, 0.0, -1.0]),
        np.array([0.0, -1.0, 0.0]),
        np.array([1.0, 0.0, 0.0]),
    ),
    lower_limits=np.array([-3.4907, -3.3161, -1.5708, 0.0, -1.5708, -0.7854, -1.5708]),
    upper_limits=np.array([1.3963, 0.17453, 1.5708, 2.4435, 1.5708, 0.7854, 1.5708]),
    max_velocity=_MAX_VEL.copy(),
    max_acceleration=_MAX_ACC.copy(),
    ee_to_grasp_T=_T_EE_BASE_TO_GRASP.copy(),
)

# Sign vector for exact Y-plane mirror between right arm and left arm joints
MIRROR_SIGN = np.array([-1.0, -1.0, -1.0, 1.0, -1.0, -1.0, -1.0])


def mirror_joints(q: Sequence[float]) -> np.ndarray:
    """Mirror a 7-DOF joint vector across the XZ plane (left <-> right)."""
    return np.asarray(q, dtype=float) * MIRROR_SIGN


class OpenArmV2Kinematics:
    """Analytical FK, Jacobian, continuous DLS IK, and capsule self-collision checker."""

    # Conservative link capsule radii [m] for fast analytical self-collision clearance
    UPPER_ARM_RADIUS = 0.045
    FOREARM_RADIUS = 0.038
    HAND_RADIUS = 0.038
    TORSO_RADIUS = 0.060

    def __init__(self) -> None:
        self.specs: Dict[str, ArmSpec] = {
            "left": LEFT_ARM_SPEC,
            "right": RIGHT_ARM_SPEC,
        }

    def get_spec(self, side: str) -> ArmSpec:
        if side not in self.specs:
            raise ValueError(f"Unknown arm side '{side}', expected 'left' or 'right'.")
        return self.specs[side]

    def fk_all_frames(
        self, side: str, q: Sequence[float]
    ) -> Tuple[List[np.ndarray], np.ndarray, np.ndarray]:
        """
        Compute world-frame transforms for all 7 joint frames, ee_base_link, and grasp_frame.

        Returns:
            (joint_frames[7], T_world_ee_base, T_world_grasp)
        """
        spec = self.get_spec(side)
        q_arr = np.asarray(q, dtype=float)
        if q_arr.shape != (7,):
            raise ValueError(f"Expected 7 joint angles, got shape {q_arr.shape}")

        T = spec.mount_T.copy()
        joint_frames: List[np.ndarray] = []
        for i in range(7):
            T = T @ spec.joint_origins[i] @ axis_angle_transform(spec.joint_axes[i], float(q_arr[i]))
            joint_frames.append(T.copy())

        T_ee_base = joint_frames[-1]
        T_grasp = T_ee_base @ spec.ee_to_grasp_T
        return joint_frames, T_ee_base, T_grasp

    def fk(self, side: str, q: Sequence[float], tip: str = "grasp") -> np.ndarray:
        """Forward kinematics in 'world' frame for tip in {'ee_base', 'grasp'}."""
        _, T_ee_base, T_grasp = self.fk_all_frames(side, q)
        if tip == "ee_base":
            return T_ee_base
        if tip == "grasp":
            return T_grasp
        raise ValueError(f"Unknown tip '{tip}', expected 'ee_base' or 'grasp'.")

    def jacobian(self, side: str, q: Sequence[float], tip: str = "grasp") -> np.ndarray:
        """Exact 6x7 geometric Jacobian in 'world' frame: [v_world(3); omega_world(3)]."""
        spec = self.get_spec(side)
        joint_frames, T_ee_base, T_grasp = self.fk_all_frames(side, q)
        p_tip = T_grasp[:3, 3] if tip == "grasp" else T_ee_base[:3, 3]

        J = np.zeros((6, 7), dtype=float)
        for i in range(7):
            T_i = joint_frames[i]
            p_i = T_i[:3, 3]
            z_i = T_i[:3, :3] @ spec.joint_axes[i]
            J[:3, i] = np.cross(z_i, p_tip - p_i)
            J[3:, i] = z_i
        return J

    def within_limits(self, side: str, q: Sequence[float], margin: float = 0.0) -> bool:
        spec = self.get_spec(side)
        q_arr = np.asarray(q, dtype=float)
        return bool(
            np.all(q_arr >= spec.lower_limits + margin)
            and np.all(q_arr <= spec.upper_limits - margin)
        )

    def clamp_to_limits(self, side: str, q: Sequence[float], margin: float = 0.01) -> np.ndarray:
        spec = self.get_spec(side)
        return np.clip(
            np.asarray(q, dtype=float),
            spec.lower_limits + margin,
            spec.upper_limits - margin,
        )

    def ik_dls(
        self,
        side: str,
        T_target: np.ndarray,
        q_seed: Sequence[float],
        tip: str = "grasp",
        pos_tol: float = 5e-4,
        rot_tol: float = 3e-3,
        max_iters: int = 120,
        damping: float = 0.04,
        nullspace_gain: float = 0.08,
        q_nominal: Optional[Sequence[float]] = None,
        limit_margin: float = 0.02,
    ) -> Tuple[bool, np.ndarray, float, float]:
        """
        Continuity-aware 7-DOF Damped Least-Squares IK with null-space regularization.

        Keeps the redundant 7th DOF smooth by pulling in the Jacobian null space toward
        `q_nominal` (defaults to `q_seed`) and away from joint limits.

        Returns:
            (success, q_sol, pos_err_m, rot_err_rad)
        """
        spec = self.get_spec(side)
        q = self.clamp_to_limits(side, q_seed, margin=limit_margin)
        q_ref = (
            np.asarray(q_nominal, dtype=float)
            if q_nominal is not None
            else np.asarray(q_seed, dtype=float)
        )
        q_mid = 0.5 * (spec.lower_limits + spec.upper_limits)
        q_span = np.maximum(spec.upper_limits - spec.lower_limits, 1e-3)
        eye6 = np.eye(6, dtype=float)
        eye7 = np.eye(7, dtype=float)

        best_q = q.copy()
        best_cost = float("inf")
        best_perr = float("inf")
        best_rerr = float("inf")

        for _ in range(max_iters):
            T_cur = self.fk(side, q, tip=tip)
            err = pose_error_6d(T_cur, T_target)
            pos_err = float(np.linalg.norm(err[:3]))
            rot_err = float(np.linalg.norm(err[3:]))
            cost = pos_err + 0.1 * rot_err
            if cost < best_cost:
                best_cost = cost
                best_q = q.copy()
                best_perr = pos_err
                best_rerr = rot_err

            if pos_err <= pos_tol and rot_err <= rot_tol:
                return True, q, pos_err, rot_err

            J = self.jacobian(side, q, tip=tip)
            # Adaptive damping grows slightly when error is large for smooth stability
            lam = damping + 0.15 * min(pos_err, 0.2)
            JJT = J @ J.T + (lam * lam) * eye6
            J_pinv = J.T @ np.linalg.solve(JJT, eye6)

            # Cap step error magnitude so Newton iterations stay well-conditioned
            step_err = err.copy()
            if pos_err > 0.08:
                step_err[:3] *= 0.08 / pos_err
            if rot_err > 0.35:
                step_err[3:] *= 0.35 / rot_err

            dq_task = J_pinv @ step_err

            # Null-space objective: stay near q_ref (smoothness) + gently avoid joint limits
            grad_ref = q_ref - q
            grad_mid = -0.15 * (q - q_mid) / (q_span * q_span)
            N = eye7 - J_pinv @ J
            dq_null = nullspace_gain * (N @ (grad_ref + grad_mid))

            dq = dq_task + dq_null
            max_step = float(np.max(np.abs(dq)))
            if max_step > 0.25:
                dq *= 0.25 / max_step

            q = self.clamp_to_limits(side, q + dq, margin=limit_margin)

        T_cur = self.fk(side, best_q, tip=tip)
        err = pose_error_6d(T_cur, T_target)
        best_perr = float(np.linalg.norm(err[:3]))
        best_rerr = float(np.linalg.norm(err[3:]))
        ok = best_perr <= pos_tol * 2.0 and best_rerr <= rot_tol * 2.0
        return ok, best_q, best_perr, best_rerr

    def arm_capsules(self, side: str, q: Sequence[float]) -> List[Tuple[str, np.ndarray, np.ndarray, float]]:
        """Return 3 link capsules (name, p1, p2, radius) in 'world' frame for an arm."""
        joint_frames, T_ee, T_grasp = self.fk_all_frames(side, q)
        p_shoulder = joint_frames[1][:3, 3]
        p_elbow = joint_frames[3][:3, 3]
        p_wrist = joint_frames[5][:3, 3]
        p_grasp = T_grasp[:3, 3]
        return [
            (f"{side}_upper_arm", p_shoulder, p_elbow, self.UPPER_ARM_RADIUS),
            (f"{side}_forearm", p_elbow, p_wrist, self.FOREARM_RADIUS),
            (f"{side}_hand", p_wrist, p_grasp, self.HAND_RADIUS),
        ]

    def check_self_collision_clearance(
        self, q_left: Sequence[float], q_right: Sequence[float]
    ) -> Tuple[float, Tuple[str, str]]:
        """
        Compute minimum surface-to-surface clearance [m] between:
          - Left arm capsules vs. Right arm capsules
          - Left/Right forearm & hand capsules vs. Torso pedestal capsule

        Returns:
            (min_clearance_m, (link_a, link_b))
            Negative value indicates capsule penetration.
        """
        left_caps = self.arm_capsules("left", q_left)
        right_caps = self.arm_capsules("right", q_right)
        torso_cap = (
            "torso",
            np.array([0.0, 0.0, 0.05]),
            np.array([0.0, 0.0, 0.68]),
            self.TORSO_RADIUS,
        )

        min_clear = float("inf")
        closest_pair = ("none", "none")

        # Left vs Right arm capsules
        for name_l, p1, p2, r_l in left_caps:
            for name_r, q1, q2, r_r in right_caps:
                dist = segment_to_segment_distance(p1, p2, q1, q2) - (r_l + r_r)
                if dist < min_clear:
                    min_clear = dist
                    closest_pair = (name_l, name_r)

        # Forearm & hand vs torso pedestal
        _, t1, t2, r_t = torso_cap
        for caps in (left_caps, right_caps):
            for name, p1, p2, r_c in caps[1:]:  # skip upper arm which mounts near torso
                dist = segment_to_segment_distance(p1, p2, t1, t2) - (r_c + r_t)
                if dist < min_clear:
                    min_clear = dist
                    closest_pair = (name, "torso")

        return min_clear, closest_pair
