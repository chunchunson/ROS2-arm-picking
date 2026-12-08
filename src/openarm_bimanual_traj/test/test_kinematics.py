"""Unit tests for Phase 1 OpenArm v2.0 bimanual kinematics and trajectory primitives."""

import numpy as np

from openarm_bimanual_traj.openarm_kinematics import (
    LEFT_ARM_SPEC,
    RIGHT_ARM_SPEC,
    OpenArmV2Kinematics,
    make_transform,
    mirror_joints,
    pose_error_6d,
)


def test_mirror_symmetry_exact():
    kin = OpenArmV2Kinematics()
    q_r = np.array([0.45, 0.30, -0.25, 1.35, 0.20, 0.15, -0.35])
    q_l = mirror_joints(q_r)
    assert kin.within_limits("right", q_r)
    assert kin.within_limits("left", q_l)

    T_r = kin.fk("right", q_r, tip="grasp")
    T_l = kin.fk("left", q_l, tip="grasp")
    assert np.isclose(T_r[0, 3], T_l[0, 3], atol=1e-9)
    assert np.isclose(T_r[1, 3], -T_l[1, 3], atol=1e-9)
    assert np.isclose(T_r[2, 3], T_l[2, 3], atol=1e-9)


def test_analytical_jacobian_matches_finite_difference():
    kin = OpenArmV2Kinematics()
    eps = 1e-6
    for side, q in (
        ("right", np.array([0.3, 0.2, -0.1, 1.2, 0.15, -0.1, 0.25])),
        ("left", np.array([-0.3, -0.2, 0.1, 1.2, -0.15, 0.1, -0.25])),
    ):
        J_ana = kin.jacobian(side, q, tip="grasp")
        J_num = np.zeros((6, 7))
        for i in range(7):
            qp = q.copy()
            qm = q.copy()
            qp[i] += eps
            qm[i] -= eps
            J_num[:, i] = pose_error_6d(kin.fk(side, qm), kin.fk(side, qp)) / (2.0 * eps)
        assert np.max(np.abs(J_ana - J_num)) < 1e-7


def test_ik_dls_submillimeter_accuracy_and_symmetry():
    kin = OpenArmV2Kinematics()
    q_seed = np.array([0.0, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0])

    T_l = make_transform([0.34, +0.14, 0.50], [0.0, 0.0, 0.0])
    T_r = make_transform([0.34, -0.14, 0.50], [0.0, 0.0, 0.0])

    ok_l, ql, perr_l, rerr_l = kin.ik_dls("left", T_l, q_seed)
    ok_r, qr, perr_r, rerr_r = kin.ik_dls("right", T_r, q_seed)

    assert ok_l and ok_r
    assert perr_l < 5e-4 and perr_r < 5e-4
    assert rerr_l < 3e-3 and rerr_r < 3e-3
    assert kin.within_limits("left", ql)
    assert kin.within_limits("right", qr)
    assert np.allclose(ql, mirror_joints(qr), atol=1e-3)


def test_self_collision_clearance_detects_cross_arms():
    kin = OpenArmV2Kinematics()
    q_up = np.array([0.0, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0])
    clr_safe, _ = kin.check_self_collision_clearance(q_up, q_up)
    assert clr_safe > 0.04  # comfortably clear

    # Drive both hands to the exact same centerline point with natural inward yaw -> must detect collision
    T_same_l = make_transform([0.35, 0.0, 0.48], [0.0, 0.0, -0.7])
    T_same_r = make_transform([0.35, 0.0, 0.48], [0.0, 0.0, +0.7])
    ok_l, ql, _, _ = kin.ik_dls("left", T_same_l, q_up)
    ok_r, qr, _, _ = kin.ik_dls("right", T_same_r, q_up)
    assert ok_l and ok_r
    clr_hit, pair = kin.check_self_collision_clearance(ql, qr)
    assert clr_hit < 0.0, f"Expected collision when hands overlap, got {clr_hit} ({pair})"


def test_gripper_limits_are_mirrored():
    assert LEFT_ARM_SPEC.gripper_open_rad > 0.0
    assert RIGHT_ARM_SPEC.gripper_open_rad < 0.0
    assert np.isclose(LEFT_ARM_SPEC.gripper_open_rad, -RIGHT_ARM_SPEC.gripper_open_rad)
