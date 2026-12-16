#!/usr/bin/env python3
"""
OpenArm v2.0 运动控制「四关手撕实战练习」(Hand-Coding Lab)
=============================================================

目标：从零亲手写出机器人运动控制最核心的 4 段代码（共 ~50 行），
每写完一关即可运行自动批改，全部通过后可以直接驱动 RViz 里的 OpenArm 双臂动起来！

用法（在工作空间根目录运行）：
  1. 逐关自测（写完哪关测哪关）：
     python3 practice/handcode_lab.py --step 1
     python3 practice/handcode_lab.py --step 2
     python3 practice/handcode_lab.py --step 3
     python3 practice/handcode_lab.py --step 4

  2. 一次性批改全部 4 关 + 生成收敛与曲线图：
     python3 practice/handcode_lab.py --plot

  3. 先看标准答案跑出来的效果与曲线图（不修改你的代码）：
     python3 practice/handcode_lab.py --ref --plot

  4. 全部通关后，把你自己手撕的 IK + 五次多项式发到 RViz 仿真执行！
     （先在另一个终端启动: ros2 launch openarm_bimanual_traj bimanual_demo.launch.py）
     source /opt/ros/humble/setup.bash && source install/setup.bash
     python3 practice/handcode_lab.py --ros
"""

from __future__ import annotations

import argparse
import os
import sys
from typing import List, Tuple

import numpy as np
from scipy.spatial.transform import Rotation

# 允许不编译/不 source ROS 直接导入工作空间里的运动学常数与标准答案
_WS_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(_WS_ROOT, "src", "openarm_bimanual_traj"))

from openarm_bimanual_traj.openarm_kinematics import (  # noqa: E402
    OpenArmV2Kinematics,
    RIGHT_ARM_SPEC,
    axis_angle_transform,
    make_transform,
    mirror_joints,
    pose_error_6d,
)

# =============================================================================
# 第 1 关：手撕正运动学 FK（约 8 行）
# =============================================================================
def my_fk_right(q: np.ndarray) -> Tuple[List[np.ndarray], np.ndarray]:
    """
    输入:
        q: shape (7,) 的右臂关节角 [rad]
    返回:
        joint_frames: 长度为 7 的列表，每个元素是 4x4 齐次矩阵 T_world_joint_i
        T_grasp:      4x4 齐次矩阵，右臂指尖抓点在 world 坐标系下的位姿

    可用的现成常数（来自 RIGHT_ARM_SPEC）：
        RIGHT_ARM_SPEC.mount_T          # 4x4, world -> 右臂基座
        RIGHT_ARM_SPEC.joint_origins[i] # 4x4, 第 i 个关节的固定安装偏移 (i=0..6)
        RIGHT_ARM_SPEC.joint_axes[i]    # (3,), 第 i 个关节的旋转轴单位向量
        RIGHT_ARM_SPEC.ee_to_grasp_T    # 4x4, link7(ee_base) -> 指尖抓点 grasp_frame
    可用的现成函数：
        axis_angle_transform(axis, angle) -> 4x4 纯旋转矩阵
    """
    # [第 1 关示范解答]
    # 1) 起点：从 world 坐标系走到右臂安装基座 (x=0, y=-0.030, z=0.697)
    #    必须 .copy()，避免后续改动污染全局常量 RIGHT_ARM_SPEC.mount_T
    T = RIGHT_ARM_SPEC.mount_T.copy()
    joint_frames: List[np.ndarray] = []

    # 2) 沿机械臂串联 7 个关节：每次先做固定安装偏移，再绕该关节轴转 q[i]
    for i in range(7):
        T_origin = RIGHT_ARM_SPEC.joint_origins[i]
        T_rot = axis_angle_transform(RIGHT_ARM_SPEC.joint_axes[i], float(q[i]))
        T = T @ T_origin @ T_rot
        # 存下当前关节坐标系在 world 下的 4x4 矩阵（同样要 .copy()，防止引用被覆盖）
        joint_frames.append(T.copy())

    # 3) 从第 7 关节末端 (ee_base_link) 再走一段固定偏移，到达夹爪指尖抓点
    T_grasp = T @ RIGHT_ARM_SPEC.ee_to_grasp_T
    return joint_frames, T_grasp


# =============================================================================
# 第 2 关：手撕 6x7 几何雅可比矩阵 J(q)（约 8 行）
# =============================================================================
def my_jacobian_right(q: np.ndarray) -> np.ndarray:
    """
    输入:
        q: shape (7,) 右臂关节角 [rad]
    返回:
        J: shape (6, 7) 几何雅可比矩阵（在 world 坐标系下）
           前 3 行是线速度雅可比 J_v，后 3 行是角速度雅可比 J_w

    核心公式（旋转关节 i）：
        p_i = T_i[:3, 3]                                # 第 i 个关节原点在 world 下的位置
        z_i = T_i[:3, :3] @ RIGHT_ARM_SPEC.joint_axes[i] # 第 i 个关节旋转轴在 world 下的方向
        J[:3, i] = np.cross(z_i, p_tip - p_i)           # 叉乘得到末端线速度方向
        J[3:, i] = z_i                                  # 角速度就是绕 z_i 旋转
    """
    # [第 2 关示范解答]
    # 1) 先用第 1 关的正运动学，一次性拿到 7 个关节的位姿矩阵和指尖抓点位姿
    joint_frames, T_grasp = my_fk_right(q)
    p_tip = T_grasp[:3, 3]

    # 2) 初始化 6x7 雅可比矩阵：前 3 行对应线速度 [vx, vy, vz]，后 3 行对应角速度 [wx, wy, wz]
    J = np.zeros((6, 7), dtype=float)

    # 3) 逐列填充：第 i 列表示“仅第 i 个关节以 1 rad/s 转动时，末端产生的 6D 速度”
    for i in range(7):
        T_i = joint_frames[i]
        p_i = T_i[:3, 3]                                  # 关节 i 原点在 world 下的位置
        z_i = T_i[:3, :3] @ RIGHT_ARM_SPEC.joint_axes[i]  # 关节 i 局部转轴转到 world 坐标系
        J[:3, i] = np.cross(z_i, p_tip - p_i)             # 线速度 v = ω × r
        J[3:, i] = z_i                                    # 角速度 ω = z_i

    return J


# =============================================================================
# 第 3 关：手撕 7-DOF 阻尼最小二乘逆运动学 + 零空间正则化 (DLS IK)（约 20 行）
# =============================================================================
def my_ik_dls_right(
    T_target: np.ndarray,
    q_seed: np.ndarray,
    damping: float = 0.04,
    null_gain: float = 0.08,
    max_iters: int = 120,
) -> Tuple[bool, np.ndarray, List[float]]:
    # [第 3 关示范解答]
    q = np.clip(
        np.asarray(q_seed, dtype=float),
        RIGHT_ARM_SPEC.lower_limits + 0.02,
        RIGHT_ARM_SPEC.upper_limits - 0.02,
    )
    q_ref = np.asarray(q_seed,dtype=float)
    hist:List[float]=[]
    for _ in range(max_iters):
        _,T_cur = my_fk_right(q)
        err = pose_error_6d(T_cur,T_target)
        pos_err = float(np.linalg.norm(err[:3]))
        rot_err = float(np.linalg.norm(err[3:]))
        hist.append(pos_err * 1000.0)
        if pos_err < 5e-4 and rot_err < 3e-3:
            return True, q, hist
        J = my_jacobian_right(q)
        J_pinv = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(6), np.eye(6))
        dq_task = J_pinv @ err
        dq_null = null_gain * ((np.eye(7) - J_pinv @ J) @ (q_ref - q))
        dq = dq_task + dq_null
        m = float(np.max(np.abs(dq)))
        if m > 0.25:
            dq *= 0.25 / m
        q = np.clip(q + dq, RIGHT_ARM_SPEC.lower_limits + 0.02, RIGHT_ARM_SPEC.upper_limits - 0.02)
    """
    输入:
        T_target: 4x4 目标抓点位姿（world 坐标系）
        q_seed:   (7,) 初始种子关节角
    返回:
        (success, q_sol, pos_err_history_mm)
        - success: 位置误差 < 0.5 mm 且姿态误差 < 0.003 rad
        - q_sol:   (7,) 求解得到的关节角（必须满足 RIGHT_ARM_SPEC 上下限）
        - pos_err_history_mm: 每步迭代的位置误差列表（单位 mm，用来画收敛曲线）

    核心步骤（每轮迭代）：
      1. 用 my_fk_right(q) 算当前位姿 T_cur
      2. 用 pose_error_6d(T_cur, T_target) 算 6D 误差 e = [dp(3), dtheta(3)]
         若 norm(dp) < 5e-4 且 norm(dtheta) < 3e-3 则收敛返回！
      3. 用 my_jacobian_right(q) 算 6x7 雅可比 J
      4. 阻尼伪逆：J_pinv = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(6), np.eye(6))
      5. 主任务步长：dq_task = J_pinv @ e
      6. 零空间步长：N = np.eye(7) - J_pinv @ J
                    dq_null = null_gain * (N @ (q_seed - q))
      7. 限幅更新：q = np.clip(q + dq_task + dq_null, lower + 0.02, upper - 0.02)
    """
    # TODO [第 3 关]: 实现上面的 DLS + Null-Space 迭代循环！
    raise NotImplementedError("请先完成第 3 关: my_ik_dls_right(T_target, q_seed)")


# =============================================================================
# 第 4 关：手撕五次多项式最小加加速度轨迹 (Minimum-Jerk)（约 10 行）
# =============================================================================
def my_quintic_trajectory(
    q0: np.ndarray,
    q1: np.ndarray,
    duration: float = 2.5,
    num_samples: int = 60,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    输入:
        q0, q1:      (7,) 起始与目标关节角
        duration:    总时长 T [s]
        num_samples: 采样点数 N
    返回:
        (times[N], pos[N,7], vel[N,7], acc[N,7])

    核心公式（令归一化时间 tau = t / T ∈ [0, 1]）：
        s(tau)   = 10*tau^3 - 15*tau^4 + 6*tau^5
        ds/dt    = (30*tau^2 - 60*tau^3 + 30*tau^4) / T
        d²s/dt²  = (60*tau   - 180*tau^2 + 120*tau^3) / T^2

        pos = q0 + s * (q1 - q0)
        vel = ds * (q1 - q0)
        acc = dds * (q1 - q0)
    """
    # TODO [第 4 关]: 实现五次多项式轨迹生成！
    raise NotImplementedError("请先完成第 4 关: my_quintic_trajectory(q0, q1, ...)")


# =============================================================================
# 以下为自动批改、画图与 RViz 联动代码（不需要修改）
# =============================================================================
def _ref_fk_right(q: np.ndarray) -> Tuple[List[np.ndarray], np.ndarray]:
    kin = OpenArmV2Kinematics()
    frames, _, T_grasp = kin.fk_all_frames("right", q)
    return frames, T_grasp


def _ref_jacobian_right(q: np.ndarray) -> np.ndarray:
    return OpenArmV2Kinematics().jacobian("right", q, tip="grasp")


def _ref_ik_dls_right(
    T_target: np.ndarray,
    q_seed: np.ndarray,
    damping: float = 0.04,
    null_gain: float = 0.08,
    max_iters: int = 120,
) -> Tuple[bool, np.ndarray, List[float]]:
    q = np.clip(
        np.asarray(q_seed, dtype=float),
        RIGHT_ARM_SPEC.lower_limits + 0.02,
        RIGHT_ARM_SPEC.upper_limits - 0.02,
    )
    q_ref = np.asarray(q_seed, dtype=float)
    eye6 = np.eye(6)
    eye7 = np.eye(7)
    hist: List[float] = []
    for _ in range(max_iters):
        _, T_cur = _ref_fk_right(q)
        err = pose_error_6d(T_cur, T_target)
        pos_err = float(np.linalg.norm(err[:3]))
        rot_err = float(np.linalg.norm(err[3:]))
        hist.append(pos_err * 1000.0)
        if pos_err < 5e-4 and rot_err < 3e-3:
            return True, q, hist
        J = _ref_jacobian_right(q)
        J_pinv = J.T @ np.linalg.solve(J @ J.T + (damping * damping) * eye6, eye6)
        step_err = err.copy()
        if pos_err > 0.08:
            step_err[:3] *= 0.08 / pos_err
        if rot_err > 0.35:
            step_err[3:] *= 0.35 / rot_err
        dq_task = J_pinv @ step_err
        dq_null = null_gain * ((eye7 - J_pinv @ J) @ (q_ref - q))
        dq = dq_task + dq_null
        m = float(np.max(np.abs(dq)))
        if m > 0.25:
            dq *= 0.25 / m
        q = np.clip(q + dq, RIGHT_ARM_SPEC.lower_limits + 0.02, RIGHT_ARM_SPEC.upper_limits - 0.02)
    _, T_cur = _ref_fk_right(q)
    err = pose_error_6d(T_cur, T_target)
    return (np.linalg.norm(err[:3]) < 1e-3 and np.linalg.norm(err[3:]) < 6e-3), q, hist


def _ref_quintic(q0: np.ndarray, q1: np.ndarray, duration: float = 2.5, num_samples: int = 60):
    q0 = np.asarray(q0, dtype=float)
    q1 = np.asarray(q1, dtype=float)
    dq = q1 - q0
    times = np.linspace(0.0, duration, num_samples)
    tau = times / duration
    s = 10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5
    ds = (30.0 * tau**2 - 60.0 * tau**3 + 30.0 * tau**4) / duration
    dds = (60.0 * tau - 180.0 * tau**2 + 120.0 * tau**3) / (duration * duration)
    return times, q0[None, :] + s[:, None] * dq[None, :], ds[:, None] * dq[None, :], dds[:, None] * dq[None, :]


def run_checks(use_ref: bool, step: int, make_plot: bool, run_ros: bool) -> int:
    fk_fn = _ref_fk_right if use_ref else my_fk_right
    jac_fn = _ref_jacobian_right if use_ref else my_jacobian_right
    ik_fn = _ref_ik_dls_right if use_ref else my_ik_dls_right
    quintic_fn = _ref_quintic if use_ref else my_quintic_trajectory

    kin_ref = OpenArmV2Kinematics()
    q_test = np.array([0.35, 0.22, -0.18, 1.35, 0.12, 0.15, -0.25])
    q_seed = np.array([0.0, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0])
    T_target = make_transform([0.34, -0.16, 0.52], [0.0, 0.0, 0.0])

    mode_tag = "【参考答案演示模式 --ref】" if use_ref else "【你的手撕代码批改模式】"
    print(f"\n================ OpenArm 运动控制手撕实验 {mode_tag} ================\n")

    ik_hist: List[float] = []
    q_ik_sol = q_seed.copy()
    traj_bundle = None
    all_passed = True

    def should_run(k: int) -> bool:
        return step == 0 or step == k

    # ---- Step 1: FK ----
    if should_run(1):
        try:
            frames, T_g = fk_fn(q_test)
            frames_ref, _, T_g_ref = kin_ref.fk_all_frames("right", q_test)
            assert len(frames) == 7, f"joint_frames 长度应为 7，当前为 {len(frames)}"
            err_mat = float(np.max(np.abs(T_g - T_g_ref)))
            if err_mat < 1e-6:
                print(f"[PASS] 第 1 关 FK 正运动学通过！最大矩阵误差 = {err_mat:.2e}")
                print(f"       测试抓点位置 world xyz = {np.round(T_g[:3, 3], 4)} m")
            else:
                print(f"[FAIL] 第 1 关 FK 误差过大: max_diff = {err_mat:.4e} (需 < 1e-6)")
                print(f"       你的 xyz = {np.round(T_g[:3, 3], 4)}, 标准 xyz = {np.round(T_g_ref[:3, 3], 4)}")
                all_passed = False
        except NotImplementedError as e:
            print(f"[TODO] {e}")
            all_passed = False

    # ---- Step 2: Jacobian ----
    if should_run(2):
        try:
            J = jac_fn(q_test)
            J_ref = kin_ref.jacobian("right", q_test, tip="grasp")
            assert J.shape == (6, 7), f"J 形状应为 (6, 7)，当前为 {J.shape}"
            diff = float(np.max(np.abs(J - J_ref)))
            if diff < 1e-6:
                print(f"[PASS] 第 2 关 几何雅可比通过！最大元素误差 = {diff:.2e}")
            else:
                print(f"[FAIL] 第 2 关 雅可比误差过大: max_diff = {diff:.4e} (需 < 1e-6)")
                print("       提示：检查 z_i = T_i[:3, :3] @ axis 是否漏乘旋转矩阵，或叉乘顺序是否为 cross(z_i, p_tip - p_i)")
                all_passed = False
        except NotImplementedError as e:
            print(f"[TODO] {e}")
            all_passed = False

    # ---- Step 3: DLS IK + Null-space ----
    if should_run(3):
        try:
            ok, q_sol, hist = ik_fn(T_target, q_seed)
            ik_hist = hist
            q_ik_sol = q_sol
            T_reached = kin_ref.fk("right", q_sol, tip="grasp")
            err = pose_error_6d(T_reached, T_target)
            pos_mm = float(np.linalg.norm(err[:3])) * 1000.0
            rot_deg = float(np.degrees(np.linalg.norm(err[3:])))
            in_lim = kin_ref.within_limits("right", q_sol)
            if ok and in_lim and pos_mm < 0.5 and rot_deg < 0.25:
                print(
                    f"[PASS] 第 3 关 7-DOF DLS 逆解通过！迭代 {len(hist)} 步收敛："
                    f"位置误差 = {pos_mm:.3f} mm, 姿态误差 = {rot_deg:.4f} deg"
                )
                print(f"       求得右臂关节角 q = {np.round(q_sol, 3)} rad")
            else:
                print(
                    f"[FAIL] 第 3 关 IK 未达标: ok={ok}, within_limits={in_lim}, "
                    f"pos_err={pos_mm:.3f} mm (<0.5), rot_err={rot_deg:.3f} deg (<0.25)"
                )
                all_passed = False
        except NotImplementedError as e:
            print(f"[TODO] {e}")
            all_passed = False

    # ---- Step 4: Quintic Minimum-Jerk Trajectory ----
    if should_run(4):
        try:
            times, pos, vel, acc = quintic_fn(q_seed, q_ik_sol, duration=2.5, num_samples=60)
            traj_bundle = (times, pos, vel, acc)
            end_pos_err = float(np.max(np.abs(pos[0] - q_seed)) + np.max(np.abs(pos[-1] - q_ik_sol)))
            end_vel_err = float(np.max(np.abs(vel[0])) + np.max(np.abs(vel[-1])))
            end_acc_err = float(np.max(np.abs(acc[0])) + np.max(np.abs(acc[-1])))
            # Check numerical derivative consistency
            dt = times[1] - times[0]
            vel_num = np.gradient(pos, dt, axis=0)
            vel_match = float(np.max(np.abs(vel[2:-2] - vel_num[2:-2])))
            if end_pos_err < 1e-6 and end_vel_err < 1e-6 and end_acc_err < 1e-6 and vel_match < 5e-2:
                print(
                    f"[PASS] 第 4 关 五次多项式轨迹通过！起止速度误差={end_vel_err:.1e}, "
                    f"起止加速度误差={end_acc_err:.1e}, 数值求导校验差={vel_match:.4f}"
                )
            else:
                print(
                    f"[FAIL] 第 4 关 轨迹校验未通过: end_pos={end_pos_err:.2e}, "
                    f"end_vel={end_vel_err:.2e}, end_acc={end_acc_err:.2e}, vel_match={vel_match:.4f}"
                )
                all_passed = False
        except NotImplementedError as e:
            print(f"[TODO] {e}")
            all_passed = False

    if make_plot and (ik_hist or traj_bundle is not None):
        _save_plot(ik_hist, traj_bundle)

    if run_ros:
        if not all_passed:
            print("\n[WARN] 请先让全部 4 关 PASS（或加 --ref 体验）再发到 RViz 仿真！")
            return 2
        return _execute_in_rviz(q_seed, q_ik_sol, quintic_fn)

    print("\n=====================================================================\n")
    return 0 if all_passed else 1


def _save_plot(ik_hist: List[float], traj_bundle) -> None:
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib_cache")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2), dpi=130)

    ax0 = axes[0]
    if ik_hist:
        ax0.semilogy(range(1, len(ik_hist) + 1), ik_hist, "o-", linewidth=2, markersize=4, color="#0ea5e9")
        ax0.axhline(0.5, linestyle="--", color="#22c55e", label="Pass threshold (0.5 mm)")
        ax0.set_title("Step 3: 7-DOF DLS IK Convergence")
        ax0.set_xlabel("Iteration")
        ax0.set_ylabel("Position Error [mm] (log scale)")
        ax0.grid(True, alpha=0.3)
        ax0.legend()

    ax1 = axes[1]
    if traj_bundle is not None:
        times, pos, vel, acc = traj_bundle
        # Pick the joint with largest travel so the S-curve is most vivid
        j_idx = int(np.argmax(np.abs(pos[-1] - pos[0])))
        ax1.plot(times, pos[:, j_idx] - pos[0, j_idx], label=f"Delta Pos q{j_idx+1} [rad]", linewidth=2)
        ax1.plot(times, vel[:, j_idx], label=f"Vel dq{j_idx+1}/dt [rad/s]", linewidth=2)
        ax1.plot(times, acc[:, j_idx], label=f"Acc d2q{j_idx+1}/dt2 [rad/s^2]", linewidth=2, linestyle="--")
        ax1.axhline(0.0, color="#888", linewidth=0.8)
        ax1.set_title("Step 4: Quintic Minimum-Jerk Profile")
        ax1.set_xlabel("Time [s]")
        ax1.set_ylabel("Amplitude")
        ax1.grid(True, alpha=0.3)
        ax1.legend(fontsize=8)

    plt.tight_layout()
    out_path = os.path.join(_WS_ROOT, "practice", "lab_result.png")
    plt.savefig(out_path)
    plt.close(fig)
    print(f"[PLOT] 已保存可视化结果图 -> {out_path}")


def _execute_in_rviz(q_start_r: np.ndarray, q_goal_r: np.ndarray, quintic_fn) -> int:
    print("\n[ROS] 正在把你手撕的 IK 目标与五次多项式轨迹镜像到左右双臂，并发送到 RViz 仿真...")
    import rclpy
    from rclpy.node import Node
    from openarm_bimanual_traj.dual_arm_executor import DualArmExecutor, build_joint_trajectory
    from openarm_bimanual_traj.openarm_kinematics import LEFT_ARM_SPEC

    rclpy.init()
    node = Node("handcode_lab_runner")
    try:
        exe = DualArmExecutor(node)
        if not exe.wait_for_ready(timeout_sec=15.0):
            return 3
        # 先回 hands_up 起点，再执行你手撕生成的往返轨迹
        q_start_l = mirror_joints(q_start_r)
        q_goal_l = mirror_joints(q_goal_r)
        exe.move_to_joints_sync(q_start_l, q_start_r, duration_sec=2.0)

        t_r, p_r, v_r, a_r = quintic_fn(q_start_r, q_goal_r, duration=2.5, num_samples=60)
        t_l, p_l, v_l, a_l = quintic_fn(q_start_l, q_goal_l, duration=2.5, num_samples=60)
        traj_r = build_joint_trajectory(RIGHT_ARM_SPEC.joint_names, t_r, p_r, v_r, a_r)
        traj_l = build_joint_trajectory(LEFT_ARM_SPEC.joint_names, t_l, p_l, v_l, a_l)
        ok1 = exe.execute_synchronized(traj_l, traj_r)

        t_r2, p_r2, v_r2, a_r2 = quintic_fn(q_goal_r, q_start_r, duration=2.5, num_samples=60)
        t_l2, p_l2, v_l2, a_l2 = quintic_fn(q_goal_l, q_start_l, duration=2.5, num_samples=60)
        traj_r2 = build_joint_trajectory(RIGHT_ARM_SPEC.joint_names, t_r2, p_r2, v_r2, a_r2)
        traj_l2 = build_joint_trajectory(LEFT_ARM_SPEC.joint_names, t_l2, p_l2, v_l2, a_l2)
        ok2 = exe.execute_synchronized(traj_l2, traj_r2)
        print("[ROS] 执行结果:", "SUCCESS!" if (ok1 and ok2) else "FAILED")
        return 0 if (ok1 and ok2) else 4
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="OpenArm v2.0 运动控制手撕实战练习")
    parser.add_argument("--step", type=int, default=0, choices=[0, 1, 2, 3, 4], help="只测某一关 (1~4)，0=全测")
    parser.add_argument("--ref", action="store_true", help="用参考答案运行，提前预览通过效果与曲线")
    parser.add_argument("--plot", action="store_true", help="保存 IK 收敛与五次多项式曲线图到 practice/lab_result.png")
    parser.add_argument("--ros", action="store_true", help="把算出的轨迹直接发给 RViz 双臂仿真执行")
    args = parser.parse_args()
    sys.exit(run_checks(args.ref, args.step, args.plot, args.ros))


if __name__ == "__main__":
    main()
