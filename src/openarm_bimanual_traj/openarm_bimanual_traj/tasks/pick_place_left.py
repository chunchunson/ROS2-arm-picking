#!/usr/bin/env python3
"""左臂抓取 new_block，放到 center_obstacle 顶上。

任务流程（右臂全程保持 hands_up 不动，只有左臂运动）:
  1. 为 7 个关键位姿用解析 IK 求左臂关节角，并做限位 / 自碰 / MoveIt 场景碰撞检查
  2. 张开左夹爪 -> 回 hands_up -> pre_grasp -> grasp -> 合上左夹爪
  3. 把 new_block 附着(attach)到左手，让 MoveIt 知道方块跟着手走
  4. lift -> transit -> pre_place -> place -> 张开夹爪 -> 解除附着(detach)
  5. retreat -> 回 hands_up

使用前提:
  - 先启动仿真:  ros2 launch openarm_bimanual_traj bimanual_demo.launch.py
  - 场景(config/bimanual_scene.yaml)里:
      * new_block 是 movable_objects，位于左工位顶面（中心 [0.28, 0.24, 0.40]）
      * left_station 已加高到顶面 z=0.37
  - 每次重新运行本脚本前请重启 launch，否则上一次的附着/放置状态会残留在场景里

运行:
  ros2 run openarm_bimanual_traj pick_place_left

返回码:
  0 成功 | 1 action server 未就绪 | 2 IK 失败 | 3 非接触位姿不合法
  4 抓取阶段失败 | 5 搬运阶段失败 | 6 松开夹爪失败 | 7 撤退阶段失败
"""

from __future__ import annotations

import sys
import numpy as np
import rclpy
from rclpy.node import Node

from openarm_bimanual_traj.dual_arm_executor import DualArmExecutor
from openarm_bimanual_traj.kinematics_client import BimanualKinematicsClient
from openarm_bimanual_traj.scene_manager import SceneHelper
from scipy.spatial.transform import Rotation
from openarm_bimanual_traj.openarm_kinematics import LEFT_ARM_SPEC, make_transform

# 左手抓取/放置的 7 个关键位姿: (名字, xyz, 偏航 yaw, 是否是接触位姿)
# 接触位姿: 手碰到方块/障碍，MoveIt 碰撞检查会报接触，属于正常
# 坐标均为 world 系下夹爪「抓点」(grasp frame) 的位置，单位米；
# yaw 为绕 world z 轴的偏航角(rad)，roll/pitch 固定为 0。
# 左臂够不到中间时需要手向内(负 yaw)偏转，所以 transit/place 相关位姿 yaw 为负。
POSES = [
    # 方块后上方，准备水平向前、再向下靠近
    ("pre_grasp", [0.22, 0.24, 0.46],  0.0, False),
    # 抓点移到方块中心 [0.28, 0.24, 0.40]，此处手指会接触方块（接触位姿）
    ("grasp",     [0.28, 0.24, 0.40],  0.0, True),
    # 抓住后垂直抬起 12 cm，避免拖碰工位
    ("lift",      [0.28, 0.24, 0.52],  0.0, False),
    # 向中间过渡，位置抬高并开始向内偏航
    ("transit",   [0.33, 0.10, 0.58], -0.4, False),
    # center_obstacle 正上方，准备下放
    ("pre_place", [0.35, 0.00, 0.56], -0.8, False),
    # 放置点: center_obstacle 顶面 z=0.40，加方块半高 0.03 得 0.43（接触位姿）
    ("place",     [0.35, 0.00, 0.43], -0.8, True),
    # 松开后向上撤离
    ("retreat",   [0.35, 0.00, 0.56], -0.8, False),
]
# 右臂始终使用的姿态；同时作为左臂 IK 的初始种子与统一起点
Q_HANDS_UP = np.array([0.0, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0])


def run_task(node: Node) -> int:
    # 执行器: 通过 FollowJointTrajectory action 同步下发左右臂/夹爪轨迹
    executor = DualArmExecutor(node)
    # 运动学客户端: 解析 FK/IK + MoveIt 的碰撞/状态合法性检查
    kin_cli = BimanualKinematicsClient(node)
    # 场景助手: 运行时对 MoveIt PlanningScene 做 attach / detach 等操作
    scene = SceneHelper(node)

    # 等待左右臂与左右夹爪的 action server 全部就绪
    if not executor.wait_for_ready(timeout_sec=20.0):
        node.get_logger().error("action server 未就绪")
        return 1

    node.get_logger().info("骨架就绪，开始为 7 个位姿求 IK")

    # ---------- 阶段一: 离线求解所有关键帧并检查，确认安全后才开始动 ----------
    # 逐个求 IK：用上一个位姿的解当种子，保证关节连续
    keyframes = {}
    q_prev = Q_HANDS_UP
    for name, xyz, yaw, contact in POSES:
        # 目标位姿: 位置 xyz，姿态只有绕 z 的偏航
        T = make_transform(xyz, [0.0, 0.0, yaw])
        # 返回 (是否成功, 左臂 7 关节角, 位置误差 m, 姿态误差 rad)
        ok, q, pos_err, rot_err = kin_cli.solve_ik("left", T, q_prev)
        if not ok:
            node.get_logger().error(
                f"IK 失败: {name} (pos_err={pos_err*1000:.2f} mm)"
            )
            return 2
        keyframes[name] = q
        q_prev = q

        # 检查关节限位、双臂自碰撞余量，以及 MoveIt 场景碰撞(右臂固定在 hands_up)
        valid, reason = kin_cli.check_bimanual_state_validity(q, Q_HANDS_UP)
        node.get_logger().info(
            f"[{name}] IK ok, pos_err={pos_err*1000:.2f} mm | valid={valid} ({reason})"
        )
        # 接触位姿(grasp/place)允许报碰撞；其余位姿必须合法，否则中止
        if not valid and not contact:
            node.get_logger().error(f"非接触位姿 {name} 不合法，中止")
            return 3

    node.get_logger().info("全部 7 个位姿 IK 与检查完成，开始执行")

    # ---------- 阶段二: 执行 ----------
    # 左臂动，右臂始终保持 hands_up
    # 说明: move_to_joints_sync 要求同时给出左右臂目标，
    # 这里右臂目标恒为 Q_HANDS_UP，因此右臂实际不动。
    def move_left(name: str, duration: float = 2.5) -> bool:
        node.get_logger().info(f"--- 移动到 {name} ---")
        return executor.move_to_joints_sync(
            keyframes[name], Q_HANDS_UP, duration_sec=duration
        )

    # 1) 张开左夹爪
    node.get_logger().info("--- 张开左夹爪 ---")
    if not executor.set_grippers(left_open=True):
        return 4

    # 2) 先让双臂都回到 hands_up 作为统一起点
    node.get_logger().info("--- 回 hands_up ---")
    if not executor.move_to_joints_sync(Q_HANDS_UP, Q_HANDS_UP, duration_sec=2.5):
        return 4

    # 3) 到预抓取，再下到抓取
    if not move_left("pre_grasp"):
        return 4
    if not move_left("grasp", duration=2.0):
        return 4

    # 4) 合上左夹爪
    # 注意: mock 硬件没有接触物理，夹爪会完全闭合并穿过方块，仿真里属于正常现象
    node.get_logger().info("--- 合上左夹爪 ---")
    if not executor.set_grippers(left_open=False):
        return 4

    # 5) 把方块附着到左手上（让 MoveIt 知道它跟着手走）
    # attach_box 需要方块在 ee_base 连杆坐标系下的位姿，由抓取时的 FK 反算得到
    kin = kin_cli.analytical
    T_ee = kin.fk("left", keyframes["grasp"], tip="ee_base")
    block_world = np.array([0.28, 0.24, 0.40, 1.0])           # 方块中心(world)
    xyz_in_link = (np.linalg.inv(T_ee) @ block_world)[:3]      # 变到 ee_base 坐标系
    # 方块在 world 下无旋转，所以它在手坐标系下的旋转 = 手旋转矩阵的转置
    rpy_in_link = Rotation.from_matrix(T_ee[:3, :3].T).as_euler("xyz")
    scene.attach_box(
        obj_id="new_block",
        link_name=LEFT_ARM_SPEC.ee_link,
        xyz_in_link=xyz_in_link,
        size=[0.04, 0.04, 0.06],
        rpy_in_link=rpy_in_link,
    )
    node.get_logger().info("方块已附着到左手")

    node.get_logger().info("方块已附着到左手")

    # 6) 抬起 → 过渡 → 预放置
    # 注意: 位姿之间是关节空间插值，中间路径未做碰撞检查，只检查了各关键帧
    for name in ("lift", "transit", "pre_place"):
        if not move_left(name):
            return 5

    # 7) 下到放置位置（方块底面贴到 center_obstacle 顶面）
    if not move_left("place", duration=2.0):
        return 5

    # 8) 张开左夹爪，松开方块
    node.get_logger().info("--- 张开左夹爪，松开方块 ---")
    if not executor.set_grippers(left_open=True):
        return 6

    # 9) 解除附着，把方块作为静止物体放回世界场景
    # rpy 的 yaw=-0.8 与放置时手的偏航一致，方块随手转过了这个角度
    scene.detach_object(
        obj_id="new_block",
        link_name=LEFT_ARM_SPEC.ee_link,
        place_in_world={
            "xyz": [0.35, 0.0, 0.43],
            "rpy": [0.0, 0.0, -0.8],
            "size": [0.04, 0.04, 0.06],
        },
    )
    node.get_logger().info("方块已放到 center_obstacle 上")

    # 10) 撤退，再回 hands_up
    if not move_left("retreat"):
        return 7
    node.get_logger().info("--- 回 hands_up ---")
    if not executor.move_to_joints_sync(Q_HANDS_UP, Q_HANDS_UP, duration_sec=2.5):
        return 7

    node.get_logger().info("===== 抓取放置完成 =====")
    return 0


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Node("pick_place_left")
    code = 1
    try:
        code = run_task(node)
    except KeyboardInterrupt:
        code = 130
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
