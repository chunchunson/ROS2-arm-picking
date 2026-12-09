# ROS2-arm-picking

基于 **ROS 2 Humble** 与 **OpenArm v2.0 双臂（2×7 DOF + 旋转式 Pinch Gripper）** 的机械臂运动控制、抓取放置与双臂协同轨迹规划工作空间。当前主要在 `ros2_control` Mock 仿真 + RViz2 环境下开发与验证。

主要包含三块自研内容：
- **`openarm_bimanual_traj`**：双臂协同轨迹规划与同步执行框架（当前已完成 Phase 1 底座与同步验证）
- **`openarm_pick_place`**：基于 MoveIt 2 的单臂闭环抓取放置示例与工位碰撞场景
- **`openarm_motion`**：最简关节轨迹 Action 连通性测试脚本

---

## 目录结构

```text
src/
├── openarm_bimanual_traj/   #  双臂协同轨迹规划、同步执行器、统一场景与 RViz 可视化
├── openarm_pick_place/      #  单臂 MoveIt 2 抓取放置与工位场景
├── openarm_motion/          #  左臂 FollowJointTrajectory 连通性测试
├── openarm_description/     #  Enactic OpenArm v1.0 / v2.0 / Cell URDF、Mesh 与预设
└── openarm_ros2/            #  Enactic bringup、bimanual MoveIt 配置与 CAN 硬件接口
```

### 双臂框架核心模块（`openarm_bimanual_traj`）

| 文件 | 作用 |
| --- | --- |
| [openarm_kinematics.py](src/openarm_bimanual_traj/openarm_bimanual_traj/openarm_kinematics.py) | OpenArm v2.0 解析 FK / 几何雅可比、带零空间防翻转的 DLS 连续 IK、胶囊体自碰撞净距（纯 NumPy/SciPy，可脱离 ROS 运行） |
| [kinematics_client.py](src/openarm_bimanual_traj/openarm_bimanual_traj/kinematics_client.py) | 封装 MoveIt `/compute_fk`、`/compute_ik` 与 14-DOF `/check_state_validity` |
| [dual_arm_executor.py](src/openarm_bimanual_traj/openarm_bimanual_traj/dual_arm_executor.py) | 双臂共享未来时间戳（`header.stamp`）同步派发、单臂异常跨臂 Cancel 联锁、v2 镜像夹爪控制 |
| [scene_manager.py](src/openarm_bimanual_traj/openarm_bimanual_traj/scene_manager.py) | `world` 坐标系静态场景发布与 `SceneHelper`（支持物体添加、移除、左右手附着/交接转移） |
| [trajectory_visualizer.py](src/openarm_bimanual_traj/openarm_bimanual_traj/trajectory_visualizer.py) | 实时绘制左右抓点、双手中点 3D 轨迹与双手连线；内置 `PlannedPathPublisher` 供任务节点绘制参考路径 |
| [tasks/demo_sync_test.py](src/openarm_bimanual_traj/openarm_bimanual_traj/tasks/demo_sync_test.py) | Phase 1 同步验证脚本（FK 精度核对 + 14-DOF 碰撞校验 + 对称双臂同步运动） |

---

## 环境与编译

推荐环境：**Ubuntu 22.04 + ROS 2 Humble**。

### 1. 安装基础依赖

```bash
git clone https://github.com/chunchunson/ROS2-arm-picking
cd ROS2-arm-picking
source /opt/ros/humble/setup.bash

sudo apt install -y \
  python3-colcon-common-extensions python3-rosdep python3-vcstool \
  ros-humble-moveit ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-xacro ros-humble-rviz2 \
  python3-numpy python3-scipy python3-yaml python3-pytest
```

### 2. 纯仿真编译

`openarm_hardware` 强依赖外部 `OpenArmCAN` 库，仅做仿真时直接忽略即可；`ros_gz` 仅用于上游 Gazebo 示例，这里也一并跳过：

```bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y \
  --skip-keys "openarm_can openarm_hardware ros_gz"

colcon build --symlink-install --packages-ignore openarm_hardware
source install/setup.bash
```

> 如果之前以非 symlink 方式编过 `openarm_description` 遇到目录冲突，删掉 `build/openarm_description` 和 `install/openarm_description` 重编即可。

### 3. 真机 CAN-FD 编译

需要先引入 `openarm_can`（通过 [openarm.repos](src/openarm_ros2/openarm.repos) 拉取源码，或参考 [OpenArm 官方文档](https://docs.openarm.dev/software/ros2/install) 安装系统库），再执行完整构建：

```bash
vcs import src < src/openarm_ros2/openarm.repos
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y --skip-keys ros_gz
colcon build --symlink-install
source install/setup.bash
```

---

## 快速运行

每个新终端先在仓库根目录 source 环境：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### 1. 双臂轨迹仿真与 Phase 1 同步演示

终端 1 一键启动控制器、MoveIt、场景、轨迹可视化与预配置好的 RViz2（支持 `launch_rviz:=false` 无头运行）：

```bash
ros2 launch openarm_bimanual_traj bimanual_demo.launch.py
```

终端 2 等待控制器与 `move_group` 就绪后，运行 Phase 1 同步验证脚本：

```bash
ros2 run openarm_bimanual_traj demo_sync_test
```

运行效果：
- 自动核对解析 FK 与 MoveIt URDF `/compute_fk`（实测误差 `0.000 mm / 0.000 deg`），并校验关键帧碰撞与自碰撞余量；
- 左右臂以共享时间戳执行 8 步同步开合夹爪与对称运动（`hands_up` ↔ `wide_ready` ↔ `center_high`）；
- RViz2 中实时绘制 **青色（左抓点）**、**橙色（右抓点）**、**绿色（双手中点）** 3D 轨迹和 **洋红色（双手连线）**。

清空 RViz 里的实时轨迹：

```bash
ros2 service call /bimanual/clear_trails std_srvs/srv/Trigger "{}"
```

### 2. 单臂 MoveIt 2 抓取放置演示

```bash
# 终端 1：启动 MoveIt + 工位场景（可用 arm_type:=v1.0 切旧版）
ros2 launch openarm_pick_place pick_place_demo.launch.py

# 终端 2：执行抓放任务（默认右臂、joint_targets 模式）
ros2 run openarm_pick_place pick_place_node
# 仅测臂部规划、不执行夹爪：
ros2 run openarm_pick_place pick_place_node --ros-args -p dry_run:=true -p skip_gripper:=true
```

### 3. URDF 预览与最小轨迹测试

```bash
# 独立预览 URDF（可选 robot_preset:=v2/cell_bimanual 等）
ros2 launch openarm_description display_openarm.launch.py

# 启动基础控制器 + 左臂最简往返测试
ros2 launch openarm_bringup openarm.bimanual.launch.py
ros2 run openarm_motion arm_mover
```

---

## 架构与关键设计

```mermaid
flowchart LR
    HW["Mock / CAN-FD 硬件"]
    CTRL["ros2_control (100 Hz)<br/>双臂 & 双夹爪 JointTrajectoryController"]
    MG["move_group<br/>OMPL · KDL · PlanningScene"]
    TASK["任务节点<br/>(demo_sync_test / pick_place_node)"]
    SCENE["场景节点<br/>(bimanual_scene_manager / scene_publisher)"]
    VIZ["trajectory_visualizer"]
    RV["RViz2"]

    CTRL <--> HW
    CTRL -->|"/joint_states"| MG & TASK & VIZ & RV
    TASK -->|"FK / IK / 状态检查 / MoveGroup"| MG
    TASK -->|"FollowJointTrajectory"| CTRL
    TASK -.->|"/bimanual_planned_markers"| RV
    MG -->|"臂部轨迹"| CTRL
    SCENE -->|"/planning_scene & Markers"| MG & RV
    VIZ -->|"/bimanual_traj_markers"| RV
    MG -->|"/monitored_planning_scene"| RV
```

几个关键实现细节：
- **统一世界坐标系与镜像对称**：双臂场景统一在 `world` 下（[bimanual_scene.yaml](src/openarm_bimanual_traj/config/bimanual_scene.yaml)）。躯干安装点在 `y = ±0.030 m`，叠加上肩两关节偏移后双肩位于 `(0, ±0.1525, 0.697) m`。v2.0 左臂镜像了 1/2/3/5/6/7 关节（保留第 4 关节肘部符号），关节镜像系数为 `[-1, -1, -1, +1, -1, -1, -1]`。
- **v2.0 旋转夹爪限位**：机械限位为右 `[-0.7854, 0]`、左 `[0, +0.7854]` rad。`DualArmExecutor` 默认用 `0.0 rad` 闭合、左 `+0.60 rad` / 右 `-0.60 rad` 打开。
- **双臂同步触发**：向 `/left_joint_trajectory_controller/follow_joint_trajectory` 与 `/right_joint_trajectory_controller/follow_joint_trajectory` 同时下发带相同未来 `header.stamp` 的五次多项式轨迹，实测双臂完成偏差在 `1~2 ms` 级；任一臂拒绝、失败或超时会自动 Cancel 对侧。
- **场景刷新策略**：`bimanual_scene_manager` 每 3 s 刷新静态物体（工作台、左右工位、中央障碍）与场景 Marker；可移动物体（如 `handover_block`）仅在启动时发布一次，防止后续任务附着转移时被定时覆盖。

---

## 离线单元测试

纯 Python 运动学与碰撞净距测试不依赖 ROS 2 运行时：

```bash
PYTHONPATH="$PWD/src/openarm_bimanual_traj" pytest -v src/openarm_bimanual_traj/test/test_kinematics.py
```

覆盖项：左右臂镜像对称性、解析雅可比与中心有限差分校验、DLS 逆解亚毫米精度与对称性、胶囊体自碰撞检测、左右夹爪镜像限位。



## 许可与致谢
感谢 [Enactic OpenArm](https://github.com/enactic/openarm) 提供的开源机械臂模型与 ROS 2 驱动。

相关文档：[OpenArm ROS 2 文档](https://docs.openarm.dev/software/ros2/install) · [MoveIt 2 Humble](https://moveit.picknik.ai/humble/index.html) · [ros2_control](https://control.ros.org/humble/index.html)
