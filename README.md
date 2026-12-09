# ROS2-arm-picking · OpenArm 轨迹控制与抓取放置

这是一个 ROS 2 工作空间，默认使用 OpenArm v2.0 双臂模型（每臂 7 DOF，各配一个旋转式 pinch gripper）。它提供底层关节轨迹连通性测试、由 MoveIt 2 Action 结果驱动的单臂闭环抓放序列，以及双臂协同轨迹规划与同步框架的 Phase 1 示例。上游描述和基础启动也提供 v1.0 配置。

- **运动学与校验**采用解析 FK 和 Jacobian、带零空间正则化的 DLS IK、胶囊体自碰撞检查及 MoveIt `/check_state_validity`。
- **双臂执行与可视化**采用共享未来时间戳和跨臂取消逻辑。RViz2 显示实时 3D 抓点轨迹，框架提供计划路径 Marker API。
- **工位与硬件**通过共享参考系、CAD 测量值和 YAML 位姿表组织抓放任务，并通过 ros2_control 接入 Mock 或真机 CAN-FD。

## 工作空间目录结构与功能包总览

```text
src/
├── openarm_bimanual_traj/
│   ├── openarm_bimanual_traj/       # 核心模块与 tasks/
│   ├── config/bimanual_scene.yaml
│   ├── launch/bimanual_demo.launch.py
│   ├── rviz/bimanual_traj.rviz
│   └── test/test_kinematics.py
├── openarm_pick_place/
│   ├── openarm_pick_place/         # 任务与场景节点
│   ├── scripts/                   # 可执行入口
│   ├── launch/                    # pick_place_demo.launch.py、scene_only.launch.py
│   ├── config/                    # stations.yaml、pose_table.md
│   ├── urdf/stations.urdf.xacro
│   └── meshes/                    # 工位、夹具、样品 STL
├── openarm_motion/
│   └── openarm_motion/arm_mover.py
├── openarm_description/           # 上游 Enactic 描述
│   ├── assets/
│   ├── presets/v1/
│   ├── presets/v2/
│   ├── urdf/
│   └── launch/display_openarm.launch.py
└── openarm_ros2/                  # 上游 Enactic 控制与 MoveIt 集成
    ├── openarm/
    ├── openarm_bringup/
    ├── openarm_bimanual_moveit_config/
    ├── openarm_hardware/
    └── openarm.repos
```

| 功能包 | 版本 · 构建类型 | 职责 | 主要入口 |
| --- | --- | --- | --- |
| [openarm_bimanual_traj](src/openarm_bimanual_traj) | 0.1.0 · `ament_python` | 自研双臂协同轨迹、同步、场景和可视化框架 | `bimanual_demo.launch.py`、`demo_sync_test`、`bimanual_scene_manager`、`trajectory_visualizer` |
| [openarm_pick_place](src/openarm_pick_place) | 0.1.0 · `ament_cmake` + `ament_cmake_python` | 自研单臂抓放与共享工位场景 | `pick_place_demo.launch.py`、`scene_only.launch.py`、`pick_place_node`、`scene_publisher` |
| [openarm_motion](src/openarm_motion) | 0.0.0 · `ament_python` | 自研左臂轨迹连通性测试 | `arm_mover` |
| [openarm_description](src/openarm_description) | 1.0.0 · `ament_cmake` | 上游 v1.0、v2.0 和 Cell 的 URDF/Xacro、网格及预设 | `display_openarm.launch.py`、`urdf/openarm.urdf.xacro`、`presets/v1`、`presets/v2` |
| [openarm](src/openarm_ros2/openarm) | 1.0.0 · `ament_cmake` | 上游 metapackage | `package.xml` |
| [openarm_bringup](src/openarm_ros2/openarm_bringup) | 1.0.0 · `ament_cmake` | 上游控制器配置与启动 | `openarm.bimanual.launch.py` |
| [openarm_bimanual_moveit_config](src/openarm_ros2/openarm_bimanual_moveit_config) | 0.3.0 · `ament_cmake` | 上游双臂 SRDF、IK、规划与执行配置 | `demo.launch.py`、`move_group.launch.py`、`moveit_rviz.launch.py` |
| [openarm_hardware](src/openarm_ros2/openarm_hardware) | 0.3.0 · `ament_cmake` | 上游 ros2_control CAN 硬件接口，链接 `OpenArmCAN::openarm_can` | Pluginlib 插件 `openarm_hardware/OpenArmHW` |

### 双臂框架模块

| Python 模块 | 职责 |
| --- | --- |
| [openarm_kinematics.py](src/openarm_bimanual_traj/openarm_bimanual_traj/openarm_kinematics.py) | `OpenArmV2Kinematics`、左右臂规格、坐标变换、解析 FK/Jacobian、DLS IK 和胶囊体净距，可独立于 ROS 2 导入。 |
| [kinematics_client.py](src/openarm_bimanual_traj/openarm_bimanual_traj/kinematics_client.py) | `BimanualKinematicsClient` 组装双臂与双夹爪 `RobotState`，封装 MoveIt FK、IK 和状态检查。 |
| [dual_arm_executor.py](src/openarm_bimanual_traj/openarm_bimanual_traj/dual_arm_executor.py) | `DualArmExecutor` 读取关节状态、生成 minimum-jerk 轨迹、同步派发臂部和夹爪目标，并处理臂部失败与取消。 |
| [scene_manager.py](src/openarm_bimanual_traj/openarm_bimanual_traj/scene_manager.py) | `BimanualSceneManager` 发布碰撞物、静态 TF 和场景 Marker。`SceneHelper` 提供添加、移除、附着、分离与转移物体的接口。 |
| [trajectory_visualizer.py](src/openarm_bimanual_traj/openarm_bimanual_traj/trajectory_visualizer.py) | `TrajectoryVisualizer` 从关节反馈计算实际抓点、轨迹、中点和跨度。`PlannedPathPublisher` 可发布抓点及物体参考路径。 |
| [tasks/demo_sync_test.py](src/openarm_bimanual_traj/openarm_bimanual_traj/tasks/demo_sync_test.py) | Phase 1 入口，比对 FK、求解并检查关键帧、执行八步同步序列。 |
| `__init__.py`、`tasks/__init__.py` | Python 包与任务子包入口。 |

## 系统架构与数据流

两个 MoveIt 演示各自启动机器人与控制器。共用的 [MoveIt Bringup 控制器配置](src/openarm_ros2/openarm_bringup/config/controllers/openarm_bimanual_moveit_controllers.yaml) 将 `controller_manager.update_rate` 设为 100 Hz。

```mermaid
flowchart LR
    HW["Mock GenericSystem / CAN-FD OpenArmHW"]
    CTRL["ros2_control · 100 Hz<br/>左右臂与夹爪 JointTrajectoryController"]
    JS["joint_state_broadcaster"]
    RSP["robot_state_publisher"]
    MG["move_group<br/>OMPL + KDL + PlanningScene"]
    D["demo_sync_test<br/>OpenArmV2Kinematics + BimanualKinematicsClient + DualArmExecutor"]
    BS["bimanual_scene_manager"]
    V["trajectory_visualizer"]
    P["pick_place_node"]
    S["scene_publisher"]
    PATH["PlannedPathPublisher API"]
    RV["RViz2"]
    CTRL -->|"关节命令"| HW
    HW -->|"关节反馈"| CTRL
    CTRL --> JS
    JS -->|"/joint_states"| RSP
    JS -->|"/joint_states"| MG
    JS -->|"/joint_states"| D
    JS -->|"/joint_states"| V
    RSP -->|"/tf、/tf_static"| RV
    RSP -->|"/tf、/tf_static"| MG
    D -->|"FK、IK、状态有效性 Services"| MG
    D -->|"FollowJointTrajectory Actions"| CTRL
    D -->|"/bimanual/clear_trails Service"| V
    P -->|"/move_action"| MG
    P -->|"夹爪 FollowJointTrajectory Action"| CTRL
    MG -->|"臂部 FollowJointTrajectory Actions"| CTRL
    BS -->|"/planning_scene、/collision_object"| MG
    S -->|"/planning_scene、/collision_object"| MG
    BS -->|"/tf_static、/bimanual_scene_markers"| RV
    S -->|"/tf_static"| RV
    V -->|"/bimanual_traj_markers"| RV
    PATH -->|"/bimanual_planned_markers"| RV
    MG -->|"/monitored_planning_scene、/display_planned_path"| RV
```

## 环境要求与编译安装

建议从 **Ubuntu 22.04 + ROS 2 Humble** 开始。Enactic 官方推荐 Humble，并将 Jazzy 支持标为仍在完善、可能不稳定。抓放代码包含对 Humble 的适配说明。[描述包 README](src/openarm_description/README.md) 使用 Jazzy 示例，[描述包 CI](src/openarm_description/.github/workflows/test.yaml) 覆盖 Humble 和 Jazzy。可见源码与 CI 的证据范围限于适配和描述包，完整工作空间的开发、测试环境及真机结果仍待确认。 [OpenArm ROS 2 安装文档](https://docs.openarm.dev/software/ros2/install)

安装 ROS 2 Humble 后，从父目录执行以下部署命令。首次初始化 rosdep 时先运行 `sudo rosdep init`。

```bash
git clone https://github.com/chunchunson/ROS2-arm-picking
cd ROS2-arm-picking
source /opt/ros/humble/setup.bash
sudo apt install python3-colcon-common-extensions python3-rosdep python3-vcstool \
  ros-humble-moveit ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-xacro ros-humble-rviz2 python3-numpy python3-scipy python3-yaml python3-pytest
rosdep update
```

`ros2_controllers` 提供 `joint_trajectory_controller`、`joint_state_broadcaster` 和可选的 `forward_command_controller`。Python 侧使用 NumPy、SciPy、PyYAML，离线测试使用 pytest。

### 仿真 / Mock 硬件编译

Mock 模式使用 `mock_components/GenericSystem`。[openarm_hardware 的 CMake](src/openarm_ros2/openarm_hardware/CMakeLists.txt) 无条件查找外部库 `OpenArmCAN`，纯仿真可跳过该包及 CAN 依赖。

```bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y \
  --skip-keys "openarm_can openarm_hardware"
colcon build --symlink-install --packages-ignore openarm_hardware
source install/setup.bash
```

若 `openarm_description` 曾以非 symlink 方式构建，遇到旧实际目录与新符号链接冲突时，可在默认隔离安装布局下清理 `build/openarm_description`、`install/openarm_description` 后重编。 [上游说明](src/openarm_description/README.md)

### 真机 CAN-FD 完整编译

任选一种方式提供 `OpenArmCAN`。采用 Enactic Ubuntu PPA 时，由 apt 安装所需系统库。

```bash
sudo add-apt-repository ppa:openarm/main
sudo apt update
sudo apt install libopenarm-can-dev openarm-can-utils
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y --skip-keys openarm_can
```

也可从 [openarm.repos](src/openarm_ros2/openarm.repos) 导入 `openarm_can`（清单指向 `main`）。

```bash
vcs import src < src/openarm_ros2/openarm.repos
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
```

随后完整构建，并按实际接线配置 CAN 接口和 CAN-FD。 [OpenArm CAN](https://docs.openarm.dev/software/can)、[CAN 配置](https://docs.openarm.dev/software/setup/can-setup)

```bash
colcon build --symlink-install
source install/setup.bash
```

## 快速开始与运行指南

每个新终端先在仓库根目录执行 `source /opt/ros/humble/setup.bash` 和 `source install/setup.bash`。三个场景分别运行。启动任务前，等待 `move_group`（适用时）、控制器 Action 和关节状态就绪。

### 场景一 · OpenArm v2.0 双臂轨迹仿真与 Phase 1 同步验证

终端 1 启动 [双臂演示](src/openarm_bimanual_traj/launch/bimanual_demo.launch.py)。

```bash
ros2 launch openarm_bimanual_traj bimanual_demo.launch.py
```

`use_fake_hardware` 和 `launch_rviz` 均接受 `true` 或 `false`，默认均为 `true`。选择真机时，此入口固定右 `can0`、左 `can1` 和 `can_fd=true`，模型固定为 v2.0。

终端 2 启动任务。

```bash
ros2 run openarm_bimanual_traj demo_sync_test
```

脚本先等待四个控制器 Action 与 14 个臂部关节的反馈。MoveIt 服务齐备时，用非零姿态对照解析 `ee_base` FK 与 `/compute_fk`，记录位置误差（mm）和旋转误差（°）。接着在 `world` 中求解 `wide_ready`（左右抓点 `[0.33, ±0.22, 0.46]` m）和 `center_high`（`[0.34, ±0.14, 0.54]` m），与 `hands_up` 一并校验。FK 对照只记录结果。IK 或关键帧状态检查失败将终止任务，`/check_state_validity` 未就绪时可降级为解析检查。

| 步骤 | 动作 |
| --- | --- |
| 1 | 同步打开两侧夹爪 |
| 2 | 双臂同步到 `hands_up` |
| 3 | 双臂同步到 `wide_ready` |
| 4 | 同步闭合两侧夹爪 |
| 5 | 双臂同步到 `center_high` |
| 6 | 双臂同步回 `wide_ready` |
| 7 | 同步打开两侧夹爪 |
| 8 | 双臂同步回 `hands_up` |

每段臂部目标时长为 2.5 s。RViz2 中青色为左抓点实时轨迹，橙色为右抓点，绿色为双手中点，品红色线段为两抓点连线。轨迹由关节反馈经解析 FK 计算，默认以 20 Hz 发布，最多保留 600 个点，追加采样的距离阈值为 0.004 m。计划路径 API 可绘制半透明的浅青左臂线、浅橙右臂线和绿色物体线。Phase 1 清空计划路径 Marker，运行时绘制实时轨迹。用以下服务清空实时轨迹。

```bash
ros2 service call /bimanual/clear_trails std_srvs/srv/Trigger "{}"
```

### 场景二 · 单臂 MoveIt 2 闭环抓取放置演示

终端 1 启动双臂机器人、MoveIt 和单臂工位场景。

```bash
ros2 launch openarm_pick_place pick_place_demo.launch.py
```

| Launch 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `arm_type` | `v2.0` | 用 `arm_type:=v1.0` 选择 v1.0 描述和 MoveIt 配置。任务与工位默认按 v2.0 右臂配置。 |
| `use_fake_hardware` | `true` | `true` 使用 Mock，`false` 使用真机。 |
| `right_can_interface` | `can0` | 右臂真机 CAN 接口。 |
| `left_can_interface` | `can1` | 左臂真机 CAN 接口。 |

已有 MoveIt 实例时可单独发布工位，用 `stations_file:=绝对路径` 可以覆盖场景文件。

```bash
ros2 launch openarm_pick_place scene_only.launch.py
```

终端 2 启动任务，或用第二条命令只检查臂部规划。

```bash
ros2 run openarm_pick_place pick_place_node
ros2 run openarm_pick_place pick_place_node --ros-args -p dry_run:=true -p skip_gripper:=true
```

| 节点参数 | 默认值 | 用途 |
| --- | --- | --- |
| `arm_side` | `right` | `-p arm_side:=left` 修改任务节点的规划组、基座、末端及夹爪 Action/关节。目标数值及独立运行的场景发布器仍使用各自配置，应同步标定。当前关节表的第 2 项均为 +0.25 rad，超过 v2.0 左臂反射后 +0.17453 rad 的上限。 |
| `dry_run` | `false` | `-p dry_run:=true` 仅将 MoveGroup 目标设为 `plan_only`。各步独立规划，实际关节保持原位时后续规划不会从上一步终点继续。夹爪仍可能执行。 |
| `skip_gripper` | `false` | `-p skip_gripper:=true` 跳过夹爪 Action 等待及开合。只做规划时与 `dry_run:=true` 一起使用。 |
| `stations_file` | 空字符串 | 省略时读包内 `config/stations.yaml`，可用 `-p stations_file:=绝对路径` 覆盖。自定义文件应同时交给任务和场景发布器。 |

任务等待每步的 Action 结果，失败即退出。步骤如下。

| 步骤标识 | 动作 |
| --- | --- |
| `1_open_gripper` | 打开夹爪 |
| `2_hands_up` | 抬臂，第 4 关节目标为 `1.5 rad` |
| `3_approach_A` | 到 `approach_a` |
| `3_pick_A` | 到 `pick_a` |
| `4_close_gripper` | 闭合夹爪 |
| `5_lift_A` | 回到 `approach_a` |
| `6_approach_B` | 到 `approach_b` |
| `7_place_B` | 到 `place_b` |
| `8_open_gripper` | 打开夹爪 |
| `9_wait` | 等待 `wait_after_place_sec`，默认 2 s |
| `10_return_home` | 回到内置的七关节全零目标 |

默认 `use_joint_targets: true` 读取 `joint_targets`，每个目标含七个弧度值。某键缺少关节表条目时会回退到 `poses`。要按末端位姿规划，将 `use_joint_targets` 改为 `false`，结合 CAD 或 RViz 校准 `poses` 的 `xyz`（m）和 `rpy`（rad），核对 `planning_frame`、`ee_link` 与碰撞物位置。默认 `planning_frame` 和 `arm_base_frame` 均为 `openarm_right_base_link`，末端为 `openarm_right_ee_base_link`。MoveIt 为各目标单独规划，接近与抬升段没有直线插补约束。 [stations.yaml](src/openarm_pick_place/config/stations.yaml)、[pose_table.md](src/openarm_pick_place/config/pose_table.md)

### 场景三 · 最小轨迹测试、URDF 预览与基础 CAN-FD 启动

任选一种方式启动控制器，保持默认 `robot_controller:=joint_trajectory_controller` 和空 `arm_prefix`。

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py
# 或同时启动 MoveIt 和 RViz2
ros2 launch openarm_bimanual_moveit_config demo.launch.py
```

另一个终端运行左臂测试。脚本发送三轮 `[0.3] × 7` 与 `[0.0] × 7` rad 往返目标，每个目标为一条 3 s 的单点轨迹。其中 +0.3 rad 超过 v2.0 左臂第 2 关节的 +0.17453 rad 上限。脚本会打印控制器错误码，主循环在单次目标失败后仍会继续，适合在 Mock 环境中排查连通性。

```bash
ros2 run openarm_motion arm_mover
```

URDF 独立预览使用 RViz2 和 `joint_state_publisher_gui`，可通过 `robot_preset` 选模型。

```bash
ros2 launch openarm_description display_openarm.launch.py
ros2 launch openarm_description display_openarm.launch.py robot_preset:=v2/cell_bimanual
```

完整编译并配置 CAN 后，按实际接线启动。下面是右 `can0`、左 `can1` 的示例。

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py \
  use_fake_hardware:=false right_can_interface:=can0 left_can_interface:=can1 can_fd:=true
```

## 核心技术细节与 ROS 2 接口

### v2.0 运动学、轨迹与检查范围

- **几何参考**。双臂场景采用 `world`。场景文件标注的肩部参考点为 `(0, ±0.1525, 0.697)` m（左正右负）。解析 FK 与躯干资产的基座安装变换从 `y = ±0.030` m 起算，叠加前两个关节横向偏移得到 `±0.1525` m。场景建议的前方共用区域为 `x ∈ [0.22, 0.44]`、`y ∈ [-0.32, +0.32]`、`z ∈ [0.34, 0.64]` m，具体目标仍需 IK 与碰撞检查。 [躯干参考点](src/openarm_description/assets/body/v2.0/config/struct/reference_points.yaml)
- **镜像与连续 IK**。XZ 平面的关节值镜像采用 `MIRROR_SIGN = [-1, -1, -1, +1, -1, -1, -1]`，保留第 4 关节肘部符号。求解器以种子和名义关节姿态为参考，在 7-DOF 阻尼最小二乘（DLS）中加入零空间正则化以抑制翻肘。默认先用 DLS 求解，失败时将抓点目标转换到 `ee_base`，用 MoveIt KDL 求种子（`avoid_collisions=false`），再用 DLS 精修。
- **双层状态检查**。解析层检查臂部限位和胶囊体净距，每臂建模为上臂、前臂、手部三个胶囊，比较双臂之间及前臂、手部对躯干的净距，默认阈值 15 mm。MoveIt 层在服务就绪时，将完整双臂与夹爪状态分别以 `left_arm`、`right_arm` 分组提交给 PlanningScene。Phase 1 只检查三个关键帧，校验时两个夹爪按闭合值填充，插值区间和实际开合状态未逐点校验。
- **同步执行**。`move_to_joints_sync` 从反馈生成五次多项式 minimum-jerk 轨迹，默认 60 个采样点，包含位置、速度和加速度。两个臂部 Action 异步派发，共享 `header.stamp = now + start_delay`，该入口默认提前 0.2 s。实际同步取决于控制器与硬件。就绪后执行器沿用最近缓存的关节反馈，未按反馈年龄拒绝轨迹。`completion skew` 比较客户端观察到的 Action 完成时间。
- **联锁范围**。目标明确被拒绝时向已接受侧发取消，检测到一臂执行失败时向对侧发取消，执行阶段超时向两侧发取消。等待目标接受响应超时会直接退出。取消为异步请求，夹爪目标有共享时间戳但没有对应的跨侧取消。
- **夹爪角度**。在 `DualArmExecutor` 中，v2.0 从 `0.0 rad`（闭）开到左 `+0.60 rad`、右 `-0.60 rad`，也可指定开度比例。描述资产的未反射机械限位为 `[-0.7854, 0] rad`，预设对左夹爪反射，得到 `[0, +0.7854] rad`。 [pinch gripper 限位](src/openarm_description/assets/end_effector/pinch_gripper/config/joint/joint_limits.yaml)

臂部关节为 `openarm_left_joint1` 至 `openarm_left_joint7`、`openarm_right_joint1` 至 `openarm_right_joint7`。主动夹爪关节为 `openarm_left_finger_joint1` 与 `openarm_right_finger_joint1`，v2.0 的 `finger_joint2` 是 mimic 关节。

### Topics、Actions、Services 速查

下表覆盖演示数据流，名称按默认根命名空间列出。单臂任务代码中的 `move_action` 和夹爪客户端使用相对名称。

| 类型 | 名称 | 接口类型 | 用途 |
| --- | --- | --- | --- |
| Topic | `/joint_states` | `sensor_msgs/msg/JointState` | 关节反馈 |
| Topic | `/tf`、`/tf_static` | `tf2_msgs/msg/TFMessage` | 机器人、工位和位姿参考变换 |
| Topic | `/planning_scene` | `moveit_msgs/msg/PlanningScene` | 场景 diff |
| Topic | `/collision_object` | `moveit_msgs/msg/CollisionObject` | 碰撞物更新 |
| Topic | `/monitored_planning_scene` | `moveit_msgs/msg/PlanningScene` | RViz 显示的 MoveIt 监控场景 |
| Topic | `/display_planned_path` | `moveit_msgs/msg/DisplayTrajectory` | MoveIt 计划轨迹 |
| Topic | `/bimanual_scene_markers` | `visualization_msgs/msg/MarkerArray` | 双臂场景 Marker |
| Topic | `/bimanual_traj_markers` | `visualization_msgs/msg/MarkerArray` | 实时抓点轨迹、两手中点与跨度 |
| Topic | `/bimanual_planned_markers` | `visualization_msgs/msg/MarkerArray` | 自研计划路径 Marker |
| Action | `/move_action` | `moveit_msgs/action/MoveGroup` | 单臂规划或规划并执行 |
| Action | `/left_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 左臂轨迹，`arm_mover` 也调用此入口 |
| Action | `/right_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 右臂轨迹 |
| Action | `/left_gripper_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 左夹爪目标 |
| Action | `/right_gripper_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 右夹爪目标 |
| Service | `/compute_fk` | `moveit_msgs/srv/GetPositionFK` | MoveIt FK 对照 |
| Service | `/compute_ik` | `moveit_msgs/srv/GetPositionIK` | KDL IK 回退 |
| Service | `/check_state_validity` | `moveit_msgs/srv/GetStateValidity` | MoveIt 状态有效性与碰撞检查 |
| Service | `/bimanual/clear_trails` | `std_srvs/srv/Trigger` | 清空实时轨迹 |

### 关键配置文件

| 文件 | 配置与用途 |
| --- | --- |
| [bimanual_scene.yaml](src/openarm_bimanual_traj/config/bimanual_scene.yaml) | `world_frame: world`，设置 `worktable`、`left_station`、`right_station`、`center_obstacle` 的位置、尺寸和颜色。静态物体广播 `scene_<name>` TF。默认每 3 s 刷新场景并发布 `handover_block`，`carry_bar` 的 `publish_on_startup` 为 `false`。 |
| [stations.yaml](src/openarm_pick_place/config/stations.yaml) 与 [pose_table.md](src/openarm_pick_place/config/pose_table.md) | 默认右臂工位与规划参考系、夹爪值、抓放目标、OMPL、规划时限 10 s 及速度/加速度缩放 0.3，以及 `pick_station`、`place_station`、`fixture_rack` 和 `sample_block` 的位姿及尺寸。 |
| [stations.urdf.xacro](src/openarm_pick_place/urdf/stations.urdf.xacro) 与 [meshes/](src/openarm_pick_place/meshes) | 工位 Xacro 与 STL 资产。场景节点发布 box primitive（完整演示每 10 s 刷新，独立场景入口每 2 s 刷新），并广播 `station_<name>`、`pose_pick_a`、`pose_place_b`、`pose_approach_a` 和 `pose_approach_b` 静态 TF。 |

## 离线单元测试

[运动学测试](src/openarm_bimanual_traj/test/test_kinematics.py) 仅导入纯 Python 运动学模块。安装 NumPy、SciPy 和 pytest 后，从工作空间根目录通过源码路径导入即可运行，无需 ROS 2 运行时。

```bash
export PYTHONPATH="$PWD/src/openarm_bimanual_traj${PYTHONPATH:+:$PYTHONPATH}"
pytest src/openarm_bimanual_traj/test/test_kinematics.py
```

| 测试 | 断言范围 |
| --- | --- |
| `test_mirror_symmetry_exact` | 样例关节镜像符合限位，左右抓点在 XZ 平面镜像，坐标比较 `atol=1e-9` |
| `test_analytical_jacobian_matches_finite_difference` | 解析 Jacobian 与中心有限差分的最大绝对差小于 `1e-7` |
| `test_ik_dls_submillimeter_accuracy_and_symmetry` | 样例双臂 IK 位置误差小于 `0.5 mm`、旋转误差小于 `0.003 rad`，并检查限位与镜像一致性 |
| `test_self_collision_clearance_detects_cross_arms` | 安全样例净距超过 `0.04 m`，双手同点的碰撞样例净距为负 |
| `test_gripper_limits_are_mirrored` | 执行规格中的左右开夹爪目标符号相反且幅值相等 |

## 路线图

| 状态 | 范围 |
| --- | --- |
| 已实现 | `openarm_motion` 基础控制测试，`openarm_pick_place` 单臂 MoveIt 抓放任务，以及 `openarm_bimanual_traj` Phase 1 同步验证和运动学、执行、场景、可视化基础模块。 |
| 规划中 | Mode B 双臂同步交接任务脚本，复用 `handover_block` 和 `SceneHelper.transfer_object`。 |
| 规划中 | Mode C 闭链协同搬运任务脚本，复用 `carry_bar` 场景定义和双臂执行模块。 |

## 注意事项与常见问题

| 现象或边界 | 排查方法 |
| --- | --- |
| CMake 找不到 `OpenArmCAN` | 仿真构建使用 `--packages-ignore openarm_hardware`。需要真机时先确认 PPA 系统库或工作空间内的 `openarm_can` 已提供 CMake 依赖。 |
| `move_action` 或控制器暂时不可用 | 双臂入口用 `TimerAction` 在 1 s 后启动臂部和夹爪 spawner，2 s 后启动状态广播，3.5 s 后启动场景和可视化。单臂入口在 4 s 后启动场景，其包含的上游 demo 在 1 s 后启动臂部和夹爪 spawner、2 s 后启动状态广播。等待 `move_group` 和控制器实际就绪。 |
| v2.0 单臂夹爪几乎不开或目标无效 | `gripper_open: 0.04` 符合 v1.0 平行夹爪的米制量级。v2.0 使用弧度，默认右臂的正值还与开合方向相反。按模型和侧别调整 YAML，或用 `-p skip_gripper:=true` 仅走臂部任务。 |
| RViz 夹爪执行接口对不上 | 两个版本的上游 `moveit_controllers.yaml` 将夹爪配置为 `control_msgs/action/GripperCommand`（`/left_gripper_controller/gripper_cmd` 和 `/right_gripper_controller/gripper_cmd`），演示实际加载的 Bringup YAML 启动的是 `JointTrajectoryController`。自研脚本直接调用 `follow_joint_trajectory`。 |
| `arm_type` 命名与模型选择 | 抓放封装默认写作 `v2.0`，上游 Bringup 和 MoveIt demo 默认 `openarm_v2.0`。上游入口接受 `v1.0`、`v10`、`v1_0`、`openarm_v1.0`、`openarm_v10`、`openarm_v1_0` 和对应 v2 拼写。v2 Xacro 由 `robot_preset` 选模型，Phase 1 固定 v2.0。 |
| 切换左臂、v1.0 或位姿目标后规划失败 | 校准 `poses` 并核对场景、规划组、目标链接与关节限位。v1.0 的 parallel link 拓扑不同，默认 `*_ee_base_link` 位姿目标需按实际链接更新。`hands_up` 使用代码内置的 1.5 rad，v1.0 SRDF 中同名状态的第 4 关节为 2 rad。 |
| 样品始终留在取料点 | 单臂节点周期性重发 `sample_block` 作为世界碰撞物。任务闭环依赖 Action 结果，样品无附着/分离更新，也没有独立的抓取成功检测。场景发布器声明了 `use_primitives`，当前实现始终发布 box primitive。 |
| `arm_mover` 一直等服务器，或两种启动的轨迹行为不同 | `arm_mover` 绑定根命名空间的左臂轨迹 Action，等待时未设超时。确认 `robot_controller` 选择轨迹控制器且未添加命名空间。基础 Bringup 默认是 750 Hz、`interpolation_method: "none"`，MoveIt 演示是 100 Hz 和 `splines`。 |

## 许可、致谢与参考链接

`openarm_bimanual_traj`、`openarm_pick_place`、`openarm_description` 和 `openarm_ros2` 各 ROS 2 包的清单均声明 Apache-2.0。上游分别附带 [openarm_description LICENSE.txt](src/openarm_description/LICENSE.txt) 与 [openarm_ros2 LICENSE](src/openarm_ros2/LICENSE)。[openarm_motion/package.xml](src/openarm_motion/package.xml) 和 [setup.py](src/openarm_motion/setup.py) 的说明及许可证仍为 `TODO`，仓库根目录尚无单独的 `LICENSE` 文件。感谢 Enactic 提供机器人模型、ROS 2 集成和 CAN 驱动。

- [本仓库 ROS2-arm-picking](https://github.com/chunchunson/ROS2-arm-picking)
- [Enactic OpenArm](https://github.com/enactic/openarm)、[openarm_ros2](https://github.com/enactic/openarm_ros2)、[openarm_description](https://github.com/enactic/openarm_description)、[openarm_can](https://github.com/enactic/openarm_can)
- [OpenArm ROS 2 安装](https://docs.openarm.dev/software/ros2/install)、[Description API](https://docs.openarm.dev/api-reference/description)
- [OpenArm CAN](https://docs.openarm.dev/software/can)、[CAN 配置](https://docs.openarm.dev/software/setup/can-setup)
- [ROS 2 Humble 文档](https://docs.ros.org/en/humble/index.html)、[Humble Ubuntu 安装](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)、[ROS 2 Jazzy 文档](https://docs.ros.org/en/jazzy/index.html)
- [MoveIt 2 Humble 文档](https://moveit.picknik.ai/humble/index.html)、[MoveIt 2 二进制安装](https://moveit.ai/install-moveit2/binary)
- [ros2_control Humble JointTrajectoryController 轨迹文档](https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html)
