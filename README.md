[vedio.webm](https://github.com/user-attachments/assets/2d06bc43-a007-40ac-a6ec-37873f8237f7)
# ROS2-arm-picking

基于 **ROS 2 Humble** 与 **OpenArm v2.0 双臂（2×7 DOF + 旋转式 Pinch Gripper）** 的机械臂运动控制、抓取放置与双臂协同轨迹规划工作空间。

主要包含三块自研内容：
- **`openarm_bimanual_traj`**：双臂协同轨迹规划与同步执行框架
- **`openarm_pick_place`**：基于 MoveIt 2 的单臂闭环抓取放置示例与工位碰撞场景
- **`openarm_motion`**：最简关节轨迹 Action 连通性测试脚本

[vedio.webm](https://github.com/user-attachments/assets/f697cd1d-90e2-4464-a83a-976335e84d1f)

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

`openarm_hardware` 强依赖外部 `OpenArmCAN` 库，仅做仿真时忽略

```bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y \
  --skip-keys "openarm_can openarm_hardware ros_gz"

colcon build --symlink-install --packages-ignore openarm_hardware
source install/setup.bash
```





---

## 快速运行

每个新终端先在仓库根目录 source 环境：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### 1. 双臂框架下的左臂抓取放置（`pick_place_left`）

在同一套 `bimanual_demo.launch.py` 仿真里，用左臂把 `new_block` 抓起来，放到 `center_obstacle` 顶上，右臂全程保持 `hands_up` 不动。

```bash
# 终端 1：启动仿真（若上一次已跑过任务，请先 Ctrl+C 停掉再重新启动，以复位场景）
ros2 launch openarm_bimanual_traj bimanual_demo.launch.py

# 终端 2：等 RViz 与控制器就绪后运行
ros2 run openarm_bimanual_traj pick_place_left
```


### 2. 双臂轨迹仿真

终端 1 一键启动控制器、MoveIt、场景、轨迹可视化与预配置好的 RViz2（支持 `launch_rviz:=false` 无头运行）：

```bash
ros2 launch openarm_bimanual_traj bimanual_demo.launch.py
```

终端 2 等待控制器与 `move_group` 就绪后，运行 Phase 1 同步验证脚本：

```bash
ros2 run openarm_bimanual_traj demo_sync_test
```

清空 RViz 里的实时轨迹：

```bash
ros2 service call /bimanual/clear_trails std_srvs/srv/Trigger "{}"
```


### 3. 单臂 MoveIt 2 抓取放置演示

```bash
# 终端 1：启动 MoveIt + 工位场景（可用 arm_type:=v1.0 切旧版）
ros2 launch openarm_pick_place pick_place_demo.launch.py

# 终端 2：执行抓放任务（默认右臂、joint_targets 模式）
ros2 run openarm_pick_place pick_place_node
# 仅测臂部规划、不执行夹爪：
ros2 run openarm_pick_place pick_place_node --ros-args -p dry_run:=true -p skip_gripper:=true
```

## 离线单元测试

纯 Python 运动学与碰撞净距测试不依赖 ROS 2 运行时：

```bash
PYTHONPATH="$PWD/src/openarm_bimanual_traj" pytest -v src/openarm_bimanual_traj/test/test_kinematics.py
```




## 许可与致谢
感谢 [Enactic OpenArm](https://github.com/enactic/openarm) 提供的开源机械臂模型与 ROS 2 驱动。

相关文档：[OpenArm ROS 2 文档](https://docs.openarm.dev/software/ros2/install) · [MoveIt 2 Humble](https://moveit.picknik.ai/humble/index.html) · [ros2_control](https://control.ros.org/humble/index.html)
