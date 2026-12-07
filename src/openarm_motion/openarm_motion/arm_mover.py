import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
class ArmMover(Node):
    def __init__(self):
        super().__init__('arm_mover')
        self.joints = [f'openarm_left_joint{i}' for i in range(1, 8)]
        self.client = ActionClient(
            self, FollowJointTrajectory,
            '/left_joint_trajectory_controller/follow_joint_trajectory')
    def move_to(self, positions, seconds=3):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.joints
        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start = Duration(sec=seconds)
        goal.trajectory.points = [point]
        self.client.wait_for_server()
        send_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        handle = send_future.result()
        if not handle.accepted:
            self.get_logger().error('Goal rejected')
            return False
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        code = result_future.result().result.error_code
        self.get_logger().info(f'到达目标, error_code={code}')
        return code == 0
def main():
    rclpy.init()
    node = ArmMover()
    home = [0.0] * 7
    pose = [0.3] * 7
    try:
        for i in range(3):
            node.get_logger().info(f'第 {i + 1} 轮')
            node.move_to(pose)
            node.move_to(home)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()
