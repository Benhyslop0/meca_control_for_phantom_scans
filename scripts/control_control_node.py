import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class TestGoalClient(Node):
    def __init__(self):
        super().__init__("test_goal_client")
        self.client = ActionClient(
            self,
            FollowJointTrajectory,
            "meca_controller/follow_joint_trajectory",
        )

    def send_goal(self):
        self.get_logger().info("Waiting for the action server...")
        self.client.wait_for_server()

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["j1", "j2", "j3", "j4", "j5", "j6"]

        point = JointTrajectoryPoint()
        # Positions are radians: 0.5236 rad is approximately 30 degrees.
        point.positions = [0.0, 0.3, 0.0, 0.0, 1.57, 0.5236]
        point.time_from_start = Duration(sec=2, nanosec=0)
        goal.trajectory.points = [point]

        send_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if not goal_handle.accepted:
            self.get_logger().error("Goal was rejected")
            return

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        self.get_logger().info("Goal finished")


def main():
    rclpy.init()
    client = TestGoalClient()
    try:
        client.send_goal()
    finally:
        client.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()