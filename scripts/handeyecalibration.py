#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from control_msgs.action import FollowJointTrajectory
from easy_handeye2_msgs.srv import TakeSample
import mecademicpy.robot as mdr


class MecaController(Node):
    def __init__(self):
        super().__init__("meca_controller")
        self.declare_parameter("robot_ip", "192.168.1.101")

        self.robot = mdr.Robot()
        self.robot.Connect(
            address=self.get_parameter("robot_ip").value,
            disconnect_on_exception=False,
        )
        self.robot.ActivateRobot()
        self.robot.Home()
        self.robot.WaitIdle()
        self.robot.SetJointVel(10)

        self._server = ActionServer(
            self,
            FollowJointTrajectory,
            "meca_controller/follow_joint_trajectory",
            self.execute_cb,
        )
        self._take_sample_client = self.create_client(
            TakeSample,
            "/easy_handeye2/calibration/take_sample",
        )
        self.get_logger().info("Meca500 ready")

    def execute_cb(self, goal_handle):
        for point in goal_handle.request.trajectory.points:
            joints_deg = [math.degrees(position) for position in point.positions]
            self.robot.MoveJoints(*joints_deg)
        self.robot.WaitIdle()
        goal_handle.succeed()
        return FollowJointTrajectory.Result()


def main():
    rclpy.init()

    node = MecaController()
    initial_pose = [0.0, 17.19, 0.0, 0.0, 90.0, 30.0]
    handeye_poses = [
        [10.0, 17.0, 0.0, 0.0, 90.0, 30.0],
        [-10.0, 17.0, 0.0, 0.0, 90.0, 30.0],
        [20.0, 20.0, -5.0, 5.0, 85.0, 30.0],
        [-20.0, 20.0, -5.0, -5.0, 85.0, 30.0],
        [0.0, 25.0, 5.0, 0.0, 95.0, 30.0],
        [0.0, 10.0, -10.0, 0.0, 80.0, 30.0],
        [15.0, 25.0, -10.0, 10.0, 85.0, 45.0],
        [-15.0, 25.0, -10.0, -10.0, 85.0, 15.0],
        [25.0, 15.0, -15.0, 15.0, 75.0, 60.0],
        [-25.0, 15.0, -15.0, -15.0, 75.0, 0.0],
        [20.0, 10.0, -20.0, 20.0, 70.0, 75.0],
        [-20.0, 10.0, -20.0, -20.0, 70.0, -15.0],
        [0.0, 30.0, 10.0, 0.0, 100.0, 30.0],
        [0.0, 5.0, 15.0, 0.0, 70.0, 30.0],
        [10.0, 30.0, 15.0, -15.0, 100.0, 50.0],
        [-10.0, 30.0, 15.0, 15.0, 100.0, 10.0],
        [20.0, 20.0, 10.0, 20.0, 80.0, -20.0],
        [-20.0, 20.0, 10.0, -20.0, 80.0, -40.0],
    ]

    node.get_logger().info("Moving to hand-eye initial pose")
    node.robot.MoveJoints(*initial_pose)
    node.robot.WaitIdle()

    if not node._take_sample_client.wait_for_service(timeout_sec=10.0):
        raise RuntimeError(
            "EasyHandEye take_sample service not available; "
            "start calibrate.launch.py first"
        )

    sample_delay_seconds = 3.0
    for index, pose in enumerate(handeye_poses, start=1):
        node.get_logger().info(
            f"Hand-eye pose {index}/{len(handeye_poses)}: {pose}"
        )
        node.robot.MoveJoints(*pose)
        node.robot.WaitIdle()
        node.get_logger().info(
            f"Pose settled; collecting sample in {sample_delay_seconds:g} seconds"
        )
        time.sleep(sample_delay_seconds)

        future = node._take_sample_client.call_async(TakeSample.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        if not future.done() or future.result() is None:
            node.get_logger().error("EasyHandEye sample timed out")
            continue

        sample_count = len(future.result().samples.samples)
        node.get_logger().info(f"Collected sample {index}; total poses: {sample_count}")

    node.get_logger().info("Returning to hand-eye initial pose")
    node.robot.MoveJoints(*initial_pose)
    node.robot.WaitIdle()

    try:
        rclpy.spin(node)
    finally:
        node.robot.DeactivateRobot()
        node.robot.Disconnect()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

