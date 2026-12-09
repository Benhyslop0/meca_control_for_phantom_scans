#!/usr/bin/env python3

import math
from platform import node

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from control_msgs.action import FollowJointTrajectory
import mecademicpy.robot as mdr


class MecaController(Node):
    def __init__(self):
        super().__init__("meca_controller")
        self.declare_parameter("robot_ip", "192.168.1.101")

        self.robot = mdr.Robot()
        self.robot.Connect(address=self.get_parameter("robot_ip").value,
                           disconnect_on_exception=False)
        self.robot.ActivateRobot()
        self.robot.Home()
        self.robot.WaitIdle()
        self.robot.SetJointVel(10)  # percent; keep low while testing, how to change velocity

        self._server = ActionServer(
            self,
            FollowJointTrajectory,
            "meca_controller/follow_joint_trajectory",
            self.execute_cb,
        )
        self.get_logger().info("Meca500 ready") # how to send message to terminal

    def execute_cb(self, goal_handle):
        for point in goal_handle.request.trajectory.points:
            joints_deg = [math.degrees(p) for p in point.positions]
            self.robot.MoveJoints(*joints_deg)
        self.robot.WaitIdle()
        goal_handle.succeed()
        return FollowJointTrajectory.Result()


def main():
    rclpy.init()
    
    node = MecaController()
    node.robot.MoveJoints(0, 17.19, 0, 0, 90, 30)
    print("Robot moved to initial position")
    node.robot.MoveJoints(0.0, 0.3, 0.0, 0.0, 1.57, 0.0)
    print("Robot moved to test position")
    node.robot.WaitIdle()
    try:
        rclpy.spin(node)
        
        node.robot.WaitIdle()
    finally:
        node.robot.DeactivateRobot()
        node.robot.Disconnect()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

# Test from another terminal (joint values in radians):
#   ros2 action send_goal /meca_controller/follow_joint_trajectory \
#     control_msgs/action/FollowJointTrajectory \
#     "{trajectory: {joint_names: [j1, j2, j3, j4, j5, j6], \
#       points: [{positions: [0.0, 0.3, 0.0, 0.0, 1.57, 0.0]}]}}" 
#positions are in radians, so 1.57 is 90 degrees. The robot will move to the specified joint positions.