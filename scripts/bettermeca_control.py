"""Scan CSV mask contours by moving through IK solutions of reachable waypoints.

Pipeline: CSV points -> contours -> 2 cm waypoints -> base_link poses
-> IK per waypoint -> contiguous reachable runs -> FollowJointTrajectory
goals sent to MecaController.

Flags:
  --first-contour-only   only scan the largest contour
  --dry-run              report reachability, send no motion
"""
import csv
import math
import sys
from pathlib import Path

import mecademicpy.robot as mdr
import numpy as np
import rclpy
import tf2_ros
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped with tf_buffer.transform)
from rclpy.action import ActionServer
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time

from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PointStamped, PoseStamped
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionIK

try:
    # Only needed for hand-eye sampling; needs the workspace install/ sourced.
    from easy_handeye2_msgs.srv import TakeSample
except ImportError:
    TakeSample = None

CSV_PATH = (Path.home() / "meca_project/meca_control_for_phantom_scans/"
            "src/cameralib/yolo_stuff/model_training_images/"
            "3d_point_datav1.csv")

POINT_FRAME = "phantom_camera"
BASE_FRAME = "base_link"
PLANNING_GROUP = "meca_arm"
END_EFFECTOR_LINK = "link_6"
ARM_JOINTS = [f"meca_axis_{i}" for i in range(1, 7)]

ROBOT_IP = "192.168.1.101"
REAL_JOINT_VEL_PERCENT = 10.0   # start slow
REAL_BLENDING_PERCENT = 50.0

CONTOUR_BREAK_M = 0.05
WAYPOINT_SPACING_M = 0.02
CONTOUR_DUPLICATE_MEAN_M = 0.015
CONTOUR_DUPLICATE_MAX_M = 0.03
SURFACE_CLEARANCE_M = 0.02
# A bigger joint change than this between neighbouring waypoints means IK
# flipped configuration, so the run is split there instead of swinging the arm.
MAX_JOINT_STEP_RAD = math.radians(30)


class MecaController(Node):
    """Owns the mecademicpy connection to the real Meca500.

    Used directly by replay_on_real_arm(), and also serves
    meca_controller/follow_joint_trajectory if you spin it as a node.
    """

    def __init__(self):
        super().__init__("meca_controller")
        self.declare_parameter("robot_ip", ROBOT_IP)

        self.robot = mdr.Robot()
        self.robot.Connect(
            address=self.get_parameter("robot_ip").value,
            disconnect_on_exception=False,
        )
        self.robot.ActivateRobot()
        self.robot.Home()
        self.robot.WaitHomed()
        self.robot.SetJointVel(REAL_JOINT_VEL_PERCENT)
        self.robot.SetBlending(REAL_BLENDING_PERCENT)

        self._server = ActionServer(
            self,
            FollowJointTrajectory,
            "meca_controller/follow_joint_trajectory",
            self.execute_cb,
        )
        self._take_sample_client = None
        if TakeSample is not None:
            self._take_sample_client = self.create_client(
                TakeSample,
                "/easy_handeye2/calibration/take_sample",
            )
        self.get_logger().info("Meca500 ready")

    def move_run(self, run, joint_names=ARM_JOINTS):
        """Move through a list of joint positions (radians) and wait until done."""
        # Reorder to meca_axis_1..6 in case the caller's joint order differs.
        order = [list(joint_names).index(name) for name in ARM_JOINTS]
        for positions in run:
            # ROS/MoveIt joints are radians; MoveJoints wants degrees.
            self.robot.MoveJoints(*[math.degrees(positions[i]) for i in order])
        self.robot.WaitIdle(timeout=60.0 + 5.0 * len(run))

    def stop(self):
        """Stop the arm and drop any queued moves."""
        try:
            self.robot.PauseMotion()
            self.robot.ClearMotion()
            self.robot.ResumeMotion()
        except Exception:
            pass

    def execute_cb(self, goal_handle):
        trajectory = goal_handle.request.trajectory
        result = FollowJointTrajectory.Result()
        try:
            self.move_run([point.positions for point in trajectory.points],
                          trajectory.joint_names)
        except Exception as exc:
            self.get_logger().error(f"Trajectory failed: {exc}")
            self.stop()
            result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            result.error_string = str(exc)
            goal_handle.abort()
            return result
        goal_handle.succeed()
        return result


def read_csv(path: Path):
    points = []
    with path.open(newline="", encoding="utf-8-sig") as stream:
        for row in csv.reader(stream):
            try:
                point = tuple(float(value) for value in row[:3])
            except (ValueError, TypeError):
                continue
            #filterring out strays
            if len(point) == 3 and np.isfinite(point).all():
                points.append(point)
    return points


def select_contours(points):
    """Split rows at spatial jumps, then drop repeated captures."""
    if not points:
        raise ValueError(f"No numeric XYZ points found in {CSV_PATH}")
    contours, contour = [], [points[0]]
    for point in points[1:]:
        if math.dist(contour[-1], point) > CONTOUR_BREAK_M:
            contours.append(contour)
            contour = [point]
        else:
            contour.append(point)
    contours.append(contour)

    unique = []
    #filterring out duplicate contours that are very close to each other using mean, might switch to min distance or correlation shite
    for contour in contours:
        mean = np.mean(np.asarray(contour, dtype=float), axis=0)
        if not unique or math.dist(mean, np.mean(np.asarray(unique[-1], dtype=float), axis=0)) > CONTOUR_DUPLICATE_MEAN_M:
            unique.append(contour)
    return unique


def contour_waypoints(contour):
    """2 cm arc-length samples, pushed SURFACE_CLEARANCE_M outward. Spline stuff will probably be better"""

    length = sum(math.dist(a, b) for a, b in zip(contour, contour[1:]))

    count = max(2, math.ceil(length / WAYPOINT_SPACING_M) + 1)
    center = np.median(np.asarray(contour, dtype=float), axis=0)

    distances = [0.0]
    for a, b in zip(contour, contour[1:]):
        distances.append(distances[-1] + math.dist(a, b))

    spaces = np.linspace(0, length, count)

    arr = np.asarray(contour, dtype=float)
    interpolated = np.column_stack([
        np.interp(spaces, distances, arr[:, axis]) for axis in range(3)
    ])

    waypoints = []
    #did not do the math here so do not trust it yet
    for point in interpolated:
        vector = point - center
        norm = np.linalg.norm(vector)
        waypoints.append(point if norm == 0 else point + vector / norm * SURFACE_CLEARANCE_M)
    return waypoints


def to_base_pose(tf_buffer, point, orientation):
    """Return PoseStamped in base_link frame for a point in phantom_camera frame."""
    stamped = PointStamped()
    stamped.header.frame_id = POINT_FRAME
    stamped.header.stamp = Time().to_msg()
    stamped.point.x, stamped.point.y, stamped.point.z = map(float, point)
    in_base = tf_buffer.transform(stamped, BASE_FRAME, timeout=Duration(seconds=2.0))
    pose = PoseStamped()
    pose.header.frame_id = BASE_FRAME
    pose.pose.position = in_base.point
    pose.pose.orientation = orientation
    return pose


def query_ik(node, client, pose, seed=None):
    """Return arm joint positions for pose, or None if unreachable."""
    request = GetPositionIK.Request()
    ik = request.ik_request
    ik.group_name = PLANNING_GROUP
    ik.ik_link_name = END_EFFECTOR_LINK
    ik.pose_stamped = pose
    ik.timeout = Duration(seconds=0.2).to_msg()
    ik.avoid_collisions = True
    if seed is not None:
        # Seeding with the previous solution keeps neighbouring waypoints
        # in the same arm configuration.
        ik.robot_state.is_diff = True
        ik.robot_state.joint_state.name = list(ARM_JOINTS)
        ik.robot_state.joint_state.position = list(seed)

    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=0.75)
    result = future.result() if future.done() else None
    if result is None or result.error_code.val != MoveItErrorCodes.SUCCESS:
        return None
    solution = dict(zip(result.solution.joint_state.name,
                        result.solution.joint_state.position))
    return [solution[name] for name in ARM_JOINTS]


def filter_reachable_segments(node, client, poses):
    """Split waypoints into runs of consecutive IK solutions with no gaps or flips."""
    runs, run, reached = [], [], 0
    for pose in poses:
        joints = query_ik(node, client, pose, seed=run[-1] if run else None)
        if joints is None:
            if run:
                runs.append(run)
            run = []
            continue
        reached += 1
        if run and max(abs(a - b) for a, b in zip(joints, run[-1])) > MAX_JOINT_STEP_RAD:
            runs.append(run)
            run = []
        run.append(joints)
    if run:
        runs.append(run)

    node.get_logger().info(f"IK found {reached}/{len(poses)} reachable waypoints")
    return [r for r in runs if len(r) >= 2]


def duplicate_contour_filter(contours):
    """Filter out duplicate contours that are very close to each other using mean distance."""
    #i got 98 cotours and was like what the shit
    #so mean it all again
    unique = []
    for contour in contours:
        mean = np.mean(np.asarray(contour, dtype=float), axis=0)
        is_duplicate = any(
            math.dist(mean, np.mean(np.asarray(kept, dtype=float), axis=0)) < CONTOUR_DUPLICATE_MEAN_M
            for kept in unique
        )
        if not is_duplicate:
            unique.append(contour)
    return unique


def plan_runs():
    """CSV -> contours -> IK. Returns [(label, run), ...] of reachable joint runs.
    Needs demo.launch for /compute_ik and TF; nothing is executed in sim."""
    rclpy.init(args=sys.argv)
    node = rclpy.create_node("meca_scan_route")
    tf_node = rclpy.create_node("meca_scan_route_tf")
    completed = []
    try:
        contours = select_contours(read_csv(CSV_PATH))
        contours = duplicate_contour_filter(contours)
        if "--first-contour-only" in sys.argv:
            contours = contours[:1]
        print(f"Found {len(contours)} distinct contours")

        tf_buffer = tf2_ros.Buffer()
        tf2_ros.TransformListener(tf_buffer, tf_node, spin_thread=True)
        tip = tf_buffer.lookup_transform(
            BASE_FRAME, END_EFFECTOR_LINK, Time(), timeout=Duration(seconds=2.0)
        )
        orientation = tip.transform.rotation  # hold current tool orientation

        ik_client = node.create_client(GetPositionIK, "/compute_ik")
        if not ik_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("MoveIt /compute_ik service is unavailable (is demo.launch running?)")

        for c_index, contour in enumerate(contours, start=1):
            poses = [to_base_pose(tf_buffer, positions, orientation)
                     for positions in contour_waypoints(contour)]
            runs = filter_reachable_segments(node, ik_client, poses)
            print(f"Contour {c_index}: {len(poses)} waypoints, "
                  f"{len(runs)} reachable runs "
                  f"({[len(r) for r in runs]} points each)")

            for r_index, run in enumerate(runs, start=1):
                completed.append((f"contour {c_index} run {r_index}", run))
        return completed
    finally:
        tf_node.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def replay_on_real_arm(completed):
    """Send the planned joint runs to the physical Meca500."""
    # plan_runs() shut rclpy down, so start a fresh context for the real arm.
    rclpy.init()
    print(f"Connecting to Meca500 at {ROBOT_IP}")
    controller = MecaController()
    try:
        for label, run in completed:
            print(f"REAL {label}: {len(run)} points")
            controller.move_run(run)
            print(f"REAL {label}: done")
    except BaseException:
        # Ctrl+C or any error: stop the arm before disconnecting.
        controller.stop()
        raise
    finally:
        controller.robot.Disconnect()
        controller.destroy_node()
        rclpy.try_shutdown()


def main():
    completed = plan_runs()

    if "--dry-run" in sys.argv:
        print("Dry run: no motion sent.")
        return
    if not completed:
        print("No reachable runs to send.")
        return

    total = sum(len(run) for _, run in completed)
    answer = input(f"{len(completed)} runs, {total} points. Send to REAL arm at "
                   f"{ROBOT_IP} at {REAL_JOINT_VEL_PERCENT:g}% speed? [y/N] ")
    if answer.strip().lower() != "y":
        print("Not sent to real arm.")
        return
    replay_on_real_arm(completed)


if __name__ == "__main__":
    main()
