#!/usr/bin/env python3
"""Plan a slow Cartesian scan along one CSV mask contour."""
import csv
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
import tf2_ros
from rclpy.duration import Duration
from rclpy.time import Time

from geometry_msgs.msg import PointStamped, Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from tf2_geometry_msgs import do_transform_point
from rclpy.action import ActionClient
from scipy.spatial.transform import Rotation

CSV_PATH = (Path.home() / "meca_project/meca_control_for_phantom_scans/"
            "src/cameralib/yolo_stuff/model_training_images/"
            "3d_point_datav1.csv")

POINT_FRAME = "phantom_camera"
BASE_FRAME = "base_link"
PLANNING_GROUP = "meca_arm"
END_EFFECTOR_LINK = "link_6"
CONTOUR_BREAK_M = 0.05
WAYPOINT_SPACING_M = 0.02
# These tolerances merge repeated captures without collapsing distinct outlines.
CONTOUR_DUPLICATE_MEAN_M = 0.015
CONTOUR_DUPLICATE_MAX_M = 0.03
PATH_CHUNK_WAYPOINTS = 10
SURFACE_CLEARANCE_M = 0.02
MIN_CARTESIAN_FRACTION = 0.95
# Previous sparse route setting: MAX_WAYPOINTS = 20
DIAGNOSTIC_REPORT = Path(__file__).with_name("meca_route_ik_diagnostic.csv")

# Previous MoveItPy setup retained as inactive reference. The active script now
# uses the services and action provided by the already-running move_group.
# def build_moveit_config():
#     robot_description = (
#         Path(get_package_share_directory("meca500_description"))
#         / "urdf"
#         / "meca500.urdf.xacro"
#     )
#     return MoveItConfigsBuilder("meca500", package_name="meca500_moveit_config")


def read_numeric_points(path: Path):
    points = []
    with path.open(newline="", encoding="utf-8-sig") as stream:
        for row in csv.reader(stream):
            try:
                point = tuple(float(value) for value in row[:3])
            except (ValueError, TypeError):
                continue
            if len(point) == 3 and np.isfinite(point).all():
                points.append(point)
    return points

#new
def select_contours(points):
    """Split CSV rows at spatial jumps, then discard repeated captures."""
    if not points:
        raise ValueError(f"No numeric XYZ points found in {CSV_PATH}")

    contours = []
    contour = [points[0]]
    for point in points[1:]:
        if math.dist(contour[-1], point) > CONTOUR_BREAK_M:
            contours.append(contour)
            contour = [point]
        else:
            contour.append(point)
    contours.append(contour)

    unique_contours = []
    for contour in sorted(contours, key=len, reverse=True):
        if len(contour) < 2:
            continue
        if not any(contours_are_duplicates(contour, kept) for kept in unique_contours):
            unique_contours.append(contour)
    return unique_contours


def resample_contour(contour, sample_count=12):
    points = np.asarray(contour, dtype=float)
    segment_lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    distances = np.concatenate(([0.0], np.cumsum(segment_lengths)))
    if distances[-1] == 0.0:
        return np.repeat(points[:1], sample_count, axis=0)
    samples = np.linspace(0.0, distances[-1], sample_count)
    return np.column_stack([
        np.interp(samples, distances, points[:, axis])
        for axis in range(3)
    ])


def contours_are_duplicates(first, second):
    # Resampling makes this comparison robust to different point counts/directions.
    first_samples = resample_contour(first)
    second_samples = resample_contour(second)
    distances = np.linalg.norm(
        first_samples[:, None, :] - second_samples[None, :, :], axis=2
    )
    first_to_second = distances.min(axis=1)
    second_to_first = distances.min(axis=0)
    mean_distance = (first_to_second.mean() + second_to_first.mean()) / 2.0
    max_distance = max(first_to_second.max(), second_to_first.max())
    return (
        mean_distance < CONTOUR_DUPLICATE_MEAN_M
        and max_distance < CONTOUR_DUPLICATE_MAX_M
    )

#new
def sample_contour(contour):
    # Uniform arc-length samples avoid dense clusters from uneven CSV spacing.
    length = sum(math.dist(first, second) for first, second in zip(contour, contour[1:]))
    sample_count = max(2, math.ceil(length / WAYPOINT_SPACING_M) + 1)
    return resample_contour(contour, sample_count).tolist()

#new
def offset_from_surface(points, contour):
    # Keep the scan path slightly outside the sampled outline rather than on it.
    center = np.median(np.asarray(contour), axis=0)
    offset_points = []
    for point in points:
        vector = np.asarray(point) - center
        length = np.linalg.norm(vector)
        if length == 0:
            offset_points.append(point)
            continue
        offset = vector / length * SURFACE_CLEARANCE_M
        offset_points.append(tuple(np.asarray(point) + offset))
    return offset_points

#new
def transform_point(tf_buffer, point):
    # CSV coordinates use the virtual optical frame; MoveIt goals use base_link.
    cloud_point = PointStamped()
    cloud_point.header.frame_id = POINT_FRAME
    cloud_point.header.stamp = Time().to_msg()
    cloud_point.point.x, cloud_point.point.y, cloud_point.point.z = point
    return tf_buffer.transform(
        cloud_point,
        BASE_FRAME,
        timeout=Duration(seconds=2.0),
    )


def filter_reachable_segments(node, poses):
    # Keep only adjacent IK-valid poses so the scan never jumps across a gap.
    ik_client = node.create_client(GetPositionIK, "/compute_ik")
    if not ik_client.wait_for_service(timeout_sec=10.0):
        raise RuntimeError("MoveIt /compute_ik service is unavailable")

    reachable = []
    for pose in poses:
        request = GetPositionIK.Request()
        request.ik_request.group_name = PLANNING_GROUP
        request.ik_request.ik_link_name = END_EFFECTOR_LINK
        request.ik_request.pose_stamped = pose
        request.ik_request.timeout = Duration(seconds=0.25).to_msg()
        request.ik_request.avoid_collisions = True

        future = ik_client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
        result = future.result() if future.done() else None
        reachable.append(
            result is not None
            and result.error_code.val == MoveItErrorCodes.SUCCESS
        )

    runs = []
    run = []
    for pose, is_reachable in zip(poses, reachable):
        if is_reachable:
            run.append(pose)
        elif run:
            runs.append(run)
            run = []
    if run:
        runs.append(run)

    node.get_logger().info(
        f"IK found {sum(reachable)}/{len(poses)} reachable waypoints"
    )
    return [run for run in runs if len(run) >= 2]


def query_ik(node, client, pose):
    request = GetPositionIK.Request()
    request.ik_request.group_name = PLANNING_GROUP
    request.ik_request.ik_link_name = END_EFFECTOR_LINK
    request.ik_request.pose_stamped = pose
    request.ik_request.timeout = Duration(seconds=0.2).to_msg()
    request.ik_request.avoid_collisions = True

    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=0.75)
    if not future.done() or future.result() is None:
        return "TIMEOUT"
    code = future.result().error_code.val
    if code == MoveItErrorCodes.SUCCESS:
        return "REACHABLE"
    return str(code)


def diagnose_points(node, contours, tf_buffer, tip_transform):
    # Diagnostic mode probes IK alternatives only; it sends no motion goals.
    client = node.create_client(GetPositionIK, "/compute_ik")
    if not client.wait_for_service(timeout_sec=10.0):
        raise RuntimeError("MoveIt /compute_ik service is unavailable")

    current_rotation = Rotation.from_quat([
        tip_transform.rotation.x,
        tip_transform.rotation.y,
        tip_transform.rotation.z,
        tip_transform.rotation.w,
    ])
    current_position = np.array([
        tip_transform.translation.x,
        tip_transform.translation.y,
        tip_transform.translation.z,
    ])
    orientation_probes = [
        ("tool_x_-30deg", (-30, 0, 0)),
        ("tool_x_+30deg", (30, 0, 0)),
        ("tool_y_-30deg", (0, -30, 0)),
        ("tool_y_+30deg", (0, 30, 0)),
        ("tool_z_-30deg", (0, 0, -30)),
        ("tool_z_+30deg", (0, 0, 30)),
    ]
    rows = []

    for contour_index, contour in enumerate(contours, start=1):
        points = offset_from_surface(sample_contour(contour), contour)
        center = np.median(np.asarray(contour, dtype=float), axis=0)
        for point_index, point in enumerate(points, start=1):
            point_in_base = transform_point(tf_buffer, point).point
            xyz = np.array([point_in_base.x, point_in_base.y, point_in_base.z])
            baseline_pose = PoseStamped()
            baseline_pose.header.frame_id = BASE_FRAME
            baseline_pose.pose.position = point_in_base
            baseline_pose.pose.orientation = tip_transform.rotation
            baseline_result = query_ik(node, client, baseline_pose)

            row = {
                "contour": contour_index,
                "waypoint": point_index,
                "csv_x": point[0],
                "csv_y": point[1],
                "csv_z": point[2],
                "base_x": xyz[0],
                "base_y": xyz[1],
                "base_z": xyz[2],
                "baseline_ik": baseline_result,
                "alternative": "",
                "alternative_x": "",
                "alternative_y": "",
                "alternative_z": "",
                "alternative_ik": "",
            }
            if baseline_result == "TIMEOUT":
                row["alternative_ik"] = "NOT_TESTED_BASELINE_TIMEOUT"
                rows.append(row)
                continue
            if baseline_result == "REACHABLE":
                row["alternative_ik"] = "BASELINE_REACHABLE"
                rows.append(row)
                continue

            for label, euler_degrees in orientation_probes:
                delta_rotation = Rotation.from_euler(
                    "xyz", euler_degrees, degrees=True
                )
                quaternion = (current_rotation * delta_rotation).as_quat()
                candidate = PoseStamped()
                candidate.header.frame_id = BASE_FRAME
                candidate.pose.position = point_in_base
                (
                    candidate.pose.orientation.x,
                    candidate.pose.orientation.y,
                    candidate.pose.orientation.z,
                    candidate.pose.orientation.w,
                ) = map(float, quaternion)
                result = query_ik(node, client, candidate)
                if result == "REACHABLE":
                    row["alternative"] = label
                    row["alternative_x"], row["alternative_y"], row["alternative_z"] = xyz
                    row["alternative_ik"] = result
                    break
            else:
                toward_base = -xyz
                toward_tcp = current_position - xyz
                directions = [
                    ("shift_toward_base", toward_base),
                    ("shift_toward_current_tcp", toward_tcp),
                ]
                found_alternative = False
                for label, direction in directions:
                    magnitude = np.linalg.norm(direction)
                    if magnitude == 0:
                        continue
                    unit_direction = direction / magnitude
                    for distance in (0.03, 0.06):
                        shifted_xyz = xyz + unit_direction * distance
                        candidate = PoseStamped()
                        candidate.header.frame_id = BASE_FRAME
                        candidate.pose.position.x = float(shifted_xyz[0])
                        candidate.pose.position.y = float(shifted_xyz[1])
                        candidate.pose.position.z = float(shifted_xyz[2])
                        candidate.pose.orientation = tip_transform.rotation
                        result = query_ik(node, client, candidate)
                        if result == "REACHABLE":
                            row["alternative"] = f"{label}_{distance:.2f}m"
                            row["alternative_x"], row["alternative_y"], row["alternative_z"] = shifted_xyz
                            row["alternative_ik"] = result
                            found_alternative = True
                            break
                    if found_alternative:
                        break
                if not found_alternative:
                    row["alternative_ik"] = "NO_TESTED_ALTERNATIVE_REACHED"
            rows.append(row)
        node.get_logger().info(
            f"Diagnosed contour {contour_index}/{len(contours)}"
        )

    fieldnames = list(rows[0]) if rows else []
    with DIAGNOSTIC_REPORT.open("w", newline="", encoding="utf-8") as report:
        writer = csv.DictWriter(report, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    reachable = sum(row["baseline_ik"] == "REACHABLE" for row in rows)
    alternatives = sum(row["alternative_ik"] == "REACHABLE" for row in rows)
    node.get_logger().info(
        f"Diagnostic complete: {reachable} baseline points reachable, "
        f"{alternatives} additional points had a tested alternative. "
        f"Report: {DIAGNOSTIC_REPORT}"
    )


def execute_trajectory(node, client, trajectory):
    goal = ExecuteTrajectory.Goal()
    goal.trajectory = trajectory
    goal.controller_names = ["meca_position_controller"]
    goal_future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, goal_future, timeout_sec=10.0)
    if not goal_future.done() or not goal_future.result().accepted:
        return False

    result_future = goal_future.result().get_result_async()
    rclpy.spin_until_future_complete(node, result_future, timeout_sec=60.0)
    return (
        result_future.done()
        and result_future.result() is not None
        and result_future.result().result.error_code.val == MoveItErrorCodes.SUCCESS
    )


def plan_and_execute_cartesian_segment(
    node, path_client, execute_client, poses, label
):
    # Subdivide partial paths until valid local segments remain; never execute partial replies.
    request = GetCartesianPath.Request()
    request.header.frame_id = BASE_FRAME
    request.header.stamp = Time().to_msg()
    request.group_name = PLANNING_GROUP
    request.link_name = END_EFFECTOR_LINK
    request.waypoints = [pose.pose for pose in poses]
    request.max_step = 0.005
    request.jump_threshold = 0.0
    request.avoid_collisions = True
    request.max_velocity_scaling_factor = 0.05
    request.max_acceleration_scaling_factor = 0.05

    future = path_client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
    response = future.result() if future.done() else None
    if (
        response is not None
        and response.error_code.val == MoveItErrorCodes.SUCCESS
        and response.fraction >= MIN_CARTESIAN_FRACTION
    ):
        if execute_trajectory(node, execute_client, response.solution):
            node.get_logger().info(
                f"{label}: executed {len(poses)} waypoints "
                f"({response.fraction:.1%} complete)"
            )
            return 1, True
        node.get_logger().warning(f"{label}: execution failed")
        return 0, False

    fraction = response.fraction if response is not None else 0.0
    node.get_logger().warning(
        f"{label}: {fraction:.1%} complete for {len(poses)} waypoints"
    )
    if len(poses) <= 2:
        return 0, False

    midpoint = len(poses) // 2
    first_half = plan_and_execute_cartesian_segment(
        node, path_client, execute_client, poses[:midpoint + 1], f"{label}a"
    )
    first_count, first_complete = first_half
    if not first_complete:
        return first_count, False
    second_half = plan_and_execute_cartesian_segment(
        node, path_client, execute_client, poses[midpoint:], f"{label}b"
    )
    second_count, second_complete = second_half
    return first_count + second_count, second_complete


def approach_pose(node, ik_client, move_group_client, execute_client, pose):
    # OMPL moves freely to a run start; Cartesian planning is reserved for tracing it.
    ik_request = GetPositionIK.Request()
    ik_request.ik_request.group_name = PLANNING_GROUP
    ik_request.ik_request.ik_link_name = END_EFFECTOR_LINK
    ik_request.ik_request.pose_stamped = pose
    ik_request.ik_request.timeout = Duration(seconds=0.5).to_msg()
    ik_request.ik_request.avoid_collisions = True
    ik_future = ik_client.call_async(ik_request)
    rclpy.spin_until_future_complete(node, ik_future, timeout_sec=2.0)
    if not ik_future.done() or ik_future.result() is None:
        return False

    ik_result = ik_future.result()
    if ik_result.error_code.val != MoveItErrorCodes.SUCCESS:
        return False

    constraints = Constraints()
    for joint_name, position in zip(
        ik_result.solution.joint_state.name,
        ik_result.solution.joint_state.position,
    ):
        if not joint_name.startswith("meca_axis_"):
            continue
        constraint = JointConstraint()
        constraint.joint_name = joint_name
        constraint.position = position
        constraint.tolerance_above = 0.01
        constraint.tolerance_below = 0.01
        constraint.weight = 1.0
        constraints.joint_constraints.append(constraint)
    if not constraints.joint_constraints:
        return False

    goal = MoveGroup.Goal()
    goal.request.group_name = PLANNING_GROUP
    goal.request.pipeline_id = "ompl"
    goal.request.planner_id = "RRTConnectkConfigDefault"
    goal.request.allowed_planning_time = 5.0
    goal.request.num_planning_attempts = 3
    goal.request.max_velocity_scaling_factor = 0.05
    goal.request.max_acceleration_scaling_factor = 0.05
    goal.request.goal_constraints = [constraints]
    goal.planning_options.plan_only = True

    plan_future = move_group_client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, plan_future, timeout_sec=10.0)
    if not plan_future.done() or not plan_future.result().accepted:
        return False

    result_future = plan_future.result().get_result_async()
    rclpy.spin_until_future_complete(node, result_future, timeout_sec=20.0)
    if not result_future.done() or result_future.result() is None:
        return False

    result = result_future.result().result
    if result.error_code.val != MoveItErrorCodes.SUCCESS:
        return False
    return execute_trajectory(node, execute_client, result.planned_trajectory)


def main():
    rclpy.init(args=sys.argv)
    node = rclpy.create_node("meca_py_pose_goal_node")
    tf_node = None
    try:
        logger = node.get_logger()
        contours = select_contours(read_numeric_points(CSV_PATH))
        if "--first-contour-only" in sys.argv:
            contours = contours[:1]
        logger.info(
            f"Found {len(contours)} distinct CSV contours after deduplicating captures"
        )

        tf_buffer = tf2_ros.Buffer()
        tf_node = rclpy.create_node("meca_route_tf_listener")
        tf_listener = tf2_ros.TransformListener(
            tf_buffer, tf_node, spin_thread=True
        )

        tip_transform = tf_buffer.lookup_transform(
            BASE_FRAME, END_EFFECTOR_LINK, Time(), timeout=Duration(seconds=2.0)
        )
        if "--diagnose" in sys.argv:
            diagnose_points(node, contours, tf_buffer, tip_transform.transform)
            return

        path_client = node.create_client(GetCartesianPath, "/compute_cartesian_path")
        if not path_client.wait_for_service(timeout_sec=10.0):
            logger.error("MoveIt /compute_cartesian_path service is unavailable")
            return

        execute_client = ActionClient(
            node, ExecuteTrajectory, "/execute_trajectory"
        )
        if not execute_client.wait_for_server(timeout_sec=10.0):
            logger.error("MoveIt /execute_trajectory action is unavailable")
            return
        ik_client = node.create_client(GetPositionIK, "/compute_ik")
        move_group_client = ActionClient(node, MoveGroup, "/move_action")
        if not ik_client.wait_for_service(timeout_sec=10.0):
            logger.error("MoveIt /compute_ik service is unavailable")
            return
        if not move_group_client.wait_for_server(timeout_sec=10.0):
            logger.error("MoveIt /move_action is unavailable")
            return

        executed_segments = 0
        # Repeated CSV captures can produce the same reachable path more than once.
        attempted_scan_runs = []
        for contour_index, contour in enumerate(contours, start=1):
            points = offset_from_surface(sample_contour(contour), contour)
            target_poses = []
            for point in points:
                point_in_base = transform_point(tf_buffer, point)
                pose = PoseStamped()
                pose.header.frame_id = BASE_FRAME
                pose.pose.position = point_in_base.point
                pose.pose.orientation = tip_transform.transform.rotation
                target_poses.append(pose)

            logger.info(
                f"Contour {contour_index}/{len(contours)}: "
                f"{len(target_poses)} waypoints at "
                f"{WAYPOINT_SPACING_M * 100:.0f} cm spacing"
            )
            reachable_runs = filter_reachable_segments(node, target_poses)
            if not reachable_runs:
                logger.warning(
                    f"No contiguous reachable run found for contour {contour_index}; "
                    "skipping it"
                )
                continue

            logger.info(
                f"Contour {contour_index}: found {len(reachable_runs)} "
                "contiguous reachable runs"
            )
            stride = PATH_CHUNK_WAYPOINTS - 1
            for run_index, reachable_run in enumerate(reachable_runs, start=1):
                run_points = [
                    (
                        pose.pose.position.x,
                        pose.pose.position.y,
                        pose.pose.position.z,
                    )
                    for pose in reachable_run
                ]
                # Compare paths in the arm frame so duplicate traces are skipped.
                duplicate_of = next(
                    (
                        previous_index
                        for previous_index, previous_run in enumerate(
                            attempted_scan_runs, start=1
                        )
                        if contours_are_duplicates(run_points, previous_run)
                    ),
                    None,
                )
                if duplicate_of is not None:
                    logger.info(
                        f"Skipping contour {contour_index} run {run_index}; "
                        f"it duplicates scan run {duplicate_of}"
                    )
                    continue
                attempted_scan_runs.append(run_points)

                start_index = None
                for candidate_index, candidate_pose in enumerate(reachable_run):
                    logger.info(
                        f"Contour {contour_index} run {run_index}: "
                        f"approach attempt {candidate_index + 1}/{len(reachable_run)}"
                    )
                    if approach_pose(
                        node,
                        ik_client,
                        move_group_client,
                        execute_client,
                        candidate_pose,
                    ):
                        start_index = candidate_index
                        break

                if start_index is None:
                    logger.warning(
                        f"Could not approach contour {contour_index} run {run_index}; "
                        "continuing to the next run"
                    )
                    continue

                run_failed = False
                for chunk_index, start in enumerate(
                    range(start_index, len(reachable_run) - 1, stride), start=1
                ):
                    segment = reachable_run[start:start + PATH_CHUNK_WAYPOINTS]
                    if len(segment) < 2:
                        continue
                    executed_count, segment_complete = plan_and_execute_cartesian_segment(
                        node,
                        path_client,
                        execute_client,
                        segment,
                        f"Contour {contour_index} run {run_index} chunk {chunk_index}",
                    )
                    executed_segments += executed_count
                    if not segment_complete:
                        logger.warning(
                            f"Stopped contour {contour_index} run {run_index} "
                            "at the first infeasible adjacent section"
                        )
                        run_failed = True
                        break
                if run_failed:
                    if run_index < len(reachable_runs):
                        logger.info(
                            f"Continuing with contour {contour_index} "
                            f"run {run_index + 1}"
                        )
                    else:
                        logger.info(
                            f"No further reachable runs in contour {contour_index}"
                        )

        logger.info(f"Completed {executed_segments} Cartesian chunks")
    finally:
        if tf_node is not None and tf_node.context.ok():
            tf_node.destroy_node()
        if node.context.ok():
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# Previous single-row target approach, retained as inactive reference:
# START_ROW = 3
#
# def read_position(path: Path, row_index: int):
#     with path.open(newline="", encoding="utf-8-sig") as stream:
#         rows = list(csv.reader(stream))
#     if len(rows) <= row_index or len(rows[row_index]) < 3:
#         raise ValueError(f"CSV has no XYZ values at row index {row_index}")
#     point = tuple(float(value) for value in rows[row_index][:3])
#     if not np.isfinite(point).all():
#         raise ValueError("CSV position contains NaN or infinity")
#     return point
#
# x, y, z = read_position(CSV_PATH, START_ROW)
# cloud_point = PointStamped()
# cloud_point.header.frame_id = POINT_FRAME
# cloud_point.point.x = x
# cloud_point.point.y = y
# cloud_point.point.z = z
# point_in_base = tf_buffer.transform(cloud_point, BASE_FRAME)
# target = PoseStamped()
# target.header.frame_id = BASE_FRAME
# target.pose.position = point_in_base.point
# target.pose.orientation.x = 0.0
# target.pose.orientation.y = 0.0
# target.pose.orientation.z = 0.0
# target.pose.orientation.w = 1.0
# arm.set_goal_state(pose_stamped_msg=target, pose_link=END_EFFECTOR_LINK)
# plan_result = arm.plan()
# if plan_result:
#     robot.execute(plan_result.trajectory, controllers=[])


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"Could not plan or execute contour route: {exc!r}", file=sys.stderr)
        raise

