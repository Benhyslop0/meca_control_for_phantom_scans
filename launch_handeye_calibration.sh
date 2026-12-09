#!/usr/bin/env bash

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Both setup scripts may inspect optional tracing variables. Source them first.
source /opt/ros/lyrical/setup.bash
source "$WORKSPACE/install/setup.bash"

set -euo pipefail

MOCK_HARDWARE="${MOCK_HARDWARE:-true}"
CALIBRATION_NAME="${CALIBRATION_NAME:-meca_camera}"
MARKER_ID="${MARKER_ID:-0}"
MARKER_SIZE="${MARKER_SIZE:-0.0742}"
CAMERA_NAMESPACE="${CAMERA_NAMESPACE:-camera}"
CAMERA_NAME="${CAMERA_NAME:-camera}"
TRACKING_BASE_FRAME="${TRACKING_BASE_FRAME:-camera_color_optical_frame}"
TRACKING_MARKER_FRAME="marker_${MARKER_ID}"
ROBOT_BASE_FRAME="${ROBOT_BASE_FRAME:-base_link}"
ROBOT_EFFECTOR_FRAME="${ROBOT_EFFECTOR_FRAME:-link_6}"

PIDS=()
cleanup() {
  if ((${#PIDS[@]})); then
    kill "${PIDS[@]}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

has_topic() {
  ros2 topic list 2>/dev/null | grep -Fxq "$1"
}

has_action() {
  ros2 action list 2>/dev/null | grep -Fxq "$1"
}

has_node() {
  ros2 node list 2>/dev/null | grep -Fxq "$1"
}

wait_for_topic() {
  local topic="$1"
  local timeout="${2:-30}"
  echo "Waiting for $topic"
  for ((i = 0; i < timeout; i++)); do
    if has_topic "$topic"; then
      echo "Found $topic"
      return 0
    fi
    sleep 1
  done
  echo "Timed out waiting for $topic" >&2
  return 1
}

wait_for_node() {
  local node="$1"
  local timeout="${2:-30}"
  echo "Waiting for node $node"
  for ((i = 0; i < timeout; i++)); do
    if has_node "$node"; then
      echo "Found node $node"
      return 0
    fi
    sleep 1
  done
  echo "Timed out waiting for node $node" >&2
  return 1
}

wait_for_transform() {
  local target_frame="$1"
  local source_frame="$2"
  local timeout="${3:-60}"
  echo "Waiting for TF $target_frame -> $source_frame"
  for ((i = 0; i < timeout; i++)); do
    local output
    output="$(timeout 1s ros2 run tf2_ros tf2_echo \
      "$target_frame" "$source_frame" 2>&1 || true)"
    if [[ "$output" == *"Translation:"* ]]; then
      echo "Found TF $target_frame -> $source_frame"
      return 0
    fi
    sleep 1
  done
  echo "Timed out waiting for TF $target_frame -> $source_frame" >&2
  echo "Check that robot_state_publisher is receiving joint states and publishing the robot TF." >&2
  return 1
}

wait_for_action() {
  local action="$1"
  local timeout="${2:-30}"
  echo "Waiting for $action"
  for ((i = 0; i < timeout; i++)); do
    if has_action "$action"; then
      echo "Found $action"
      return 0
    fi
    sleep 1
  done
  echo "Timed out waiting for $action" >&2
  return 1
}

if ! has_action "/move_action"; then
  echo "Starting Meca500 bringup"
  ros2 launch meca500_bringup demo_meca500.launch.py \
    use_mock_hardware:=${MOCK_HARDWARE} &
  PIDS+=("$!")
fi

wait_for_action "/move_action" 60
wait_for_node "/robot_state_publisher" 60
wait_for_transform "$ROBOT_BASE_FRAME" "$ROBOT_EFFECTOR_FRAME" 60

if ! has_topic "/${CAMERA_NAMESPACE}/${CAMERA_NAME}/color/image_raw"; then
  echo "Starting RealSense color camera"
  ros2 launch realsense2_camera rs_launch.py \
    camera_namespace:=${CAMERA_NAMESPACE} \
    camera_name:=${CAMERA_NAME} \
    enable_color:=true \
    enable_depth:=true \
    publish_tf:=true &
  PIDS+=("$!")
fi

wait_for_topic "/${CAMERA_NAMESPACE}/${CAMERA_NAME}/color/image_raw" 60

if ! ros2 node list 2>/dev/null | grep -Fxq "/aruco_tracker"; then
  echo "Starting ArUco marker tracker"
  ros2 run aruco_opencv aruco_tracker_autostart --ros-args \
    -p cam_base_topic:=/${CAMERA_NAMESPACE}/${CAMERA_NAME}/color/image_raw \
    -p marker_dict:=APRILTAG_25h9 \
    -p image_is_rectified:=false \
    -p marker_size:=${MARKER_SIZE} \
    -p output_frame:=${TRACKING_BASE_FRAME} &
  PIDS+=("$!")
fi

wait_for_topic "/aruco_detections" 30

echo "Starting easy_handeye2 calibration GUI"
echo "Tracking frame: $TRACKING_BASE_FRAME"
echo "Marker frame:   $TRACKING_MARKER_FRAME"
echo "Robot base:     $ROBOT_BASE_FRAME"
echo "Robot effector: $ROBOT_EFFECTOR_FRAME"

ros2 launch easy_handeye2 calibrate.launch.py \
  name:=${CALIBRATION_NAME} \
  calibration_type:=eye_on_base \
  tracking_base_frame:=${TRACKING_BASE_FRAME} \
  tracking_marker_frame:=${TRACKING_MARKER_FRAME} \
  robot_base_frame:=${ROBOT_BASE_FRAME} \
  robot_effector_frame:=${ROBOT_EFFECTOR_FRAME}
