#!/usr/bin/env bash
# Verify simulation sensor topics are publishing on ROS 2.
set -eo pipefail

source /opt/ros/humble/setup.bash

TOPICS=(
  /clock /scan /imu /joint_states
  /odom /wheel_odom /ground_truth/odom /ov_msckf/odomimu
  /camera_left /camera_left/image_raw /camera_left/camera_info
  /camera_right /camera_right/image_raw /camera_right/camera_info
  /depth_camera /depth_camera/camera_info /depth_camera/points
)
FAIL=0

echo "==> Checking ROS 2 sensor topics..."
for topic in "${TOPICS[@]}"; do
  if timeout 8 ros2 topic echo "${topic}" --once --spin-time 6 >/dev/null 2>&1; then
    echo "  OK  ${topic}"
  else
    echo "  FAIL ${topic}"
    FAIL=1
  fi
done

if [[ "${FAIL}" -eq 0 ]]; then
  echo "==> All sensor topics OK"
else
  echo "==> Some topics missing (is ign gazebo + display running?)" >&2
  exit 1
fi
