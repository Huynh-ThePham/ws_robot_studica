#!/usr/bin/env bash
# Fuse /wheel_odom + /imu with robot_localization EKF -> /wheel_imu_odom
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG="${PKG_DIR}/config/robot_localization/ekf_wheel_imu.yaml"

source /opt/ros/humble/setup.bash
if [[ -f "${PKG_DIR}/install/setup.bash" ]]; then
  source "${PKG_DIR}/install/setup.bash"
fi

if ! ros2 pkg prefix robot_localization &>/dev/null; then
  echo "ERROR: robot_localization not found. Run: bash scripts/setup_robot_localization.sh" >&2
  exit 1
fi

exec ros2 run robot_localization ekf_node --ros-args \
  --params-file "${CONFIG}" \
  -p use_sim_time:=true \
  -r odometry/filtered:=/wheel_imu_odom
