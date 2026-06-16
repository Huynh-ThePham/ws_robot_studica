#!/usr/bin/env bash
# Start ign gazebo + RViz2 (kills any previous stack first).
#
# The simulator runs in the background and the ROS 2 display stack in the
# foreground. A cleanup trap tears down the WHOLE stack (including the
# background simulator) on exit -- Ctrl-C, RViz being closed, or a `ros2 launch`
# shutdown -- so no Gazebo process is ever left running.
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=gpu_env.sh
source "${PKG_DIR}/scripts/gpu_env.sh"
mobile_robot_enable_gpu || true

cleanup() {
  trap - EXIT INT TERM
  bash "${PKG_DIR}/scripts/kill_stack.sh" all >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

bash "${PKG_DIR}/scripts/kill_stack.sh" all

mkdir -p /tmp/mobile_robot_stack
echo "==> Launching ign gazebo (background)..."
bash "${PKG_DIR}/scripts/ign_gazebo.sh" &

echo "==> Waiting for Gazebo process..."
for _ in $(seq 1 30); do
  pgrep -f "[i]gn gazebo" >/dev/null && break
  sleep 1
done
sleep 6

echo "==> Launching ROS 2 display stack..."
bash "${PKG_DIR}/scripts/display_ros2.sh"
