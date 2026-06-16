#!/usr/bin/env bash
# Stop mobile_robot simulation / visualization processes.
#
# Usage:
#   kill_stack.sh          # kill everything (default)
#   kill_stack.sh all
#   kill_stack.sh ign      # ign gazebo only
#   kill_stack.sh display  # RViz2 + ROS2 nodes only
#   kill_stack.sh nav      # RTAB-Map + Nav2 + navigation launch only

set -e

MODE="${1:-all}"
PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# ign_gazebo.sh always launches the generated world from /tmp regardless of the
# source template, so match that path when hunting the running simulator.
WORLD="/tmp/mobile_robot_world.sdf"
PID_DIR="/tmp/mobile_robot_stack"

kill_if_running() {
  local label="$1"
  shift
  local found=0
  for pattern in "$@"; do
    if pgrep -f "${pattern}" >/dev/null 2>&1; then
      found=1
      pkill -f "${pattern}" 2>/dev/null || true
    fi
  done
  if [[ "${found}" -eq 1 ]]; then
    echo "  stopped: ${label}"
  fi
}

kill_pids() {
  [[ -d "${PID_DIR}" ]] || return 0
  for pidfile in "${PID_DIR}"/*.pid; do
    [[ -f "${pidfile}" ]] || continue
    local name
    name="$(basename "${pidfile}" .pid)"
    # ign-only / display-only modes skip unrelated pid files.
    # nav mode must NOT touch the sim/VIO pidfiles (RTAB-Map/Nav2 are launched
    # via ros2 launch and don't write pidfiles here) — skip them all.
    case "${MODE}" in
      ign)
        [[ "${name}" == "ign_gazebo" ]] || continue ;;
      display)
        [[ "${name}" == "ign_gazebo" ]] && continue ;;
      nav)
        continue ;;
    esac
    local pid
    pid="$(cat "${pidfile}" 2>/dev/null || true)"
    if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
      kill "${pid}" 2>/dev/null || true
      pkill -P "${pid}" 2>/dev/null || true
      echo "  stopped pid ${pid} (${name})"
    fi
    rm -f "${pidfile}"
  done
}

kill_ign() {
  kill_if_running "ign gazebo" \
    "[i]gn gazebo.*${WORLD}" \
    "[i]gn gazebo -r.*ws_robot_studica" \
    "[i]gn gazebo server" \
    "[i]gn gazebo gui" \
    "[i]gn-gazebo-server" \
    "[i]gn-gazebo-gui"
}

kill_nav() {
  kill_if_running "stereo_camera_info_relay" \
    "[s]tereo_camera_info_relay.py"

  kill_if_running "stereo_sync" \
    "[s]tereo_sync"

  kill_if_running "RTAB-Map" \
    "[r]tabmap"

  kill_if_running "Nav2" \
    "[c]ontroller_server" \
    "[p]lanner_server" \
    "[b]t_navigator" \
    "[b]ehavior_server" \
    "[s]moother_server" \
    "[v]elocity_smoother" \
    "[w]aypoint_follower" \
    "[l]ifecycle_manager" \
    "[n]avigation.launch.py" \
    "[n]av2.rviz"
}

kill_display() {
  kill_if_running "sim_relay" \
    "[s]im_relay.py"

  kill_if_running "camera_distort" \
    "[c]amera_distort.py"

  kill_if_running "OpenVINS" \
    "[r]un_subscribe_msckf" \
    "[o]penvins.sh"

  kill_if_running "vio_odom_relay" \
    "[v]io_odom_relay.py"

  kill_if_running "wheel_imu EKF" \
    "[w]heel_imu_ekf.sh" \
    "[e]kf_node"

  kill_if_running "ros_gz_image_bridge" \
    "[r]os_gz_image_bridge_stereo.sh" \
    "[r]os_gz_image_bridge_depth.sh" \
    "[r]os_gz_image_bridge.sh" \
    "[i]mage_bridge"

  kill_if_running "ros_gz_bridge" \
    "[p]arameter_bridge" \
    "[r]os_gz_bridge.sh"

  kill_if_running "RViz2" \
    "[r]viz2 -d ${PKG_DIR}/config/display.rviz"

  kill_if_running "robot_state_publisher" \
    "[r]obot_state_publisher"
}

force_kill_remaining() {
  local patterns=()
  case "${MODE}" in
    ign)
      patterns=(
        "[i]gn gazebo.*mobile_robot"
        "[i]gn gazebo server"
        "[i]gn gazebo gui"
        "[i]gn-gazebo-server"
        "[i]gn-gazebo-gui"
      ) ;;
    display)
      patterns=(
        "[s]im_relay.py"
        "[c]amera_distort.py"
        "[r]un_subscribe_msckf"
        "[o]penvins.sh"
        "[v]io_odom_relay.py"
        "[w]heel_imu_ekf.sh"
        "[e]kf_node"
        "[r]os_gz_image_bridge_stereo.sh"
        "[r]os_gz_image_bridge_depth.sh"
        "[i]mage_bridge"
        "[p]arameter_bridge"
        "[r]viz2 -d.*ws_robot_studica"
        "[r]obot_state_publisher"
      ) ;;
    nav)
      patterns=(
        "[s]tereo_camera_info_relay.py"
        "[r]tabmap"
        "[c]ontroller_server"
        "[p]lanner_server"
        "[b]t_navigator"
        "[b]ehavior_server"
        "[s]moother_server"
        "[v]elocity_smoother"
        "[w]aypoint_follower"
        "[l]ifecycle_manager"
        "[n]avigation.launch.py"
      ) ;;
    all)
      patterns=(
        "[i]gn gazebo.*mobile_robot"
        "[i]gn gazebo server"
        "[i]gn gazebo gui"
        "[i]gn-gazebo-server"
        "[i]gn-gazebo-gui"
        "[s]im_relay.py"
        "[c]amera_distort.py"
        "[r]un_subscribe_msckf"
        "[o]penvins.sh"
        "[v]io_odom_relay.py"
        "[w]heel_imu_ekf.sh"
        "[e]kf_node"
        "[r]os_gz_image_bridge_stereo.sh"
        "[r]os_gz_image_bridge_depth.sh"
        "[i]mage_bridge"
        "[p]arameter_bridge"
        "[r]viz2 -d.*ws_robot_studica"
        "[r]obot_state_publisher"
        "[s]tereo_camera_info_relay.py"
        "[r]tabmap"
        "[c]ontroller_server"
        "[p]lanner_server"
        "[b]t_navigator"
        "[b]ehavior_server"
        "[s]moother_server"
        "[v]elocity_smoother"
        "[w]aypoint_follower"
        "[l]ifecycle_manager"
        "[n]avigation.launch.py"
      ) ;;
  esac
  for pattern in "${patterns[@]}"; do
    if pgrep -f "${pattern}" >/dev/null 2>&1; then
      pkill -9 -f "${pattern}" 2>/dev/null || true
      echo "  force-killed: ${pattern}"
    fi
  done
}

echo "==> Killing mobile_robot stack (${MODE})..."
kill_pids

# Clear orphaned bridge processes from previous sessions. These belong to the
# sim/display stack, NOT to navigation — so skip them in nav mode, otherwise
# "kill_stack.sh nav" would tear down the bridges feeding a running terminal 1.
if [[ "${MODE}" != "nav" ]]; then
  pkill -f "[p]arameter_bridge" 2>/dev/null || true
  pkill -f "[i]mage_bridge" 2>/dev/null || true
fi

case "${MODE}" in
  ign)     kill_ign ;;
  display) kill_display ;;
  nav)     kill_nav ;;
  all)     kill_ign; kill_display; kill_nav ;;
  *)
    echo "Unknown mode: ${MODE} (use: all, ign, display, nav)" >&2
    exit 1
    ;;
esac

sleep 1
force_kill_remaining

# Sweep orphaned FastDDS shared-memory segments. Processes killed with SIGKILL
# leak /dev/shm/fastrtps_* segments; they pile up across sessions and eventually
# break ROS 2 discovery (the bridge runs but nodes never receive /clock etc.).
# Only do this in "all" mode and only once nothing ROS-related is left running,
# so we never yank shm out from under a live node.
if [[ "${MODE}" == "all" ]]; then
  if ! pgrep -x ruby >/dev/null 2>&1 \
     && ! pgrep -f "[r]un_subscribe_msckf" >/dev/null 2>&1 \
     && ! pgrep -f "[p]arameter_bridge" >/dev/null 2>&1 \
     && ! pgrep -f "[r]tabmap" >/dev/null 2>&1; then
    if ls /dev/shm/fastrtps_* >/dev/null 2>&1; then
      rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
      echo "  swept orphaned FastDDS /dev/shm segments"
    fi
  fi
fi

echo "==> Done. Stack is clear (${MODE})."
