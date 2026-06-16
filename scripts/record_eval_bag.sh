#!/usr/bin/env bash
# ==========================================================================
# Record ONE rosbag of the raw OpenVINS inputs + ground truth, by driving in
# the Gazebo Teleop panel. Replay it through any config with replay_eval.sh so
# the standard OpenVINS baseline and your improved fork are scored on IDENTICAL
# input -- the proper way to attribute a difference to the algorithm, not the
# drive.
#
# The bag begins with an automatic filter-init wiggle (settle + rotate + drive)
# so OpenVINS dynamic init always has excitation on replay; then YOU drive.
#
# Recorded topics:
#   /clock  /imu  /camera_left  /camera_right
#   /camera_left/camera_info  /camera_right/camera_info  /ground_truth/odom
#
# Usage:   bash scripts/record_eval_bag.sh [BAG_DIR]
# Env:
#   BAG_DIR=...        output bag dir (default /tmp/ov_bags/<timestamp>)
#   WORLD_TEMPLATE=... world (default worlds/vio_campus.sdf; arena: vio_eval.sdf)
# ==========================================================================
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAG_DIR="${1:-${BAG_DIR:-/tmp/ov_bags/$(date +%Y%m%d_%H%M%S)}}"
LOG_DIR="${BAG_DIR}_logs"

# shellcheck source=gpu_env.sh
source "${PKG_DIR}/scripts/gpu_env.sh"
mobile_robot_enable_gpu || true

# Source ROS before launching the sim (ign_gazebo.sh calls xacro).
source /opt/ros/humble/setup.bash
if [[ -f "${PKG_DIR}/install/setup.bash" ]]; then
  source "${PKG_DIR}/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

mkdir -p "$(dirname "${BAG_DIR}")" "${LOG_DIR}"

BAG_PID=""
cleanup() {
  [[ -n "${BAG_PID}" ]] && kill -INT "${BAG_PID}" 2>/dev/null || true
  bash "${PKG_DIR}/scripts/kill_stack.sh" all >/dev/null 2>&1 || true
}
trap cleanup EXIT
bash "${PKG_DIR}/scripts/kill_stack.sh" all >/dev/null 2>&1 || true

echo "========== GENERATE WORLDS =========="
python3 "${PKG_DIR}/scripts/gen_vio_eval_world.py"
python3 "${PKG_DIR}/scripts/gen_vio_campus_world.py"

echo "========== LAUNCH SIM (GUI + Teleop panel) =========="
WORLD_TEMPLATE="${WORLD_TEMPLATE:-${PKG_DIR}/worlds/vio_campus.sdf}" \
  IGN_GUI_CONFIG="${IGN_GUI_CONFIG:-${PKG_DIR}/config/gazebo/gui_teleop.config}" \
  bash "${PKG_DIR}/scripts/ign_gazebo.sh" > "${LOG_DIR}/sim.log" 2>&1 &
sleep 14

echo "========== BRIDGES + RELAY =========="
bash "${PKG_DIR}/scripts/ros_gz_bridge.sh" > "${LOG_DIR}/bridge.log" 2>&1 &
sleep 2
bash "${PKG_DIR}/scripts/ros_gz_image_bridge_stereo.sh" > "${LOG_DIR}/imgbridge.log" 2>&1 &
python3 "${PKG_DIR}/scripts/wait_for_sim.py" 90
python3 "${PKG_DIR}/scripts/sim_relay.py" --ros-args -p use_sim_time:=true \
  > "${LOG_DIR}/relay.log" 2>&1 &
sleep 2

echo "========== START BAG RECORD =========="
echo "  -> ${BAG_DIR}"
ros2 bag record -o "${BAG_DIR}" \
  /clock /imu /camera_left /camera_right \
  /camera_left/camera_info /camera_right/camera_info /ground_truth/odom \
  > "${LOG_DIR}/bag.log" 2>&1 &
BAG_PID=$!
sleep 3

echo "========== FILTER-INIT WIGGLE (auto, recorded) =========="
# Seeds the bag with excitation so OpenVINS dynamic init always works on replay.
python3 "${PKG_DIR}/scripts/openvins_init_motion.py" --ros-args -p use_sim_time:=true || true

cat <<'EOF'

############################################################
#                                                          #
#                       S T A R T                          #
#                                                          #
############################################################
  Recording the SENSOR BAG now. Drive in the Gazebo "Teleop" panel:

   * Forward velocity ~0.35 m/s, small angular ~0.3 rad/s.
   * Drive a smooth oval ~2-4 m wide, then return near the start
     to close the loop. KEEP MOVING FORWARD while you turn
     (no pure in-place spin -> that breaks VIO).
   * Aim for a LONG drive (>= ~90 m / a few minutes) so all RPE
     segments (8..40 m) are populated.

  This single bag will be replayed through BOTH the standard
  OpenVINS baseline and your improved fork, N times each.

  >>> When FINISHED, come back HERE and press ENTER <<<
      (stops + closes the bag).
############################################################

EOF

trap 'echo' INT
read -r _ || true
trap - INT
echo "[finishing -- closing the bag...]"

echo "========== STOP BAG RECORD =========="
kill -INT "${BAG_PID}" 2>/dev/null || true
wait "${BAG_PID}" 2>/dev/null || true
BAG_PID=""
sleep 1

echo "========== DONE =========="
echo "  Bag:  ${BAG_DIR}"
du -sh "${BAG_DIR}" 2>/dev/null || true
echo
echo "Next -- standard OpenVINS vs your improved fork on this SAME bag (N=8 each):"
echo "  bash scripts/compare_runs.sh ${BAG_DIR} 8 \\"
echo "      baseline:studica_sim_baseline \\"
echo "      fork:studica_sim_baseline:/path/to/fork_ws/install/setup.bash"
echo "or replay a single config once:"
echo "  bash scripts/replay_eval.sh ${BAG_DIR} studica_sim_baseline"
