#!/usr/bin/env bash
# ==========================================================================
# Canonical "OpenVINS chuan" baseline -- MANUAL DRIVE edition.
#
# YOU drive the robot from the Gazebo window's Teleop panel; the script only
# records the OpenVINS estimate + ground truth and reports the standard VIO
# metrics (ATE + RPE via ov_eval, and evo if installed). Nothing drives the
# robot on its own -- so there is no risk of an auto-pilot steering into a wall.
#
# Flow:
#   1. launches sim (GUI + a docked Teleop panel) + bridges + OpenVINS
#      (config studica_sim_baseline)
#   2. runs a short, safe filter-init motion near the origin, then waits for the
#      filter to converge
#   3. starts the trajectory recorder and prints START
#   4. YOU drive in the Gazebo Teleop panel (publishes /cmd_vel)
#   5. press ENTER back in this terminal to stop recording and print ATE/RPE
#
# Run it in YOUR OWN terminal (it needs a display for the GUI and a keyboard for
# teleop):
#   bash scripts/run_openvins_manual_eval.sh
# Env:
#   OUT_DIR=/tmp/ov_baseline     output dir (est.txt, gt.txt, logs, plots)
#   WORLD_TEMPLATE=...           Gazebo world (default worlds/vio_campus.sdf; the
#                                plain feature arena is worlds/vio_eval.sdf)
#   OPENVINS_CONFIG_DIR=...      OpenVINS config dir (default studica_sim_baseline)
# ==========================================================================
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_DIR="${OUT_DIR:-/tmp/ov_baseline}"
export OPENVINS_CONFIG_DIR="${OPENVINS_CONFIG_DIR:-studica_sim_baseline}"

# shellcheck source=gpu_env.sh
source "${PKG_DIR}/scripts/gpu_env.sh"
mobile_robot_enable_gpu || true

# Source ROS *before* launching the sim: ign_gazebo.sh calls xacro (a ROS tool)
# to expand the robot URDF, so ROS must be on PATH up front.
source /opt/ros/humble/setup.bash
if [[ -f "${PKG_DIR}/install/setup.bash" ]]; then
  source "${PKG_DIR}/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
# ov_eval/evo are built against matplotlib; force a non-interactive backend so
# they print stats and exit instead of blocking on a plot window.
export MPLBACKEND=Agg

mkdir -p "${OUT_DIR}"

REC_PID=""
cleanup() {
  [[ -n "${REC_PID}" ]] && kill -INT "${REC_PID}" 2>/dev/null || true
  bash "${PKG_DIR}/scripts/kill_stack.sh" all >/dev/null 2>&1 || true
}
trap cleanup EXIT

bash "${PKG_DIR}/scripts/kill_stack.sh" all >/dev/null 2>&1 || true

echo "========== GENERATE WORLDS =========="
python3 "${PKG_DIR}/scripts/gen_vio_eval_world.py"
python3 "${PKG_DIR}/scripts/gen_vio_campus_world.py"

echo "========== LAUNCH SIM (with GUI + Teleop panel) =========="
# No GZ_HEADLESS -> ign_gazebo.sh opens the GUI so you can see the robot.
# IGN_GUI_CONFIG adds a docked Teleop panel so you can drive inside Gazebo.
# Default world: vio_campus (synthetic campus). For the plain feature arena use
# WORLD_TEMPLATE=worlds/vio_eval.sdf.
WORLD_TEMPLATE="${WORLD_TEMPLATE:-${PKG_DIR}/worlds/vio_campus.sdf}" \
  IGN_GUI_CONFIG="${IGN_GUI_CONFIG:-${PKG_DIR}/config/gazebo/gui_teleop.config}" \
  bash "${PKG_DIR}/scripts/ign_gazebo.sh" > "${OUT_DIR}/sim.log" 2>&1 &
sleep 14

if ! ros2 pkg prefix ov_eval >/dev/null 2>&1; then
  echo "WARN: ov_eval not built. Build it first:"
  echo "  colcon build --base-paths src/open_vins --packages-select ov_eval"
fi

echo "========== BRIDGE + RELAY + STATE PUBLISHER =========="
bash "${PKG_DIR}/scripts/ros_gz_bridge.sh" > "${OUT_DIR}/bridge.log" 2>&1 &
sleep 2
bash "${PKG_DIR}/scripts/ros_gz_image_bridge_stereo.sh" > "${OUT_DIR}/imgbridge.log" 2>&1 &
python3 "${PKG_DIR}/scripts/wait_for_sim.py" 90

python3 "${PKG_DIR}/scripts/sim_relay.py" --ros-args -p use_sim_time:=true \
  > "${OUT_DIR}/relay.log" 2>&1 &

# robot_state_publisher provides the static base_footprint -> imu_link TF that
# record_vio_traj.py uses to move the estimate into the body frame.
xacro "${PKG_DIR}/urdf/mobile_robot.urdf.xacro" \
  | sed "s|package://mobile_robot|file://${PKG_DIR}|g" \
  > /tmp/mobile_robot_rviz.urdf
python3 - /tmp/mobile_robot_rviz.urdf /tmp/mobile_robot_rviz_params.yaml << 'PY'
import sys
urdf_path, param_path = sys.argv[1], sys.argv[2]
with open(urdf_path) as f:
    urdf = f.read()
with open(param_path, "w") as f:
    f.write("robot_state_publisher:\n  ros__parameters:\n    use_sim_time: true\n    publish_frequency: 50.0\n    robot_description: |\n")
    for line in urdf.splitlines():
        f.write(f"      {line}\n")
PY
ros2 run robot_state_publisher robot_state_publisher \
  --ros-args --params-file /tmp/mobile_robot_rviz_params.yaml \
  > "${OUT_DIR}/rsp.log" 2>&1 &
sleep 2

echo "========== REGEN CALIB + LAUNCH OPENVINS (${OPENVINS_CONFIG_DIR}) =========="
python3 "${PKG_DIR}/scripts/gen_openvins_calib.py"
bash "${PKG_DIR}/scripts/openvins.sh" > "${OUT_DIR}/openvins.log" 2>&1 &
sleep 4
python3 "${PKG_DIR}/scripts/wait_for_stereo_warmup.py" 45 90 || true

echo "========== FILTER-INIT MOTION + WAIT =========="
# Small, safe motion near the origin just to initialise the filter; you take
# over right after. (Open world -> this cannot hit anything.)
python3 "${PKG_DIR}/scripts/openvins_init_motion.py" --ros-args -p use_sim_time:=true || true
if ! python3 "${PKG_DIR}/scripts/wait_for_openvins.py" 120; then
  echo "WARN: OpenVINS slow to init; retrying init motion"
  python3 "${PKG_DIR}/scripts/openvins_init_motion.py" --ros-args -p use_sim_time:=true || true
  python3 "${PKG_DIR}/scripts/wait_for_openvins.py" 60 || true
fi

echo "========== START RECORDER =========="
python3 "${PKG_DIR}/scripts/record_vio_traj.py" \
  --out "${OUT_DIR}" --ros-args -p use_sim_time:=true \
  > "${OUT_DIR}/record.log" 2>&1 &
REC_PID=$!
sleep 1

cat <<'EOF'

############################################################
#                                                          #
#                       S T A R T                          #
#                                                          #
############################################################
  Recording is LIVE. Drive in the Gazebo window's "Teleop" panel:

   1. In the Teleop panel set a forward velocity (e.g. 0.35 m/s)
      and a small angular velocity (e.g. 0.3 rad/s).
   2. Tick "keyboard" and click the 3D view, then drive with the
      arrow keys (or click the on-screen arrows).
   3. Drive a smooth oval ~2-4 m wide around the plaza, then come
      back near the start so the loop closes (drift -> ATE/RPE).

  KEEP MOVING FORWARD while you turn. Do NOT just tap the turn
  arrow on its own: a pure in-place spin has no translation, so
  VIO loses scale and the estimate blows up (that was the old
  divergence). Forward + gentle turn = good VIO.

  >>> When FINISHED, come back HERE and press ENTER <<<
      (stops recording and prints ATE/RPE).
############################################################

EOF

# Drive happens in the Gazebo window; this terminal just waits for you to finish.
# A Ctrl-C here is treated as "finish" (not abort) so metrics still run.
trap 'echo' INT
read -r _ || true
trap - INT
echo "[finishing -- computing metrics...]"

echo "========== STOP RECORDER =========="
kill -INT "${REC_PID}" 2>/dev/null || true
wait "${REC_PID}" 2>/dev/null || true
REC_PID=""

EST="${OUT_DIR}/est.txt"
GT="${OUT_DIR}/gt.txt"

echo "========== ATE / RPE (ov_eval) =========="
if ros2 pkg prefix ov_eval >/dev/null 2>&1 && [[ -s "${EST}" && -s "${GT}" ]]; then
  for mode in posyaw se3; do
    echo "----- ov_eval error_singlerun ${mode} (align ${mode}) -----"
    timeout 90 ros2 run ov_eval error_singlerun "${mode}" "${GT}" "${EST}" || true
  done
else
  echo "SKIP ov_eval (not built, or empty trajectories: see ${OUT_DIR}/openvins.log)"
fi

echo "========== ATE / RPE (evo, optional) =========="
if command -v evo_ape >/dev/null 2>&1 && [[ -s "${EST}" && -s "${GT}" ]]; then
  # No --save_plot: evo's plotting imports mpl_toolkits.mplot3d, which is broken
  # by a matplotlib version mismatch in ~/.local. The numeric stats below still
  # print; ov_eval above is the primary metric.
  evo_ape tum "${GT}" "${EST}" -a || true
  evo_rpe tum "${GT}" "${EST}" -a || true
else
  echo "SKIP evo (install with: pip install evo --user)"
fi

echo "========== DONE: artifacts in ${OUT_DIR} =========="
echo "  est.txt / gt.txt (TUM), *.log"
