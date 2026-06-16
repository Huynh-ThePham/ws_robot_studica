#!/usr/bin/env bash
# ==========================================================================
# Canonical "OpenVINS chuan" baseline review (headless, sim).
#
# Launches the sim + the standard MSCKF+SLAM OpenVINS (config studica_sim_baseline),
# drives a closed loop, records the estimate + ground truth as TUM trajectories,
# and reports the standard VIO metrics (ATE + RPE) via ov_eval (aligned posyaw &
# se3) plus evo if installed.
#
# Usage:
#   bash scripts/run_openvins_baseline_eval.sh
# Env:
#   OUT_DIR=/tmp/ov_baseline     output dir (est.txt, gt.txt, logs, plots)
#   WORLD_TEMPLATE=...           Gazebo world (default worlds/vio_eval.sdf: an
#                                OPEN arena -- large obstacle-free centre so the
#                                drive loop cannot hit anything; features live on
#                                the perimeter. The driver also geofences GT.)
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
# ov_eval's error_singlerun is built against matplotlib (PythonLibs) and would
# otherwise block on an interactive plot window; force a non-interactive backend
# so it prints the stats and exits (applies to evo too).
export MPLBACKEND=Agg

mkdir -p "${OUT_DIR}"
exec > >(tee -a "${OUT_DIR}/run.log") 2>&1

REC_PID=""
cleanup() {
  [[ -n "${REC_PID}" ]] && kill -INT "${REC_PID}" 2>/dev/null || true
  bash "${PKG_DIR}/scripts/kill_stack.sh" all >/dev/null 2>&1 || true
}
trap cleanup EXIT

bash "${PKG_DIR}/scripts/kill_stack.sh" all >/dev/null 2>&1 || true

echo "========== GENERATE VIO-EVAL WORLD =========="
python3 "${PKG_DIR}/scripts/gen_vio_eval_world.py"

echo "========== LAUNCH HEADLESS SIM =========="
GZ_HEADLESS=1 WORLD_TEMPLATE="${WORLD_TEMPLATE:-${PKG_DIR}/worlds/vio_eval.sdf}" \
  bash "${PKG_DIR}/scripts/ign_gazebo.sh" &
sleep 14

if ! ros2 pkg prefix ov_eval >/dev/null 2>&1; then
  echo "WARN: ov_eval not built. Build it first:"
  echo "  colcon build --packages-select ov_eval && source install/setup.bash"
fi

echo "========== BRIDGE + RELAY + STATE PUBLISHER =========="
bash "${PKG_DIR}/scripts/ros_gz_bridge.sh" &
sleep 2
bash "${PKG_DIR}/scripts/ros_gz_image_bridge_stereo.sh" &
python3 "${PKG_DIR}/scripts/wait_for_sim.py" 90

python3 "${PKG_DIR}/scripts/sim_relay.py" --ros-args -p use_sim_time:=true &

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
  --ros-args --params-file /tmp/mobile_robot_rviz_params.yaml &
sleep 2

echo "========== REGEN CALIB + LAUNCH OPENVINS (${OPENVINS_CONFIG_DIR}) =========="
python3 "${PKG_DIR}/scripts/gen_openvins_calib.py"
bash "${PKG_DIR}/scripts/openvins.sh" > "${OUT_DIR}/openvins.log" 2>&1 &
sleep 4
python3 "${PKG_DIR}/scripts/wait_for_stereo_warmup.py" 45 90 || true

echo "========== INIT MOTION + WAIT FOR FILTER =========="
python3 "${PKG_DIR}/scripts/openvins_init_motion.py" --ros-args -p use_sim_time:=true || true
if ! python3 "${PKG_DIR}/scripts/wait_for_openvins.py" 120; then
  echo "WARN: OpenVINS slow to init; retrying init motion"
  python3 "${PKG_DIR}/scripts/openvins_init_motion.py" --ros-args -p use_sim_time:=true || true
  python3 "${PKG_DIR}/scripts/wait_for_openvins.py" 60 || true
fi

echo "========== RECORD + DRIVE EVALUATION LOOP =========="
python3 "${PKG_DIR}/scripts/record_vio_traj.py" \
  --out "${OUT_DIR}" --duration 600 --ros-args -p use_sim_time:=true &
REC_PID=$!
sleep 1
python3 "${PKG_DIR}/scripts/drive_eval_trajectory.py" --ros-args -p use_sim_time:=true || true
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
echo "  est.txt / gt.txt (TUM), run.log, openvins.log"
