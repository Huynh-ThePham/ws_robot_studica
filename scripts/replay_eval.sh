#!/usr/bin/env bash
# ==========================================================================
# Replay ONE recorded input bag through ONE OpenVINS config and report metrics.
#
# The bag (made by scripts/record_eval_bag.sh) holds the raw OpenVINS inputs
# (/clock, /imu, stereo images, camera_info) + ground truth, so every config
# sees byte-identical sensor data -- the ONLY difference is the algorithm. This
# is what makes "standard OpenVINS vs your fork" a fair comparison. No Gazebo
# runs here, which is both faster and more repeatable than re-driving.
#
# Usage:
#   bash scripts/replay_eval.sh BAG_DIR [CONFIG_DIR] [OUT_DIR]
# Env:
#   RATE=1.0          ros2 bag play rate (lower, e.g. 0.5, if frames drop)
#   SETTLE=5          seconds to let nodes subscribe before playback
#   RESULTS_CSV=...   if set, append one metrics row (eval_metrics.py --csv)
#   RUN_TAG=...       --tag for that row (default "<config>,1")
# ==========================================================================
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAG_DIR="${1:?usage: replay_eval.sh BAG_DIR [CONFIG_DIR] [OUT_DIR]}"
export OPENVINS_CONFIG_DIR="${2:-${OPENVINS_CONFIG_DIR:-studica_sim_baseline}}"
OUT_DIR="${3:-/tmp/ov_replay/${OPENVINS_CONFIG_DIR}}"
RATE="${RATE:-1.0}"
SETTLE="${SETTLE:-5}"

if [[ ! -d "${BAG_DIR}" ]]; then
  echo "ERROR: bag dir not found: ${BAG_DIR}" >&2
  exit 1
fi

source /opt/ros/humble/setup.bash
if [[ -f "${PKG_DIR}/install/setup.bash" ]]; then
  source "${PKG_DIR}/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export MPLBACKEND=Agg

mkdir -p "${OUT_DIR}"

RSP_PID=""
OV_PID=""
REC_PID=""
cleanup() {
  for pid in "${REC_PID}" "${OV_PID}" "${RSP_PID}"; do
    [[ -n "${pid}" ]] && kill -INT "${pid}" 2>/dev/null || true
  done
  sleep 1
  bash "${PKG_DIR}/scripts/kill_stack.sh" display >/dev/null 2>&1 || true
}
trap cleanup EXIT

# Fresh ROS graph (kill leftover OpenVINS / RSP / bridges, but NOT Gazebo).
bash "${PKG_DIR}/scripts/kill_stack.sh" display >/dev/null 2>&1 || true
pkill -f "[r]ecord_vio_traj.py" 2>/dev/null || true
pkill -f "ros2 bag play" 2>/dev/null || true
sleep 1

echo "========== REPLAY: ${OPENVINS_CONFIG_DIR}  (bag: ${BAG_DIR}) =========="
# Keep calibration in sync with the URDF (deterministic; writes both config dirs).
python3 "${PKG_DIR}/scripts/gen_openvins_calib.py" >/dev/null

# robot_state_publisher -> static base_footprint -> imu_link TF (recorder needs it
# to move the OpenVINS estimate into the body frame). Deterministic, so we
# regenerate it fresh instead of trusting a recorded /tf_static.
xacro "${PKG_DIR}/urdf/mobile_robot.urdf.xacro" \
  | sed "s|package://mobile_robot|file://${PKG_DIR}|g" > /tmp/mr_replay.urdf
python3 - /tmp/mr_replay.urdf /tmp/mr_replay_params.yaml <<'PY'
import sys
urdf_path, param_path = sys.argv[1], sys.argv[2]
with open(urdf_path) as f:
    urdf = f.read()
with open(param_path, "w") as f:
    f.write("robot_state_publisher:\n  ros__parameters:\n    use_sim_time: true\n"
            "    publish_frequency: 50.0\n    robot_description: |\n")
    for line in urdf.splitlines():
        f.write(f"      {line}\n")
PY
ros2 run robot_state_publisher robot_state_publisher \
  --ros-args --params-file /tmp/mr_replay_params.yaml > "${OUT_DIR}/rsp.log" 2>&1 &
RSP_PID=$!

# OpenVINS (chosen config) + trajectory recorder, both on sim time.
bash "${PKG_DIR}/scripts/openvins.sh" > "${OUT_DIR}/openvins.log" 2>&1 &
OV_PID=$!
python3 "${PKG_DIR}/scripts/record_vio_traj.py" --out "${OUT_DIR}" \
  --ros-args -p use_sim_time:=true > "${OUT_DIR}/record.log" 2>&1 &
REC_PID=$!

echo "  warming up ${SETTLE}s (nodes subscribing)..."
sleep "${SETTLE}"

# Play the recorded sensors. The bag carries /clock, so consumers get sim time
# straight from it (no --clock needed). Playback drives the whole pipeline.
echo "  playing bag at rate ${RATE}..."
ros2 bag play "${BAG_DIR}" --rate "${RATE}" > "${OUT_DIR}/play.log" 2>&1 || true

echo "  playback done; flushing estimate..."
sleep 2
kill -INT "${REC_PID}" 2>/dev/null || true
wait "${REC_PID}" 2>/dev/null || true
REC_PID=""

EST="${OUT_DIR}/est.txt"
GT="${OUT_DIR}/gt.txt"

if [[ -s "${EST}" && -s "${GT}" ]]; then
  echo "----- ov_eval error_singlerun se3 -----"
  if ros2 pkg prefix ov_eval >/dev/null 2>&1; then
    timeout 120 ros2 run ov_eval error_singlerun se3 "${GT}" "${EST}" \
      > "${OUT_DIR}/ov_eval_se3.log" 2>&1 || true
    grep -E "rmse_(ori|pos)" "${OUT_DIR}/ov_eval_se3.log" || true
  fi
  echo "----- eval_metrics (ATE se3 + RPE) -----"
  python3 "${PKG_DIR}/scripts/eval_metrics.py" "${EST}" "${GT}" \
    | tee "${OUT_DIR}/metrics.txt" || true
  if [[ -n "${RESULTS_CSV:-}" ]]; then
    python3 "${PKG_DIR}/scripts/eval_metrics.py" "${EST}" "${GT}" \
      --csv --tag "${RUN_TAG:-${OPENVINS_CONFIG_DIR},1}" >> "${RESULTS_CSV}" || \
      echo "${RUN_TAG:-${OPENVINS_CONFIG_DIR},1},nan,nan,0,0,0,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan" >> "${RESULTS_CSV}"
  fi
else
  echo "  EMPTY trajectories -- OpenVINS likely failed to init; see ${OUT_DIR}/openvins.log"
  if [[ -n "${RESULTS_CSV:-}" ]]; then
    echo "${RUN_TAG:-${OPENVINS_CONFIG_DIR},1},nan,nan,0,0,0,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan" >> "${RESULTS_CSV}"
  fi
fi

echo "========== replay done -> ${OUT_DIR} =========="
