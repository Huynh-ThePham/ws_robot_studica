#!/usr/bin/env bash
# Run OpenVINS stereo+IMU on the Studica simulation topics.
#
# Requires OpenVINS built into the workspace overlay:
#   colcon build --base-paths src/open_vins --packages-select ov_core ov_init ov_msckf
#
# Publishes /ov_msckf/odomimu (global -> imu). scripts/vio_odom_relay.py converts
# that into /odom + TF odom -> base_footprint for the rest of the stack.
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Estimator config dir under config/openvins/ (default: MSCKF-only studica_sim).
# Set OPENVINS_CONFIG_DIR=studica_sim_baseline for the canonical MSCKF+SLAM baseline.
OPENVINS_CONFIG_DIR="${OPENVINS_CONFIG_DIR:-studica_sim}"
CONFIG="${PKG_DIR}/config/openvins/${OPENVINS_CONFIG_DIR}/estimator_config.yaml"

source /opt/ros/humble/setup.bash
if [[ -f "${PKG_DIR}/install/setup.bash" ]]; then
  source "${PKG_DIR}/install/setup.bash"
fi
# Optional: a separate OpenVINS build (e.g. your improved fork) as a colcon
# overlay. When OV_OVERLAY points at its install/setup.bash, it is sourced LAST
# so `ros2 run ov_msckf` resolves to that build -- lets replay_eval.sh score the
# fork on the same bag/config as the stock baseline.
if [[ -n "${OV_OVERLAY:-}" && -f "${OV_OVERLAY}" ]]; then
  echo "==> OV_OVERLAY: ${OV_OVERLAY}"
  source "${OV_OVERLAY}"
fi

if [[ ! -f "${CONFIG}" ]]; then
  echo "ERROR: missing OpenVINS config: ${CONFIG}" >&2
  exit 1
fi

exec ros2 run ov_msckf run_subscribe_msckf --ros-args \
  -r __ns:=/ov_msckf \
  -p use_sim_time:=true \
  -p config_path:="${CONFIG}" \
  -p publish_global_to_imu_tf:=false \
  -p publish_calibration_tf:=false
