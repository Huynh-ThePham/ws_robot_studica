#!/usr/bin/env bash
# Compare raw OpenVINS (/ov_msckf/odomimu) vs GT — paper baseline, no wheel yaw hack.
set -eo pipefail
PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DURATION="${1:-15}"

source /opt/ros/humble/setup.bash
if [[ -f "${PKG_DIR}/install/setup.bash" ]]; then
  source "${PKG_DIR}/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

echo "==> Recording ${DURATION}s: /ov_msckf/odomimu (baseline) vs /ground_truth/odom"
python3 "${PKG_DIR}/scripts/eval_openvins_baseline.py" \
  --ros-args -p use_sim_time:=true --duration "${DURATION}"
