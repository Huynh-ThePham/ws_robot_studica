#!/usr/bin/env bash
# Compare all odom sources vs GT (run after user finishes driving).
set -eo pipefail
PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DURATION="${1:-15}"

source /opt/ros/humble/setup.bash
if [[ -f "${PKG_DIR}/install/setup.bash" ]]; then
  source "${PKG_DIR}/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

echo "==> Recording ${DURATION}s vs /ground_truth/odom (drive now if not already)..."
python3 "${PKG_DIR}/scripts/eval_vs_gt.py" --ros-args -p use_sim_time:=true --duration "${DURATION}"
