#!/usr/bin/env bash
# Launch RTAB-Map SLAM + Nav2 on a RUNNING autonomy stack.
#
# Terminal 1 (wait for "AUTONOMY STACK READY"):
#   bash scripts/start_autonomy.sh
#
# Terminal 2:
#   bash scripts/navigation.sh                      # mapping (new map)
#   bash scripts/navigation.sh localization:=true     # reuse ~/.ros/rtabmap.db
#
# Extra args pass through to launch/navigation.launch.py (e.g. rviz:=true).
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ -f "${PKG_DIR}/install/setup.bash" ]]; then
  source "${PKG_DIR}/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

# Nav2 + RTAB-Map must be installed.
for pkg in nav2_bringup rtabmap_slam; do
  if ! ros2 pkg prefix "${pkg}" >/dev/null 2>&1; then
    echo "ERROR: ${pkg} not found. Run: bash scripts/install_nav_deps.sh" >&2
    exit 1
  fi
done

echo "========== NAVIGATION PREFLIGHT =========="
echo "  Waiting for sim + VIO + depth (up to 180s)..."
if ! python3 "${PKG_DIR}/scripts/wait_for_nav_ready.py" 180; then
  echo "ERROR: upstream stack not ready." >&2
  echo "  Start terminal 1: bash scripts/start_autonomy.sh" >&2
  echo "  Wait until you see: AUTONOMY STACK READY" >&2
  exit 1
fi

if [[ "${PUBLISH_MAP_TF:-}" == "1" ]]; then
  echo "WARN: PUBLISH_MAP_TF=1 — sim_relay may fight RTAB-Map over map->odom." >&2
  echo "      Use: bash scripts/start_autonomy.sh" >&2
fi

echo "========== LAUNCH RTAB-Map + Nav2 =========="
exec ros2 launch "${PKG_DIR}/launch/navigation.launch.py" "$@"
