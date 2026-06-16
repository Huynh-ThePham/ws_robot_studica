#!/usr/bin/env bash
# Launch Ignition Gazebo with the mobile_robot model.
#
# All generated artifacts are written to /tmp so the package tree (which may be
# an installed, read-only colcon share directory) is never modified:
#   /tmp/mobile_robot.urdf        - xacro expanded, package:// rewritten to file://
#   /tmp/mobile_robot_model.sdf   - URDF converted to SDF for Gazebo
#   /tmp/mobile_robot_world.sdf   - world with the model include path resolved
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=gpu_env.sh
source "${PKG_DIR}/scripts/gpu_env.sh"
mobile_robot_enable_gpu || true

# Default world: vio_arena (OpenVINS-friendly). Warehouse: WORLD_TEMPLATE=worlds/warehouse.sdf
WORLD_TEMPLATE="${WORLD_TEMPLATE:-${PKG_DIR}/worlds/vio_arena.sdf}"
URDF_TMP="/tmp/mobile_robot.urdf"
MODEL_SDF="/tmp/mobile_robot_model.sdf"
WORLD_OUT="/tmp/mobile_robot_world.sdf"
PID_DIR="/tmp/mobile_robot_stack"

bash "${PKG_DIR}/scripts/kill_stack.sh" ign

mkdir -p "${PID_DIR}"
echo $$ > "${PID_DIR}/ign_gazebo.pid"

# Expand xacro and resolve mesh paths to absolute file:// URIs.
xacro "${PKG_DIR}/urdf/mobile_robot.urdf.xacro" \
  | sed "s|package://mobile_robot|file://${PKG_DIR}|g" \
  > "${URDF_TMP}"

# Convert URDF -> SDF and resolve the world's model include placeholder.
ign sdf -p "${URDF_TMP}" > "${MODEL_SDF}"
sed "s|__MODEL_SDF_PATH__|file://${MODEL_SDF}|g" "${WORLD_TEMPLATE}" > "${WORLD_OUT}"

echo "==> Starting ign gazebo: ${WORLD_OUT}"
if [[ "${GZ_HEADLESS:-0}" == "1" ]]; then
  echo "==> GZ_HEADLESS=1: server only (no GUI)"
  exec ign gazebo -s -r -v 3 "${WORLD_OUT}"
fi

# Optional GUI layout (e.g. config/gazebo/gui_teleop.config adds a Teleop panel
# so you can drive from inside the Gazebo window). Ignored when headless.
GUI_CFG=()
if [[ -n "${IGN_GUI_CONFIG:-}" ]]; then
  echo "==> GUI config: ${IGN_GUI_CONFIG}"
  GUI_CFG=(--gui-config "${IGN_GUI_CONFIG}")
fi
exec ign gazebo -r -v 3 "${GUI_CFG[@]}" "${WORLD_OUT}"
