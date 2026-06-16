#!/usr/bin/env bash
# One-time (or repeat) build of OpenVINS inside this workspace.
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OPEN_VINS="${PKG_DIR}/src/open_vins"
# Pin OpenVINS to a known-good commit so results are reproducible. Override with
# OPENVINS_VERSION=<branch|tag|sha> if you need a different revision.
OPENVINS_URL="${OPENVINS_URL:-https://github.com/rpng/open_vins.git}"
OPENVINS_VERSION="${OPENVINS_VERSION:-6948812}"

source /opt/ros/humble/setup.bash

if [[ ! -d "${OPEN_VINS}/ov_msckf" ]]; then
  echo "==> Cloning OpenVINS (${OPENVINS_VERSION}) into src/open_vins..."
  mkdir -p "${PKG_DIR}/src"
  git clone "${OPENVINS_URL}" "${OPEN_VINS}"
  git -C "${OPEN_VINS}" checkout --quiet "${OPENVINS_VERSION}"
fi

echo "==> Generating camera–IMU calibration from URDF"
python3 "${PKG_DIR}/scripts/gen_openvins_calib.py"

echo "==> Building OpenVINS packages"
cd "${PKG_DIR}"
colcon build --base-paths src/open_vins --packages-select ov_core ov_init ov_msckf
colcon build --packages-select mobile_robot

echo "==> Done. Source the overlay before launch:"
echo "    source ${PKG_DIR}/install/setup.bash"
