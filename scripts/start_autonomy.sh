#!/usr/bin/env bash
# Terminal 1 — simulation + VIO stack tuned for autonomous navigation.
#
# Sets the env vars navigation needs (no static map->odom, canonical OpenVINS)
# then launches Gazebo + the full ROS display stack.
#
# Terminal 2 (after "AUTONOMY STACK READY" banner):
#   bash scripts/navigation.sh
#   bash scripts/navigation.sh localization:=true
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

export NAV_STACK=1
export PUBLISH_MAP_TF=0
export OPENVINS_CONFIG_DIR="${OPENVINS_CONFIG_DIR:-studica_sim_baseline}"

echo "==> Autonomy mode: PUBLISH_MAP_TF=0, OPENVINS_CONFIG_DIR=${OPENVINS_CONFIG_DIR}"
exec bash "${PKG_DIR}/scripts/start_all.sh"
