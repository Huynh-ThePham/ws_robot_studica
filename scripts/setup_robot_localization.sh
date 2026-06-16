#!/usr/bin/env bash
# Install robot_localization: clone into src/ when git works, else apt binary.
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="${PKG_DIR}/src/robot_localization"
BRANCH="${ROBOT_LOCALIZATION_BRANCH:-ros2}"

source /opt/ros/humble/setup.bash

if [[ ! -d "${SRC}/.git" ]]; then
  echo "==> Cloning robot_localization (${BRANCH}) into src/..."
  rm -rf "${SRC}"
  # GIT_TERMINAL_PROMPT=0: never block on a credential prompt; if the clone
  # cannot proceed non-interactively, fall straight through to the apt binary.
  if GIT_TERMINAL_PROMPT=0 git clone --depth 1 -b "${BRANCH}" \
      https://github.com/cra-ros-pkg/robot_localization.git "${SRC}"; then
    echo "==> Clone OK"
  else
    echo "WARN: git clone failed — using apt ros-humble-robot-localization" >&2
    rm -rf "${SRC}"
    sudo apt-get update -qq
    sudo apt-get install -y ros-humble-robot-localization || apt-get install -y ros-humble-robot-localization
    echo "==> Installed binary package (config lives in ${PKG_DIR}/config/robot_localization/)"
    exit 0
  fi
fi

cd "${PKG_DIR}"
if [[ -f install/setup.bash ]]; then
  source install/setup.bash
fi
echo "==> Building robot_localization..."
colcon build --packages-select robot_localization --symlink-install
echo "==> Done. source install/setup.bash"
