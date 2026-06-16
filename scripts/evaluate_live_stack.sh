#!/usr/bin/env bash
# Evaluate a stack the user already started (does NOT launch or kill anything).
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WAIT_SEC="${1:-300}"

source /opt/ros/humble/setup.bash
if [[ -f "${PKG_DIR}/install/setup.bash" ]]; then
  source "${PKG_DIR}/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

echo "==> Waiting up to ${WAIT_SEC}s for live stack (/imu + /ov_msckf/odomimu)..."
deadline=$((SECONDS + WAIT_SEC))
ready=0
while (( SECONDS < deadline )); do
  if timeout 4 ros2 topic echo /imu --once --spin-time 2 >/dev/null 2>&1 \
     && timeout 4 ros2 topic echo /ov_msckf/odomimu --once --spin-time 2 >/dev/null 2>&1; then
    ready=1
    break
  fi
  sleep 3
done

if [[ "${ready}" -eq 0 ]]; then
  echo "FAIL  Stack not ready (start: bash scripts/start_all.sh)" >&2
  exit 1
fi

echo "==> Stack detected. Collecting metrics..."
sleep 2

echo ""
echo "========== STATIC CONFIG =========="
python3 "${PKG_DIR}/scripts/validate_openvins_sensors.py"

echo ""
echo "========== LIVE SENSORS (12 s) =========="
python3 "${PKG_DIR}/scripts/validate_openvins_sensors.py" --live

echo ""
echo "========== OPENVINS TOPICS =========="
TOPIC_FAIL=0
for topic in /clock /imu /camera_left /camera_right /camera_left/camera_info \
             /odom /wheel_odom /ground_truth/odom /ov_msckf/odomimu; do
  if timeout 8 ros2 topic echo "${topic}" --once --spin-time 6 >/dev/null 2>&1; then
    echo "  OK  ${topic}"
  else
    echo "  FAIL ${topic}"
    TOPIC_FAIL=1
  fi
done

echo ""
echo "========== ODOM BENCH =========="
python3 "${PKG_DIR}/scripts/bench_odom.py" --ros-args -p use_sim_time:=true || true

echo ""
echo "========== OPENVINS LOG =========="
if [[ -f /tmp/openvins.log ]]; then
  grep -E 'ERROR|initialized|not enough feats|Aligned' /tmp/openvins.log | tail -10 || tail -5 /tmp/openvins.log
else
  echo "  (no /tmp/openvins.log — check terminal output)"
fi

echo ""
echo "========== EVAL DONE (stack left running) =========="
exit "${TOPIC_FAIL}"
