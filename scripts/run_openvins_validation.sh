#!/usr/bin/env bash
# Headless OpenVINS validation: sensor rates, topics, short odom bench.
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=gpu_env.sh
source "${PKG_DIR}/scripts/gpu_env.sh"
mobile_robot_enable_gpu || true

LOG="/tmp/mobile_robot_stack/validation.log"
mkdir -p /tmp/mobile_robot_stack
exec > >(tee -a "${LOG}") 2>&1

cleanup() {
  bash "${PKG_DIR}/scripts/kill_stack.sh" all >/dev/null 2>&1 || true
}
trap cleanup EXIT

echo "========== STATIC CONFIG =========="
python3 "${PKG_DIR}/scripts/validate_openvins_sensors.py"

bash "${PKG_DIR}/scripts/kill_stack.sh" all >/dev/null 2>&1 || true
echo "========== LAUNCH HEADLESS STACK =========="
GZ_HEADLESS=1 bash "${PKG_DIR}/scripts/ign_gazebo.sh" &
sleep 14

source /opt/ros/humble/setup.bash
if [[ -f "${PKG_DIR}/install/setup.bash" ]]; then
  source "${PKG_DIR}/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

bash "${PKG_DIR}/scripts/ros_gz_bridge.sh" &
sleep 2
bash "${PKG_DIR}/scripts/ros_gz_image_bridge_stereo.sh" &
python3 "${PKG_DIR}/scripts/wait_for_sim.py" 90

python3 "${PKG_DIR}/scripts/sim_relay.py" --ros-args -p use_sim_time:=true &
xacro "${PKG_DIR}/urdf/mobile_robot.urdf.xacro" \
  | sed "s|package://mobile_robot|file://${PKG_DIR}|g" \
  > /tmp/mobile_robot_rviz.urdf
python3 - /tmp/mobile_robot_rviz.urdf /tmp/mobile_robot_rviz_params.yaml << 'PY'
import sys
urdf_path, param_path = sys.argv[1], sys.argv[2]
with open(urdf_path) as f:
    urdf = f.read()
with open(param_path, "w") as f:
    f.write("robot_state_publisher:\n  ros__parameters:\n    use_sim_time: true\n    publish_frequency: 50.0\n    robot_description: |\n")
    for line in urdf.splitlines():
        f.write(f"      {line}\n")
PY
ros2 run robot_state_publisher robot_state_publisher \
  --ros-args --params-file /tmp/mobile_robot_rviz_params.yaml &
sleep 2

python3 "${PKG_DIR}/scripts/gen_openvins_calib.py"
bash "${PKG_DIR}/scripts/openvins.sh" > /tmp/openvins.log 2>&1 &
python3 "${PKG_DIR}/scripts/vio_odom_relay.py" --ros-args \
  -p use_sim_time:=true -p align_yaw_to_wheel:=false &
sleep 4
python3 "${PKG_DIR}/scripts/wait_for_stereo_warmup.py" 45 90 || true
python3 "${PKG_DIR}/scripts/openvins_init_motion.py" --ros-args -p use_sim_time:=true || true
python3 "${PKG_DIR}/scripts/wait_for_openvins.py" 120 || true
python3 "${PKG_DIR}/scripts/wait_for_tf.py" 60 || true

echo "========== LIVE SENSOR VALIDATION =========="
python3 "${PKG_DIR}/scripts/validate_openvins_sensors.py" --live

echo "========== TOPIC CHECK (OpenVINS stack) =========="
OPENVINS_TOPICS=(/clock /imu /camera_left /camera_right /camera_left/camera_info
  /odom /wheel_odom /ground_truth/odom /ov_msckf/odomimu)
TOPIC_FAIL=0
for topic in "${OPENVINS_TOPICS[@]}"; do
  if timeout 8 ros2 topic echo "${topic}" --once --spin-time 6 >/dev/null 2>&1; then
    echo "  OK  ${topic}"
  else
    echo "  FAIL ${topic}"
    TOPIC_FAIL=1
  fi
done
if [[ "${TOPIC_FAIL}" -eq 1 ]]; then
  echo "WARN: some OpenVINS topics missing"
else
  echo "All OpenVINS topics OK"
fi

echo "========== OPENVINS BASELINE BENCH (/ov_msckf/odomimu) =========="
python3 "${PKG_DIR}/scripts/eval_openvins_baseline.py" --ros-args -p use_sim_time:=true --duration 12 || true

echo "========== ODOM BENCH (/odom relay) =========="
python3 "${PKG_DIR}/scripts/bench_odom.py" --ros-args -p use_sim_time:=true
BENCH_RC=$?

echo "========== OPENVINS LOG (tail) =========="
grep -E 'ERROR|initialized|USING DYNAMIC|USING STATIC|not enough feats|disparity is' \
  /tmp/openvins.log | tail -12 || tail -5 /tmp/openvins.log

echo "========== VALIDATION DONE =========="
exit $(( TOPIC_FAIL || BENCH_RC ))
