#!/usr/bin/env bash
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=gpu_env.sh
source "${PKG_DIR}/scripts/gpu_env.sh"
mobile_robot_enable_gpu || true

# NAV_STACK=1 (set by start_autonomy.sh): disable static map->odom, require VIO init.
if [[ "${NAV_STACK:-0}" == "1" ]]; then
  export PUBLISH_MAP_TF=0
fi

fail_or_warn() {
  if [[ "${NAV_STACK:-0}" == "1" ]]; then
    echo "ERROR: $1" >&2
    exit 1
  fi
  echo "WARN: $1"
}

URDF_DIR="${PKG_DIR}/urdf"
URDF_FILE="/tmp/mobile_robot_rviz.urdf"
PARAM_FILE="/tmp/mobile_robot_rviz_params.yaml"
PID_DIR="/tmp/mobile_robot_stack"

bash "${PKG_DIR}/scripts/kill_stack.sh" display

mkdir -p "${PID_DIR}"
echo $$ > "${PID_DIR}/display.pid"

source /opt/ros/humble/setup.bash
if [[ -f "${PKG_DIR}/install/setup.bash" ]]; then
  source "${PKG_DIR}/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

if ! ros2 pkg prefix ov_msckf &>/dev/null; then
  echo "ERROR: ov_msckf not built. Run: bash scripts/setup_openvins.sh" >&2
  exit 1
fi

xacro "${URDF_DIR}/mobile_robot.urdf.xacro" \
  | sed "s|package://mobile_robot|file://${PKG_DIR}|g" \
  > "${URDF_FILE}"

python3 - "${URDF_FILE}" "${PARAM_FILE}" << 'PY'
import sys
urdf_path, param_path = sys.argv[1], sys.argv[2]
with open(urdf_path) as f:
    urdf = f.read()
with open(param_path, "w") as f:
    f.write("robot_state_publisher:\n")
    f.write("  ros__parameters:\n")
    f.write("    use_sim_time: true\n")
    f.write("    publish_frequency: 50.0\n")
    f.write("    robot_description: |\n")
    for line in urdf.splitlines():
        f.write(f"      {line}\n")
PY

echo "==> Starting ros_gz_bridge"
bash "${PKG_DIR}/scripts/ros_gz_bridge.sh" &
BRIDGE_PID=$!
echo "${BRIDGE_PID}" > "${PID_DIR}/ros_gz_bridge.pid"

echo "==> Starting stereo image bridge (OpenVINS)"
bash "${PKG_DIR}/scripts/ros_gz_image_bridge_stereo.sh" &
STEREO_BRIDGE_PID=$!
echo "${STEREO_BRIDGE_PID}" > "${PID_DIR}/ros_gz_image_bridge_stereo.pid"

echo "==> Waiting for simulation topics..."
python3 "${PKG_DIR}/scripts/wait_for_sim.py" 90

echo "==> Starting sim_relay (wheel odom + GT + depth cloud fix)"
# sim_relay publishes a static identity map->odom for RViz overlay. When a SLAM
# node owns map->odom (RTAB-Map via navigation.launch.py), start the sim with
# PUBLISH_MAP_TF=0 so the two do not fight over that transform.
SIM_RELAY_MAP_TF=()
if [[ "${PUBLISH_MAP_TF:-1}" == "0" ]]; then
  SIM_RELAY_MAP_TF=(-p publish_map_tf:=false)
  echo "    (PUBLISH_MAP_TF=0 -> static map->odom disabled; SLAM owns it)"
fi
python3 "${PKG_DIR}/scripts/sim_relay.py" --ros-args -p use_sim_time:=true "${SIM_RELAY_MAP_TF[@]}" &
RELAY_PID=$!
echo "${RELAY_PID}" > "${PID_DIR}/sim_relay.pid"

if [[ "${USE_WHEEL_EKF:-1}" != "0" ]] && ros2 pkg prefix robot_localization &>/dev/null; then
  echo "==> Starting wheel+IMU EKF (robot_localization -> /wheel_imu_odom)"
  bash "${PKG_DIR}/scripts/wheel_imu_ekf.sh" > /tmp/wheel_imu_ekf.log 2>&1 &
  EKF_PID=$!
  echo "${EKF_PID}" > "${PID_DIR}/wheel_imu_ekf.pid"
else
  EKF_PID=""
  if [[ "${USE_WHEEL_EKF:-1}" != "0" ]]; then
    echo "WARN: robot_localization missing — run: bash scripts/setup_robot_localization.sh"
  fi
fi

echo "==> Starting robot_state_publisher"
ros2 run robot_state_publisher robot_state_publisher \
  --ros-args --params-file "${PARAM_FILE}" &
RSP_PID=$!
echo "${RSP_PID}" > "${PID_DIR}/robot_state_publisher.pid"

sleep 2

echo "==> Regenerating OpenVINS calibration from URDF"
python3 "${PKG_DIR}/scripts/gen_openvins_calib.py"

echo "==> Starting OpenVINS (stereo + IMU VIO)"
bash "${PKG_DIR}/scripts/openvins.sh" > /tmp/openvins.log 2>&1 &
OPENVINS_PID=$!
echo "${OPENVINS_PID}" > "${PID_DIR}/openvins.pid"

echo "==> Waiting for OpenVINS to subscribe + stereo warm-up..."
sleep 4
if ! python3 "${PKG_DIR}/scripts/wait_for_stereo_warmup.py" 45 90; then
  fail_or_warn "stereo cameras not publishing (check /tmp/openvins.log)"
fi

echo "==> OpenVINS init motion (loop: excite until filter initializes)"
# Continuous forward arcs keep visual parallax present so dynamic init reliably
# triggers; stops the instant /ov_msckf/odomimu appears. Far more robust than a
# one-shot wiggle (which fails if the filter misses that single motion window).
if ! python3 "${PKG_DIR}/scripts/openvins_init_motion.py" --loop --ros-args \
    -p use_sim_time:=true -p loop_timeout:=120.0; then
  fail_or_warn "OpenVINS did not initialize — see /tmp/openvins.log"
fi

echo "==> Confirming OpenVINS filter..."
python3 "${PKG_DIR}/scripts/wait_for_openvins.py" 15 || \
  fail_or_warn "OpenVINS odom not confirmed — see /tmp/openvins.log"

echo "==> Starting vio_odom_relay (/ov_msckf/odomimu -> /odom + TF)"
python3 "${PKG_DIR}/scripts/vio_odom_relay.py" --ros-args \
  -p use_sim_time:=true -p align_yaw_to_wheel:=false &
VIO_RELAY_PID=$!
echo "${VIO_RELAY_PID}" > "${PID_DIR}/vio_odom_relay.pid"
sleep 1

echo "==> Waiting for /odom TF..."
if ! python3 "${PKG_DIR}/scripts/wait_for_tf.py" 60; then
  fail_or_warn "odom TF not ready — check /tmp/openvins.log and vio_odom_relay"
fi

echo "==> Starting depth image bridge + camera_distort (after VIO init)"
bash "${PKG_DIR}/scripts/ros_gz_image_bridge_depth.sh" &
DEPTH_BRIDGE_PID=$!
echo "${DEPTH_BRIDGE_PID}" > "${PID_DIR}/ros_gz_image_bridge_depth.pid"

python3 "${PKG_DIR}/scripts/camera_distort.py" --ros-args -p use_sim_time:=true &
DISTORT_PID=$!
echo "${DISTORT_PID}" > "${PID_DIR}/camera_distort.pid"

echo "==> Starting RViz2"
rviz2 -d "${PKG_DIR}/config/display.rviz" --ros-args -p use_sim_time:=true &
RVIZ_PID=$!
echo "${RVIZ_PID}" > "${PID_DIR}/rviz2.pid"

if [[ "${NAV_STACK:-0}" == "1" ]]; then
  echo "==> Autonomy preflight (nav sensors + TF)..."
  if ! python3 "${PKG_DIR}/scripts/wait_for_nav_ready.py" 90; then
    fail_or_warn "autonomy preflight failed — depth or cameras not ready"
  fi
  cat <<'EOF'

############################################################
#                                                          #
#              A U T O N O M Y   S T A C K   R E A D Y     #
#                                                          #
############################################################
  Terminal 2:
    bash scripts/navigation.sh
    bash scripts/navigation.sh localization:=true

  In RViz (terminal 1): use Nav2 Goal after navigation.sh starts.
  Optional Nav2 RViz: bash scripts/navigation.sh rviz:=true
############################################################

EOF
fi

cleanup() {
  kill "${BRIDGE_PID}" "${STEREO_BRIDGE_PID}" "${DEPTH_BRIDGE_PID}" \
    "${RELAY_PID}" "${DISTORT_PID}" \
    "${RSP_PID}" "${OPENVINS_PID}" "${VIO_RELAY_PID}" "${RVIZ_PID}" \
    ${EKF_PID:+"${EKF_PID}"} 2>/dev/null || true
  for pid in "${BRIDGE_PID}" "${STEREO_BRIDGE_PID}" "${DEPTH_BRIDGE_PID}" \
             "${RELAY_PID}" "${DISTORT_PID}" \
             "${RSP_PID}" "${OPENVINS_PID}" "${VIO_RELAY_PID}" "${RVIZ_PID}" \
             ${EKF_PID:+"${EKF_PID}"}; do
    pkill -P "${pid}" 2>/dev/null || true
  done
  rm -f "${PID_DIR}/display.pid" "${PID_DIR}/ros_gz_bridge.pid" \
        "${PID_DIR}/ros_gz_image_bridge_stereo.pid" \
        "${PID_DIR}/ros_gz_image_bridge_depth.pid" \
        "${PID_DIR}/sim_relay.pid" "${PID_DIR}/camera_distort.pid" \
        "${PID_DIR}/robot_state_publisher.pid" "${PID_DIR}/openvins.pid" \
        "${PID_DIR}/vio_odom_relay.pid" "${PID_DIR}/wheel_imu_ekf.pid" \
        "${PID_DIR}/rviz2.pid"
}
trap cleanup EXIT

wait "${RVIZ_PID}"
