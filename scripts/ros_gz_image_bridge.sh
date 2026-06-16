#!/usr/bin/env bash
# Bridge all camera images (stereo + depth). Prefer display_ros2.sh launch order:
#   ros_gz_image_bridge_stereo.sh first, depth after OpenVINS init.
set -eo pipefail

source /opt/ros/humble/setup.bash

exec ros2 run ros_gz_image image_bridge \
  /camera_left \
  /camera_right \
  /depth_camera
