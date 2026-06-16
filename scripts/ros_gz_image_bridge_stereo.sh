#!/usr/bin/env bash
# Bridge stereo camera images only (OpenVINS). Depth is bridged later to save CPU.
set -eo pipefail

source /opt/ros/humble/setup.bash

exec ros2 run ros_gz_image image_bridge /camera_left /camera_right
