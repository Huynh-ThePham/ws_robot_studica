#!/usr/bin/env bash
# Bridge depth camera image (RViz / perception). Start after OpenVINS init.
set -eo pipefail

source /opt/ros/humble/setup.bash

exec ros2 run ros_gz_image image_bridge /depth_camera
