#!/usr/bin/env bash
# Install the autonomy-stack dependencies (Nav2 + RTAB-Map) from the ROS 2
# Humble binary repositories. Run once; requires sudo (it will prompt).
#
#   bash scripts/install_nav_deps.sh
#
# These match the <exec_depend>s in package.xml, so equivalently you can use
# rosdep from the workspace root:
#
#   rosdep install --from-paths . --ignore-src -y
#
# To build these stacks from source instead, see nav.repos.
set -eo pipefail

sudo apt-get update
sudo apt-get install -y \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-rtabmap-ros

echo "Done: Nav2 + RTAB-Map installed."
