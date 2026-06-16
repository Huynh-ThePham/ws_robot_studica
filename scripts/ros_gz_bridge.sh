#!/usr/bin/env bash
# Bridge Ignition Gazebo transport topics to ROS 2 (requires `ign gazebo` running).
#
# joint_states and camera_info pass straight through: Gazebo already stamps them
# with simulation time and uses the URDF frame ids. The two odometry streams and
# the depth point cloud are remapped to *_gz so sim_relay.py can fix their frame
# ids / inject encoder noise before exposing the canonical topics:
#
#   wheel_odom   (DiffDrive, encoder-integrated, drifts) -> /odom_gz       -> /odom
#   ground_truth (OdometryPublisher, true world pose)    -> /ground_truth_gz -> /ground_truth/odom
#
# The RGB cameras publish their own <camera>/camera_info, but the depth_camera
# sensor ignores <camera_info_topic> and emits on the default /camera_info with
# intrinsics for the wrong resolution. We remap it to /depth_camera/camera_info_gz
# so sim_relay.py can rebuild a correct K and republish /depth_camera/camera_info.
set -eo pipefail

source /opt/ros/humble/setup.bash

exec ros2 run ros_gz_bridge parameter_bridge \
  /clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock \
  /cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist \
  /wheel_odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry \
  /ground_truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry \
  /scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan \
  /imu@sensor_msgs/msg/Imu[ignition.msgs.IMU \
  /joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model \
  /camera_left/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo \
  /camera_right/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo \
  /camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo \
  /depth_camera/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked \
  --ros-args -r /wheel_odom:=/odom_gz \
             -r /ground_truth:=/ground_truth_gz \
             -r /camera_info:=/depth_camera/camera_info_gz \
             -r /depth_camera/points:=/depth_camera/points_gz
