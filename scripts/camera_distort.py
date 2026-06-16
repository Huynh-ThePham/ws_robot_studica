#!/usr/bin/env python3
"""Apply the lens distortion to the Gazebo RGB camera images.

Ignition's ogre2 backend does NOT render the camera ``<distortion>`` tag (the
Brown-Conrady render pass is only implemented for the legacy ``ogre`` engine), so
the simulated frames come out as ideal pinhole images even though every
``/camera_*/camera_info`` advertises distortion coefficients in ``D``.  Publishing
a pinhole image together with a non-zero ``D`` is inconsistent: a SLAM/VIO node
that rectifies with ``(K, D)`` would over-warp it.

This node closes the gap entirely on the ROS side, leaving the depth/lidar/world
rendering on ogre2 untouched.  It reads ``K`` and ``D`` straight from the
published ``CameraInfo`` (single source of truth -- the SDF ``<distortion>``),
builds the forward-distortion remap once, and warps each pinhole frame into the
matching distorted image:

    /camera_left            ideal pinhole image straight from Gazebo (reference)
    /camera_left/image_raw  distorted image, consistent with /camera_left/camera_info
    /camera_left/camera_info  K + D (Brown-Conrady / plumb_bob)

So /camera_*/image_raw + /camera_*/camera_info is the realistic, ROS-convention
pair to feed a perception stack (rectify it yourself), while /camera_* remains an
undistorted ground-truth reference.
"""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class CameraDistorter:
    """Builds a forward-distortion map from CameraInfo and warps one camera."""

    def __init__(self, node: Node, name: str) -> None:
        self._node = node
        self._bridge = CvBridge()
        self._map_x = None
        self._map_y = None
        # Reliable QoS to match the Gazebo image bridge (so RViz and reliable
        # consumers receive image_raw exactly like the original /camera_*).
        self._pub = node.create_publisher(Image, f'/{name}/image_raw', 10)
        node.create_subscription(
            CameraInfo, f'/{name}/camera_info', self._on_info, qos_profile_sensor_data)
        node.create_subscription(
            Image, f'/{name}', self._on_image, qos_profile_sensor_data)

    def _on_info(self, msg: CameraInfo) -> None:
        if self._map_x is not None:
            return
        d = np.array(msg.d, dtype=np.float64)
        if d.size < 4 or not np.any(np.abs(d) > 1e-9):
            return  # nothing to distort (yet)
        k = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        w, h = int(msg.width), int(msg.height)
        # For every output (distorted) pixel, find where it samples in the ideal
        # pinhole source: undistortPoints maps distorted-pixel -> rectified-pixel.
        us, vs = np.meshgrid(np.arange(w), np.arange(h))
        pts = np.stack([us.ravel(), vs.ravel()], axis=1).astype(np.float32).reshape(-1, 1, 2)
        rect = cv2.undistortPoints(pts, k, d, P=k)
        self._map_x = rect[:, 0, 0].reshape(h, w).astype(np.float32)
        self._map_y = rect[:, 0, 1].reshape(h, w).astype(np.float32)
        self._node.get_logger().info(
            f'{self._pub.topic_name}: distortion map ready ({w}x{h}, '
            f'D=[{", ".join(f"{c:.4g}" for c in d[:5])}])')

    def _on_image(self, msg: Image) -> None:
        if self._map_x is None:
            return
        img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        distorted = cv2.remap(
            img, self._map_x, self._map_y, cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT)
        out = self._bridge.cv2_to_imgmsg(distorted, encoding=msg.encoding)
        out.header = msg.header
        self._pub.publish(out)


def main() -> None:
    rclpy.init()
    node = Node('camera_distort')
    _ = [CameraDistorter(node, 'camera_left'), CameraDistorter(node, 'camera_right')]
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
