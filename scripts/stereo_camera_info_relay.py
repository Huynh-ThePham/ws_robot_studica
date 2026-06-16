#!/usr/bin/env python3
"""Republish the sim's rectified stereo pair as a proper RTAB-Map stereo input.

The Gazebo cameras publish RECTIFIED (ideal-pinhole) images on ``/camera_left``
and ``/camera_right``, but their ``/camera_*/camera_info`` still carries the
Brown-Conrady distortion ``D`` (it matches the *distorted* ``image_raw``, not the
rectified topic). Feeding those straight into a stereo SLAM is wrong twice over:

  1. a stereo pipeline would *rectify already-rectified* images (double
     rectification), and
  2. the right ``camera_info`` has no stereo baseline encoded in ``P`` (Tx = 0),
     so triangulation/depth is impossible.

This node fixes both and hands RTAB-Map a clean, synchronised pair:

  * ``D`` is zeroed (the images really are rectified),
  * ``P`` is rebuilt with the stereo baseline (right ``Tx = -fx * baseline``),
  * the left/right *roles* and the baseline are auto-detected from TF between the
    two camera optical frames -- the URDF's "camera_left" actually sits on the
    robot's right, so the physical topics get swapped when needed.

Output (all in the LEFT/reference rectified optical frame):

  /stereo/left/image_rect    /stereo/left/camera_info
  /stereo/right/image_rect   /stereo/right/camera_info

Parameters: left_image, right_image, left_info, right_info, output_ns,
baseline (>0 overrides the TF-detected magnitude).
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener


class StereoInfoRelay(Node):
    def __init__(self) -> None:
        super().__init__('stereo_camera_info_relay')
        # use_sim_time is auto-declared by rclpy; just ensure it is on (sim only).
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('left_image', '/camera_left')
        self.declare_parameter('right_image', '/camera_right')
        self.declare_parameter('left_info', '/camera_left/camera_info')
        self.declare_parameter('right_info', '/camera_right/camera_info')
        self.declare_parameter('output_ns', '/stereo')
        self.declare_parameter('baseline', 0.0)  # >0 overrides TF magnitude

        ns = str(self.get_parameter('output_ns').value).rstrip('/')

        self._info_msg: dict[str, CameraInfo | None] = {'left': None, 'right': None}
        self._out_info: dict[str, CameraInfo | None] = {'left': None, 'right': None}
        self._assigned = False
        self._ref_frame = ''
        # which physical source ('left'/'right') feeds the stereo-left / -right side
        self._src_for: dict[str, str] = {}

        self._tf_buf = Buffer()
        self._tf_listener = TransformListener(self._tf_buf, self)

        self.create_subscription(
            CameraInfo, str(self.get_parameter('left_info').value),
            lambda m: self._info_cb('left', m), qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, str(self.get_parameter('right_info').value),
            lambda m: self._info_cb('right', m), qos_profile_sensor_data)
        self.create_subscription(
            Image, str(self.get_parameter('left_image').value),
            lambda m: self._img_cb('left', m), qos_profile_sensor_data)
        self.create_subscription(
            Image, str(self.get_parameter('right_image').value),
            lambda m: self._img_cb('right', m), qos_profile_sensor_data)

        # Reliable output so RTAB-Map (qos_image:=1) gets every frame.
        self._pub_img = {
            'left': self.create_publisher(Image, f'{ns}/left/image_rect', 10),
            'right': self.create_publisher(Image, f'{ns}/right/image_rect', 10),
        }
        self._pub_info = {
            'left': self.create_publisher(CameraInfo, f'{ns}/left/camera_info', 10),
            'right': self.create_publisher(CameraInfo, f'{ns}/right/camera_info', 10),
        }
        self.get_logger().info('stereo_camera_info_relay up; waiting for camera_info + TF...')

    def _info_cb(self, src: str, msg: CameraInfo) -> None:
        self._info_msg[src] = msg
        self._try_assign()

    @staticmethod
    def _make_info(src: CameraInfo, tx_p: float) -> CameraInfo:
        fx, fy = src.k[0], src.k[4]
        cx, cy = src.k[2], src.k[5]
        info = CameraInfo()
        info.height = src.height
        info.width = src.width
        info.distortion_model = 'plumb_bob'
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = src.k
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, tx_p,
                  0.0, fy, cy, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        return info

    def _try_assign(self) -> None:
        if self._assigned:
            return
        li, ri = self._info_msg['left'], self._info_msg['right']
        if li is None or ri is None:
            return
        fl, fr = li.header.frame_id, ri.header.frame_id
        if not fl or not fr:
            return
        try:
            tf = self._tf_buf.lookup_transform(fl, fr, rclpy.time.Time())
        except TransformException:
            return  # frames not in TF yet; retry on next callback
        tx = tf.transform.translation.x
        override = float(self.get_parameter('baseline').value)
        baseline = abs(tx) if override <= 0.0 else override

        # Reference (stereo-left) = the camera in whose optical frame the OTHER
        # camera lies at +x (image right). tx>0 => right cam is at +x of left.
        if tx >= 0.0:
            ref, other = 'left', 'right'
        else:
            ref, other = 'right', 'left'
        ref_info = self._info_msg[ref]
        fx = ref_info.k[0]
        self._ref_frame = ref_info.header.frame_id
        self._out_info['left'] = self._make_info(ref_info, 0.0)
        self._out_info['right'] = self._make_info(ref_info, -fx * baseline)
        self._src_for = {'left': ref, 'right': other}
        self._assigned = True
        self.get_logger().info(
            f'stereo assigned: stereo-LEFT source=camera_{ref}, '
            f'baseline={baseline:.4f} m (tx={tx:+.4f}), frame={self._ref_frame}, '
            f'fx={fx:.3f}')

    def _img_cb(self, src: str, msg: Image) -> None:
        if not self._assigned:
            self._try_assign()
            if not self._assigned:
                return
        side = 'left' if self._src_for['left'] == src else 'right'
        msg.header.frame_id = self._ref_frame
        self._pub_img[side].publish(msg)
        info = self._out_info[side]
        info.header.stamp = msg.header.stamp
        info.header.frame_id = self._ref_frame
        self._pub_info[side].publish(info)


def main() -> None:
    rclpy.init()
    node = StereoInfoRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
