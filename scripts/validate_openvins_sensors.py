#!/usr/bin/env python3
"""Static + live checks for OpenVINS sensor configuration."""

from __future__ import annotations

import math
import re
import statistics
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu

PKG = Path(__file__).resolve().parents[1]
CALIB = PKG / 'config/openvins/studica_sim/kalibr_imucam_chain.yaml'
IMU_CFG = PKG / 'config/openvins/studica_sim/kalibr_imu_chain.yaml'
EST = PKG / 'config/openvins/studica_sim/estimator_config.yaml'
GEN = PKG / 'scripts/gen_openvins_calib.py'


def fail(msg: str) -> None:
    print(f'FAIL  {msg}')


def ok(msg: str) -> None:
    print(f'OK    {msg}')


def parse_yaml_pair(text: str, key: str) -> list[float]:
    m = re.search(rf'{re.escape(key)}:\s*\[([^\]]+)\]', text)
    if not m:
        raise ValueError(f'missing {key}')
    return [float(x.strip()) for x in m.group(1).split(',')]


def check_static() -> bool:
    good = True
    print('==> Static config checks')

    gen_out = subprocess.check_output([sys.executable, str(GEN)], text=True)
    expected = (PKG / 'config/openvins/studica_sim/kalibr_imucam_chain.yaml').read_text()

    on_disk = CALIB.read_text()
    for key in ('intrinsics', 'resolution'):
        if parse_yaml_pair(on_disk, key) != parse_yaml_pair(expected, key):
            fail(f'kalibr_imucam_chain.yaml stale ({key}); run gen_openvins_calib.py')
            good = False
        else:
            ok(f'kalibr_imucam {key} = {parse_yaml_pair(on_disk, key)}')

    imu = IMU_CFG.read_text()
    if 'update_rate: 200.0' not in imu:
        fail('kalibr_imu_chain update_rate != 200')
        good = False
    else:
        ok('kalibr_imu_chain update_rate = 200 Hz')

    est = EST.read_text()
    if 'track_frequency: 15.0' not in est:
        fail('estimator_config track_frequency != 15.0')
        good = False
    else:
        ok('estimator_config track_frequency = 15.0 Hz')

    baseline_checks = (
        ('downsample_cameras: false', 'downsample_cameras must be false (full-res tracking)'),
        ('init_max_features: 50', 'init_max_features must be 50 (Euroc baseline)'),
        ('num_pts: 250', 'num_pts must be 250 (rpng_sim baseline)'),
        ('try_zupt: false', 'try_zupt must be false (dynamic init baseline)'),
    )
    for needle, msg in baseline_checks:
        if needle not in est:
            fail(f'estimator_config baseline: {msg}')
            good = False
        else:
            ok(f'estimator_config {needle}')

    if 'accelerometer_random_walk: 0.141421' not in imu:
        fail('kalibr_imu_chain accel random walk not mapped from Gazebo bias')
        good = False
    else:
        ok('kalibr_imu_chain random walk mapped from Gazebo bias')

    if 'Wrote' not in gen_out:
        fail('gen_openvins_calib.py did not write output')
        good = False

    return good


class LiveProbe(Node):
    def __init__(self) -> None:
        super().__init__('validate_openvins_sensors')
        self.imu_sim_dts: list[float] = []
        self.cam_sim_dts: list[float] = []
        self.cam_wall_dts: list[float] = []
        self.cam_info: CameraInfo | None = None
        self._prev_imu = None
        self._prev_cam_sim = None
        self._prev_cam_wall = None
        self.create_subscription(Imu, '/imu', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera_left', self._on_cam, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, '/camera_left/camera_info', self._on_info, qos_profile_sensor_data)

    def _on_imu(self, msg: Imu) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._prev_imu is not None:
            self.imu_sim_dts.append(t - self._prev_imu)
        self._prev_imu = t

    def _on_cam(self, msg: Image) -> None:
        sim = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        wall = time.time()
        if self._prev_cam_sim is not None:
            self.cam_sim_dts.append(sim - self._prev_cam_sim)
            self.cam_wall_dts.append(wall - self._prev_cam_wall)
        self._prev_cam_sim = sim
        self._prev_cam_wall = wall

    def _on_info(self, msg: CameraInfo) -> None:
        if self.cam_info is None:
            self.cam_info = msg


def check_live(duration: float = 10.0) -> bool:
    print('==> Live topic checks')
    good = True
    rclpy.init()
    node = LiveProbe()
    t0 = time.time()
    while time.time() - t0 < duration and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)

    if len(node.imu_sim_dts) < 20:
        fail('/imu not publishing enough samples')
        good = False
    else:
        hz = 1.0 / statistics.mean(node.imu_sim_dts)
        if hz < 150:
            fail(f'/imu sim-time rate {hz:.1f} Hz (expected >= 150)')
            good = False
        else:
            ok(f'/imu sim-time rate {hz:.1f} Hz')

    if len(node.cam_sim_dts) < 8:
        fail('/camera_left not publishing enough samples')
        good = False
    else:
        sim_hz = 1.0 / statistics.mean(node.cam_sim_dts)
        wall_hz = 1.0 / statistics.mean(node.cam_wall_dts)
        rtf = statistics.mean(node.cam_sim_dts) / statistics.mean(node.cam_wall_dts)
        if not (13.5 <= sim_hz <= 16.5):
            fail(f'/camera_left sim-time rate {sim_hz:.2f} Hz (expected ~15)')
            good = False
        else:
            ok(f'/camera_left sim-time rate {sim_hz:.2f} Hz')
        ok(f'/camera_left wall-clock rate {wall_hz:.2f} Hz (RTF={rtf:.2f})')

    if node.cam_info is None:
        fail('/camera_left/camera_info missing')
        good = False
    else:
        k = node.cam_info.k
        fx, cx, cy = k[0], k[2], k[5]
        if node.cam_info.width != 640 or node.cam_info.height != 400:
            fail(f'camera_info resolution {node.cam_info.width}x{node.cam_info.height}')
            good = False
        elif not math.isclose(fx, 184.751, rel_tol=0.01):
            fail(f'camera_info fx={fx:.3f} (expected ~184.751)')
            good = False
        elif not math.isclose(cx, 320.0, abs_tol=1.0) or not math.isclose(cy, 200.0, abs_tol=1.0):
            fail(f'camera_info cx/cy={cx:.1f}/{cy:.1f}')
            good = False
        else:
            ok(f'camera_info 640x400 K fx={fx:.3f} cx={cx:.0f} cy={cy:.0f}')

    node.destroy_node()
    rclpy.shutdown()
    return good


def main() -> int:
    static_ok = check_static()
    live_ok = True
    if '--live' in sys.argv:
        live_ok = check_live()
    else:
        print('==> Skipping live checks (pass --live when stack is running)')
    return 0 if static_ok and live_ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
