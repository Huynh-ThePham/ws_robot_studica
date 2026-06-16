# mobile_robot — Studica Mobile Robot Simulation

A ROS 2 + Ignition Gazebo simulation platform for the **Studica mobile robot**: a
**four-wheel-drive (4WD) skid-steer** base whose sensors and drivetrain are modeled
on the real hardware — a Studica 360° LiDAR, an Orbbec Gemini E depth camera, a pair
of OmniVision OV9281 global-shutter mono cameras, a Studica NavX2-Micro IMU, and
four Studica Maverick 12 V gear motors. It ships with a warehouse world and is
intended as a clean, reproducible base for research in navigation, SLAM,
perception, and multi-sensor fusion.

## Documentation

- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) — full system architecture: the
  two-process model, data/TF flow, startup sequence, and design rationale.
- [`CONTRIBUTING.md`](CONTRIBUTING.md) — dev setup, conventions, PR checklist.
- [`CITATION.cff`](CITATION.cff) — how to cite this work.

## Features

- Accurate URDF/xacro model generated from the original CAD (inertials, meshes,
  collision primitives) with snake_case frames and a `base_footprint` root.
- **4WD skid-steer (differential) drive** controlled through `/cmd_vel`
  (`linear.x` + `angular.z`; non-holonomic, no sideways strafe).
- Full sensor suite bridged to standard ROS 2 message types.
- **OpenVINS VIO** on `/odom` (stereo OV9281 + NavX2 IMU) with wheel encoders on
  `/wheel_odom` for comparison and a noise-free **ground truth** on
  `/ground_truth/odom` for quantitative evaluation.
- **Calibrated camera model**: per-camera `camera_info` (intrinsics `K` + a
  Brown-Conrady distortion `D`) and matching lens-distorted `image_raw` streams.
- Ready-to-use **RViz 2** configuration showing every sensor stream, with the
  drifting estimate and the ground truth overlaid.
- A single, well-documented relay node — no hidden glue code.

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Ignition Gazebo 6 / Fortress (`ign gazebo`, **not** `gz sim`)

```bash
sudo apt install \
  ros-humble-desktop \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-ros-gz-bridge \
  ros-humble-ros-gz-image \
  ros-humble-tf2-ros \
  ignition-fortress
```

## Installation

### Option A — colcon (recommended)

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <repository-url> mobile_robot
cd ~/ros2_ws
colcon build --packages-select mobile_robot
source install/setup.bash
```

### Option B — run directly from the source tree

No build step is required; the scripts resolve paths relative to themselves.

## Quick start

After building (Option A), launch everything through the ROS 2 entry point:

```bash
ros2 launch mobile_robot bringup.launch.py
```

Or run the start script directly from the source tree (Option B, no build):

```bash
# Launches Ignition Gazebo + the ROS 2 bridge stack + RViz 2
bash scripts/start_all.sh
```

Both stop and restart the full stack cleanly. Pick the world with the
`WORLD_TEMPLATE` environment variable (see [Worlds](#worlds)):

```bash
WORLD_TEMPLATE=$(pwd)/worlds/vio_arena.sdf bash scripts/start_all.sh
```

> The default world (`worlds/warehouse.sdf`) downloads its models from Gazebo Fuel
> on the **first** launch, so the initial start needs internet and may take a
> minute; the assets are cached locally afterwards. The `mobile_robot.sdf` and
> `vio_arena.sdf` worlds are fully local and need no download.

Everything is generated into `/tmp` at launch, so the package tree stays clean.
Stop the whole stack with:

```bash
bash scripts/kill_stack.sh all
```

Verify all sensor topics are live:

```bash
bash scripts/check_sensors.sh
```

## Drive the robot

The base is a **4WD skid-steer (differential)** robot, so it is non-holonomic:
use `linear.x` (forward/back) and `angular.z` (turn). `linear.y` (strafe) has no
effect. Forward and turn can be commanded together to drive an arc:

```bash
# Forward
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"

# Rotate in place
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"

# Forward + turn at once (arc)
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.5}}"

# Stop
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

Limits: linear ≤ 0.5 m/s, angular ≤ 2.0 rad/s (set from the Maverick motor
speed). Like any skid-steer, turning involves a little tyre skid — that is
physically correct, not a simulation bug.

## Odometry & ground truth

**`/odom`** is the main pose estimate from [OpenVINS](https://docs.openvins.com/) visual-inertial odometry (stereo OV9281 + NavX2 IMU). OpenVINS subscribes to the ideal pinhole `/camera_left`, `/camera_right`, and `/imu`; `scripts/vio_odom_relay.py` converts `/ov_msckf/odomimu` into `/odom` plus TF `odom → base_footprint` **without wheel yaw alignment** (paper baseline). For fair VIO metrics use **`/ov_msckf/odomimu`** or `scripts/compare_openvins_baseline.sh`; legacy sim bootstrap: `-p align_yaw_to_wheel:=true`.

**What OpenVINS is good for here:** a **better local odometry layer** than wheel encoders on a skid-steer — especially **heading while turning**, where encoders over-report yaw. It is **not** map-based localization; it does not read `/scan` or a warehouse map.

**`/wheel_odom`** remains a separate encoder estimate for side-by-side comparison.

**`/ground_truth/odom`** is the exact world pose from the simulator (no slip, no noise), published in `map` as a **topic only** (not TF). Compare VIO or wheel odometry against it, e.g. with [`evo`](https://github.com/MichaelGrupp/evo):

```bash
python3 scripts/bench_odom.py --ros-args -p use_sim_time:=true
ros2 bag record /ground_truth/odom /odom /wheel_odom
evo_ape bag <bag> /ground_truth/odom /odom -va --plot
```

On launch, `display_ros2.sh` starts **stereo images first** (OpenVINS), waits for the filter, runs `openvins_init_motion.py` (rotate + short forward), then starts depth/RViz so CPU stays available for VIO init.

One-shot setup (clone, build, regenerate calibration):

```bash
bash scripts/setup_openvins.sh
source install/setup.bash
bash scripts/start_all.sh
# Warehouse map (needs Fuel on first run): WORLD_TEMPLATE=worlds/warehouse.sdf bash scripts/start_all.sh
python3 scripts/bench_odom.py --ros-args -p use_sim_time:=true
```

Manual build (if you already have `src/open_vins`):

```bash
python3 scripts/gen_openvins_calib.py
colcon build --base-paths src/open_vins --packages-select ov_core ov_init ov_msckf
colcon build && source install/setup.bash
```

Config: `config/openvins/studica_sim/` (`max_slam: 0` odometry-only MSCKF, URDF extrinsics via `gen_openvins_calib.py`, locked online calibration, `downsample_cameras: true`). Default world is `worlds/vio_arena.sdf` (checkerboard landmarks for FAST init); use `WORLD_TEMPLATE=worlds/warehouse.sdf` for the Fuel warehouse map.

A static identity `map → odom` is published for RViz overlay only. Disable it when a real localization node publishes `map → odom` (`-p publish_map_tf:=false` on `sim_relay.py`).

Wheel-encoder noise remains tunable via `sim_relay.py`: `noise_trans`, `noise_rot`, `noise_drift`, `vel_noise_lin`, `vel_noise_ang`, `noise_seed`.

## Autonomous navigation (RTAB-Map SLAM + Nav2)

A full self-driving stack layered on the VIO odometry:

```
             sensors + VIO                   RTAB-Map                  Nav2
stereo ─► [camera_info relay] ─► /stereo/* ─┐
/scan ───────────────────────────────────────┼─► visual loop closure ─┐
/depth_camera/points ──────────────────────────┤   /map + TF map→odom  ├─► costmaps (LiDAR + depth)
/imu + cam ─► odom→base_footprint ────────────┘                        │   NavFn + MPPI
                 (vio_odom_relay)                                      └─► /cmd_vel → robot
```

- **stereo_camera_info_relay** (`scripts/stereo_camera_info_relay.py`) makes the
  sim's stereo usable for visual SLAM. The Gazebo cameras are already
  **rectified**, but their `camera_info` still carries the Brown-Conrady `D` (it
  belongs to the *distorted* `image_raw`) and the right `P` has no baseline —
  feeding that to a stereo pipeline would rectify twice and yield no depth. The
  relay zeroes `D`, rebuilds `P` with the stereo baseline, and auto-detects the
  left/right roles from TF, republishing a clean pair on
  `/stereo/{left,right}/{image_rect,camera_info}`.
- **RTAB-Map** (`rtabmap_slam/rtabmap`) is the SLAM layer: **stereo visual SLAM
  with appearance-based (bag-of-words) loop closure**, plus a **2D-LiDAR
  occupancy grid** for clean Nav2 costmaps. It takes odometry from the VIO TF
  `odom → base_footprint` and publishes **`map → odom`** and the **`/map`** grid.
  Graph SLAM (mapping) or pure localization on a saved database.
- **Nav2** runs the `NavfnPlanner` and the **MPPI controller** (Model Predictive
  Path Integral — samples thousands of trajectories per cycle and scores them
  with a set of critics; smooth and forward-biased, which also keeps the VIO
  well-conditioned), plus recovery behaviors and the BT navigator. **Obstacle
  avoidance uses two sensors:** LiDAR `/scan` (long range) **and** depth point
  cloud `/depth_camera/points` (close range, low obstacles the LiDAR clip
  misses). The global costmap static layer subscribes to RTAB-Map's `/map`.
  Output `/cmd_vel` is bridged ROS→Gazebo and drives the DiffDrive. **No
  `amcl`/`map_server`** — map and localization come from RTAB-Map.

### Install (once)

Nav2 + RTAB-Map are standard ROS 2 Humble binaries:

```bash
bash scripts/install_nav_deps.sh        # apt: navigation2, nav2-bringup, rtabmap-ros
# (equivalently: rosdep install --from-paths . --ignore-src -y)
```

To build these stacks from source instead, see `nav.repos`.

### Build a map (SLAM)

Two terminals. Use **`start_autonomy.sh`** (sets `PUBLISH_MAP_TF=0` and the
canonical OpenVINS baseline automatically):

```bash
# terminal 1 — sim + VIO (wait for "AUTONOMY STACK READY")
bash scripts/start_autonomy.sh

# terminal 2 — RTAB-Map + Nav2 (preflight waits for sensors)
bash scripts/navigation.sh
```

Manual equivalent:

```bash
PUBLISH_MAP_TF=0 OPENVINS_CONFIG_DIR=studica_sim_baseline bash scripts/start_all.sh
bash scripts/navigation.sh
```

In RViz, use the **Nav2 Goal** tool to send a goal pose; the robot plans and
drives there autonomously while RTAB-Map grows the map. Drive it around (manual
`Teleop` panel or repeated goals) to cover the area; the map is saved to
`~/.ros/rtabmap.db` on shutdown.

### Reuse a map (localization only)

After a mapping run, relocalize on the saved database instead of rebuilding:

```bash
bash scripts/start_autonomy.sh                    # terminal 1
bash scripts/navigation.sh localization:=true       # terminal 2
```

### Launch arguments (`launch/navigation.launch.py`)

| Arg | Default | Meaning |
|-----|---------|---------|
| `localization` | `false` | `false` = mapping (fresh map); `true` = localize on the saved DB |
| `database_path` | `~/.ros/rtabmap.db` | RTAB-Map database file |
| `params_file` | `config/nav2/nav2_params.yaml` | Nav2 parameters |
| `use_sim_time` | `true` | Use `/clock` |
| `rviz` | `false` | Open a second RViz with the Nav2 view (terminal 1 already runs `display.rviz`) |

Files: `config/nav2/nav2_params.yaml` (Nav2 + MPPI tuning), `config/nav2.rviz`
(RViz view), `launch/navigation.launch.py` (relay + RTAB-Map + Nav2 + RViz),
`scripts/stereo_camera_info_relay.py` (stereo `camera_info` fix), `nav.repos`
(optional source build).

**Performance.** This stack runs VIO, stereo visual SLAM and a sampling-based
MPPI controller together, which is CPU-intensive. If the real-time factor drops
(or VIO starts dropping frames), lower MPPI `batch_size` (2000 → 1000) and/or
`time_steps` (56 → 40) in `config/nav2/nav2_params.yaml`, and/or reduce RTAB-Map
`Rtabmap/DetectionRate` (1.5 → 1.0) in `launch/navigation.launch.py`.

## Cameras (intrinsics & distortion)

Each camera publishes a `sensor_msgs/CameraInfo` on `<camera>/camera_info` with a
pinhole intrinsic matrix `K` derived from its resolution and FOV, and a
Brown-Conrady (`plumb_bob`) distortion vector `D` representing the ~120° OV9281
lens. Because Ignition's ogre2 backend cannot render the `<distortion>` tag,
`scripts/camera_distort.py` warps the image to match `D`, so for each mono camera:

| Topic | Content |
|-------|---------|
| `/camera_left` | ideal **pinhole** frame from Gazebo (undistorted reference) |
| `/camera_left/image_raw` | **distorted** frame, consistent with `camera_info.D` |
| `/camera_left/camera_info` | `K` + `D` (`plumb_bob`) |

Feed `image_raw` + `camera_info` to a perception stack and rectify it yourself
(the standard pipeline). The `D` coefficients are representative of a 120° lens,
**not** a calibration of a specific unit — replace them with your own checkerboard
calibration (in `urdf/mobile_robot.gazebo.xacro`) for metric-accurate work.

The **depth camera** is a rectified sensor, so its `D` is zero. Ignition's
`depth_camera` reports a `K` for the wrong resolution, so `sim_relay.py` rebuilds
a correct pinhole `K` from the real 640×480 image and the configured 79° HFOV and
republishes `/depth_camera/camera_info`.

## Architecture

```
                  ign gazebo  (sim time, /clock)
                            │
           ros_gz_bridge  +  ros_gz_image_bridge
                            │
  raw topics:  /scan /imu /joint_states /camera_* /camera_*/camera_info
               /depth_camera /depth_camera/points_gz
               wheel_odom (encoders)     ground_truth (true pose)
                            │
   ┌───────────────┬────────┴────────────┬─────────────────────┐
robot_state_   camera_distort.py     sim_relay.py        OpenVINS + vio_odom_relay
publisher      warp → image_raw      /wheel_odom + GT    stereo+IMU → /odom + TF
(URDF TF)      (matches D)           + map→odom          (/scan /imu pass-through)
   │               │                 + depth cloud fix
   │               │                       │
   └───────────────┴───────────────────────┴─────────────────────┘
                       RViz 2  (Fixed Frame: map)
```

### Why a relay node?

A few Ignition Gazebo 6 outputs cannot be made to match the URDF frame names — or
the desired *realism* — through SDF alone, so `scripts/sim_relay.py` and
`scripts/camera_distort.py` correct them while **preserving the original
simulation timestamp** (this keeps the TF tree on one monotonic clock and
eliminates the *"jump back in time"* resets):

| Gazebo topic | Issue | Published as |
|--------------|-------|--------------|
| `/odom_gz` (wheel encoders) | only odometry, no TF; no encoder noise | `/wheel_odom` (drifting encoder estimate, topic only) |
| `/ground_truth_gz` (true pose) | scoped frame; would clash in TF | `/ground_truth/odom` in `map` (topic only) + static `map → odom` |
| OpenVINS inputs | global TF would clash | `/ov_msckf/odomimu` → `/odom` + TF `odom → base_footprint` via `vio_odom_relay.py` |
| `/depth_camera/points_gz` | frame id is the scoped sensor name; points use Gazebo body convention (X fwd, Y left, Z up) | `/depth_camera/points` in `depth_camera_link` |
| `/depth_camera/camera_info_gz` | intrinsics `K` reported for the wrong resolution | `/depth_camera/camera_info` with `K` rebuilt from 640×480 + HFOV |
| `/camera_*` (pinhole) | ogre2 cannot render `<distortion>` | `/camera_*/image_raw` warped to match `camera_info.D` |

Everything else (`/joint_states`, `/scan`, `/imu`, the RGB `camera_info`, the raw
pinhole images) is bridged straight through because Gazebo already stamps it with
simulation time and uses the correct frame ids.

## ROS 2 topics

| Topic | Type | Frame |
|-------|------|-------|
| `/clock` | `rosgraph_msgs/Clock` | — |
| `/cmd_vel` | `geometry_msgs/Twist` | — (command to base) |
| `/odom` | `nav_msgs/Odometry` | `odom` → `base_footprint` (OpenVINS VIO) |
| `/wheel_odom` | `nav_msgs/Odometry` | `odom` → `base_footprint` (encoder estimate, comparison) |
| `/ov_msckf/odomimu` | `nav_msgs/Odometry` | `global` → `imu` (raw OpenVINS output) |
| `/ground_truth/odom` | `nav_msgs/Odometry` | `map` → `base_footprint` (true pose, topic only) |
| `/joint_states` | `sensor_msgs/JointState` | wheel joints |
| `/scan` | `sensor_msgs/LaserScan` | `lidar_link` |
| `/imu` | `sensor_msgs/Imu` | `imu_link` |
| `/camera_left` | `sensor_msgs/Image` | `camera_left_optical_frame` (pinhole reference) |
| `/camera_left/image_raw` | `sensor_msgs/Image` | `camera_left_optical_frame` (distorted) |
| `/camera_left/camera_info` | `sensor_msgs/CameraInfo` | `camera_left_optical_frame` |
| `/camera_right` + `/camera_right/image_raw` + `/camera_right/camera_info` | as above | `camera_right_optical_frame` |
| `/depth_camera` | `sensor_msgs/Image` | `depth_camera_link` |
| `/depth_camera/camera_info` | `sensor_msgs/CameraInfo` | `depth_camera_link` |
| `/depth_camera/points` | `sensor_msgs/PointCloud2` | `depth_camera_link` |

## TF tree

```
map                              (sim_relay.py static identity for RViz; RTAB-Map when navigating, with PUBLISH_MAP_TF=0)
└── odom
    └── base_footprint           (vio_odom_relay.py, from OpenVINS)
        └── base_link            (static)
            ├── wheel_front_left / _front_right / _rear_left / _rear_right
            ├── lidar_link
            ├── imu_link
            ├── depth_camera_link → depth_camera_optical_frame
            ├── camera_left_link  → camera_left_optical_frame
            ├── camera_right_link → camera_right_optical_frame
            └── decxin_left_link / decxin_right_link
```

`/ground_truth/odom` is published in `map` as a topic only — it is intentionally
**not** in the TF tree (that would give `base_footprint` two parents).

## RViz displays (`config/display.rviz`)

RobotModel, TF, LaserScan, PointCloud2 (depth), three Image views (left / right
**distorted** `image_raw` + depth), a **VIO (OpenVINS /odom)** arrow track (red),
a **GroundTruth** arrow track (green, `/ground_truth/odom`), and a ground
Grid. Fixed frame: `map` — the red and green tracks start together and separate as
odometry drifts.

## Worlds

Select a world with `WORLD_TEMPLATE=<path> bash scripts/start_all.sh`; the
default is `warehouse.sdf`.

| World | Contents | Network |
|-------|----------|---------|
| `warehouse.sdf` (default) | Full warehouse: shelves, barriers, chairs, table, people — for navigation/SLAM in a realistic cluttered scene | Gazebo Fuel models on first launch |
| `vio_arena.sdf` | Self-contained arena with high-contrast checkerboards, stripe/landmark panels and a colored post grid — tuned for visual(-inertial) odometry and feature tracking | Fully local |
| `mobile_robot.sdf` | Empty ground plane — minimal scene for drivetrain/odometry/controller tests | Fully local |

All three spawn the robot at the origin facing **+X** and use identical ODE
physics, so robot behavior is consistent across worlds.

## Sensor specifications

Sensor and drivetrain parameters are tuned to the real hardware on the robot:

| Sensor | Real hardware | Rate | Modeled details |
|--------|---------------|------|-----------------|
| 2D LiDAR | Studica 360° LiDAR (#70500) | 10 Hz | 360 samples, **180° front** (device is 360°, clipped for the low mount), 0.12–8 m, σ≈0.015 m |
| Depth camera | Orbbec Gemini E | 15 Hz | 640×480, 79°×~63° FOV, 0.2–2.5 m point cloud |
| Mono cameras (×2) | OmniVision OV9281 | 15 Hz (sim) | 640×400 **mono8** global shutter, ~120° lens; `camera_info` (K + Brown-Conrady D) + distorted `image_raw` |
| IMU | Studica NavX2-Micro | 200 Hz | gyro/accel Gaussian noise + bias (±2000°/s, ±16 g) |
| Drivetrain | 4× Maverick 12 V 61:1 | — | **4WD skid-steer** (differential), ≤0.5 m/s, ≤2.0 rad/s, ≤1.5 m/s², 1464 encoder counts/rev |

> To restore a full 360° LiDAR sweep, widen `min_angle`/`max_angle` to
> `-3.14159`/`3.14159` in `urdf/mobile_robot.gazebo.xacro` (the rear arc will then
> include returns from the robot body, which you can mask with a laser filter).

## Package layout

```
mobile_robot/
├── config/         RViz configs + node parameters (Nav2, OpenVINS, RTAB-Map)
├── launch/         ROS 2 launch entry point
├── meshes/         STL meshes
├── scripts/        Simulation / bridge / utility scripts
├── urdf/           Xacro sources (modular)
└── worlds/         Gazebo worlds (warehouse / vio_arena / empty — see Worlds)
```

### Scripts

| Script | Description |
|--------|-------------|
| `gpu_env.sh` | NVIDIA PRIME offload for Gazebo + RViz (sourced by launch scripts) |
| `start_all.sh` | Stop any old stack, then start Gazebo + bridge + RViz (GPU on by default) |
| `ign_gazebo.sh` | Simulation only (generates model/world into `/tmp`) |
| `display_ros2.sh` | Bridge + relay + `robot_state_publisher` + RViz (`PUBLISH_MAP_TF=0` to let SLAM own `map→odom`) |
| `start_autonomy.sh` | Terminal 1 for navigation: sim + VIO with `PUBLISH_MAP_TF=0` + baseline OpenVINS |
| `navigation.sh` | Terminal 2: preflight + RTAB-Map + Nav2 (`localization:=true` to reuse map) |
| `install_nav_deps.sh` | Install the Nav2 + RTAB-Map apt binaries |
| `stereo_camera_info_relay.py` | Fix rectified-stereo `camera_info` (zero `D`, baseline in `P`) for RTAB-Map visual SLAM |
| `ros_gz_bridge.sh` | Topic bridge (clock, cmd_vel, wheel_odom, ground_truth, scan, imu, joints, camera_info, points) |
| `ros_gz_image_bridge.sh` | Image bridge (3 cameras) |
| `setup_openvins.sh` | Clone OpenVINS, build packages, regenerate calibration |
| `openvins.sh` | Launch OpenVINS stereo+IMU VIO (`/ov_msckf/odomimu`) |
| `wait_for_openvins.py` | Block until first `/ov_msckf/odomimu` (VIO initialized) |
| `openvins_init_motion.py` | Rotate + short forward burst so OpenVINS can initialize yaw |
| `gen_openvins_calib.py` | Regenerate camera–IMU extrinsics from URDF into OpenVINS yaml |
| `ros_gz_image_bridge_stereo.sh` | Bridge left/right cameras only (start before OpenVINS) |
| `ros_gz_image_bridge_depth.sh` | Bridge depth camera (start after VIO init) |
| `bench_odom.py` | Compare `/odom` vs `/wheel_odom` vs `/ground_truth/odom` after a test drive |
| `compare_openvins_baseline.sh` | Paper baseline: `/ov_msckf/odomimu` vs GT (no wheel yaw hack) |
| `compare_odom_gt.sh` | Compare `/odom`, wheel, EKF vs GT while driving |
| `run_openvins_validation.sh` | Headless static + live sensor + baseline bench |
| `validate_openvins_sensors.py` | Static/live OpenVINS config and rate checks |
| `eval_openvins_baseline.py` | Raw OpenVINS pose vs GT (used by compare script) |
| `vio_odom_relay.py` | Relay OpenVINS output to `/odom` + TF `odom → base_footprint` |
| `sim_relay.py` | `/wheel_odom`, `/ground_truth/odom`, `map→odom`, depth-cloud frame (see *Architecture*) |
| `camera_distort.py` | Warps the pinhole images into distorted `image_raw` matching each `camera_info.D` |
| `kill_stack.sh` | Stop processes (`all`, `ign`, `display`, `nav`); `all` also sweeps orphaned FastDDS `/dev/shm` segments |
| `check_sensors.sh` | Assert every sensor topic publishes |
| `wait_for_nav_ready.py` | Preflight: block until all nav sensors + TF are ready |
| `setup_robot_localization.sh` | Install robot_localization (wheel+IMU EKF, optional) |

## Performance

The camera suite (two 640×400 @ 15 Hz mono cameras in sim, plus depth
point cloud) is the heaviest part of the simulation. On an **integrated
GPU** the real-time factor can drop well below 1.0; a **discrete GPU** is
strongly recommended for full-rate sensors.

### NVIDIA GPU (hybrid / Optimus laptops)

Launch scripts **enable NVIDIA render offload by default** (`scripts/gpu_env.sh`):
Gazebo ogre2 camera rendering and RViz OpenGL run on the discrete GPU instead of
Intel iGPU. Verify after launch:

```bash
nvidia-smi                    # ign gazebo should show GPU memory / utilization
glxinfo | grep "OpenGL renderer"   # should report NVIDIA, not Intel
```

Disable offload (e.g. debugging on iGPU only): `USE_GPU=0 bash scripts/start_all.sh`

Headless Gazebo (no GUI window, sensors still render on GPU):  
`GZ_HEADLESS=1 bash scripts/start_all.sh`

**Note:** OpenVINS itself is CPU-only (OpenCV KLT); GPU helps **sim camera render**
and **RViz**, not the VIO math.

To trade fidelity for speed:

- Lower the camera `update_rate` and/or `width`/`height` in
  `urdf/mobile_robot.gazebo.xacro` (default sim: **640×400 @ 15 Hz**; full sensor: 1280×800 @ 30 Hz).
- Reduce the depth camera rate / disable the point cloud if unused.
- Close the RViz image panels (decoding three streams adds load).
- Prefer the lighter local worlds (`vio_arena.sdf`, `mobile_robot.sdf`) over the
  warehouse for controller/odometry work.

## Troubleshooting

- **Always stop the full stack before relaunching** (`kill_stack.sh all`).
  Restarting only the display side while Gazebo keeps running can momentarily
  rewind `/clock` and reset the TF buffer.
- **`wait_for_sim` times out (`missing: /clock, /scan, ...`) even though the
  bridge started.** Usually stale FastDDS shared-memory segments from previous
  sessions break ROS 2 discovery (they accumulate when processes are killed with
  `SIGKILL`). `kill_stack.sh all` now sweeps them automatically; to clear them
  manually when no ROS node is running:
  ```bash
  rm -f /dev/shm/fastrtps_*
  ```
- **OpenVINS never initializes / `start_autonomy.sh` hangs at "init motion".**
  The dynamic initializer needs visual parallax. The loop init drives the robot
  until the filter converges; if it still fails, check `/tmp/openvins.log` for
  `failed ... init` and confirm the cameras publish (`check_sensors.sh`). Worlds
  with sparse features (e.g. an empty plane) can prevent VIO init — use
  `vio_arena.sdf`.
- **Nav2 goal is ACCEPTED then immediately ABORTED.** Confirm the lifecycle nodes
  are active (`ros2 lifecycle get /controller_server` → `active`) and that
  RTAB-Map publishes `/map` (`ros2 topic echo /map --field info --once`). If
  `navigation.sh` was started before terminal 1 was ready, restart it.
- **No images in RViz**: ensure `ros-humble-ros-gz-image` is installed.
- **Robot does not move**: confirm `/cmd_vel` reaches Gazebo with
  `ign topic -e -t /cmd_vel`.

## License

Released under the BSD-3-Clause license. See [LICENSE](LICENSE).

## Citation

If you use this platform in academic work, please cite it. Citation metadata is
in [`CITATION.cff`](CITATION.cff); GitHub renders a ready-to-copy citation from
it ("Cite this repository"). Please also acknowledge the upstream projects this
builds on: [OpenVINS](https://github.com/rpng/open_vins),
[RTAB-Map](https://github.com/introlab/rtabmap), and
[Nav2](https://github.com/ros-navigation/navigation2).
