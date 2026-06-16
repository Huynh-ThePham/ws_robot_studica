# Architecture

This document describes how the simulation and the autonomy stack fit together,
the data/TF flow at runtime, the startup sequence, and the design rationale
behind a few non-obvious choices.

## 1. Two-process model

The system runs as two cooperating stacks, launched in two terminals:

```
TERMINAL 1  (scripts/start_autonomy.sh)        TERMINAL 2  (scripts/navigation.sh)
  Ignition Gazebo + sensor bridges               stereo_sync   (stereo -> RGBDImage)
  OpenVINS visual-inertial odometry              RTAB-Map      (global SLAM + loop closure)
  vio_odom_relay  (odom -> base_footprint)       Nav2          (planner + MPPI controller)
  --------------------------------------         --------------------------------------
  provides: TF odom->base_footprint,             provides: TF map->odom, /map grid,
            sensor topics, /clock                          /cmd_vel
```

- **Terminal 1** answers *"how far has the robot moved since it started?"* — a
  fast, smooth local odometry (~130 Hz) that drifts slowly.
- **Terminal 2** answers *"where is the robot on the global map, and how does it
  reach the goal?"* — low-rate global localization + map correction (loop
  closure) plus path planning and control.

## 2. Components

| Component | Package / script | Role | Rate |
|---|---|---|---|
| Gazebo + `ros_gz_bridge` | `ros_gz_bridge.sh` | Sensor source + sim clock | — |
| OpenVINS | `openvins.sh` (`ov_msckf`) | Stereo + IMU VIO (MSCKF+SLAM) | ~130 Hz |
| `vio_odom_relay` | `vio_odom_relay.py` | `/ov_msckf/odomimu` → `/odom` + TF `odom→base_footprint` | ~130 Hz |
| `stereo_camera_info_relay` | `stereo_camera_info_relay.py` | Fix `camera_info` (D=0, baseline in P) for rectified stereo | ~15 Hz |
| `stereo_sync` | `rtabmap_sync/stereo_sync` | Pack stereo pair into one `RGBDImage` | ~15 Hz |
| RTAB-Map | `rtabmap_slam/rtabmap` | Global SLAM, loop closure, TF `map→odom`, `/map` | ~1.5 Hz |
| Nav2 planner | `nav2_planner` (NavFn) | Global path on the global costmap | replan |
| Nav2 controller | `nav2_mppi_controller` (MPPI) | Path following + obstacle avoidance → `/cmd_vel` | 20 Hz |

## 3. Data flow

```
Gazebo ──(ros_gz_bridge)──► /clock, /scan, /imu, /camera_left, /camera_right,
                             /camera_*/camera_info, /depth_camera/points, /joint_states
                                  │
  stereo ─► OpenVINS ─► /ov_msckf/odomimu ─► vio_odom_relay ─► /odom + TF(odom→base_footprint)
                                  │
  /camera_* ─► stereo_camera_info_relay ─► /stereo/* ─► stereo_sync ─► /stereo/rgbd_image
                                                                          │
  /scan ──────────────────────────────────────────────────────────────────┴─► RTAB-Map
                                                                  │
                                              TF(map→odom) + /map (occupancy grid)
                                                                  │
                          Nav2: global/local costmaps (/scan + /depth_camera/points)
                                planner (NavFn) + controller (MPPI) ─► /cmd_vel ─► Gazebo
```

OpenVINS and RTAB-Map are complementary: RTAB-Map does **not** modify OpenVINS's
odometry; it only adjusts the `map → odom` transform on top of it whenever loop
closure corrects accumulated drift.

## 4. TF tree

```
map                      (owned by RTAB-Map; identity until first correction)
 └─ odom                 (owned by vio_odom_relay, from OpenVINS VIO)
     └─ base_footprint   (robot root)
         ├─ lidar_link
         ├─ camera_left_optical_frame / camera_right_optical_frame
         ├─ depth_camera_link
         └─ imu_link
```

`map → odom` and `odom → base_footprint` are dynamic; everything below
`base_footprint` is static (from the URDF via `robot_state_publisher`).

When running **without** the autonomy stack, `sim_relay.py` can publish a static
`map → odom` identity for RViz. The autonomy launch disables this
(`PUBLISH_MAP_TF=0`) so RTAB-Map owns `map → odom` exclusively.

## 5. Startup sequence

### Terminal 1 — `start_autonomy.sh` → `start_all.sh` → `display_ros2.sh`

Each step waits for the previous one to become ready (no fixed sleeps on the
critical path):

1. Set env: `NAV_STACK=1`, `PUBLISH_MAP_TF=0`, `OPENVINS_CONFIG_DIR=studica_sim_baseline`.
2. Launch Gazebo (the generated world in `/tmp`).
3. `ros_gz_bridge` + stereo image bridge → ROS sensor topics.
4. `wait_for_sim.py` blocks until the sim topics appear.
5. `sim_relay.py` (ground truth, depth cloud fix; static map→odom disabled).
6. `robot_state_publisher` (static robot TF).
7. Generate OpenVINS calibration from the URDF, then start OpenVINS.
8. **Loop init motion** (`openvins_init_motion.py --loop`): drive gentle
   alternating forward arcs (continuous parallax) until `/ov_msckf/odomimu`
   appears, then stop. See §6.
9. `vio_odom_relay.py` → `/odom` + TF `odom→base_footprint`.
10. Depth image bridge + `camera_distort.py` (started after VIO init to avoid
    competing for CPU during initialization).
11. RViz, then `wait_for_nav_ready.py` preflight → prints `AUTONOMY STACK READY`.

### Terminal 2 — `navigation.sh` → `navigation.launch.py`

1. `wait_for_nav_ready.py` preflight (blocks until terminal 1 is fully up).
2. `stereo_camera_info_relay` (lightweight).
3. **Nav2 first** (delay 2 s) — see §7.
4. `stereo_sync` (delay 12 s).
5. RTAB-Map (delay 15 s) in mapping or `localization:=true` mode.

## 6. Design rationale

### Why loop-based VIO initialization
OpenVINS dynamic initialization needs visual parallax (translation). A one-shot
"wiggle" fails if the filter misses that single motion window — the robot then
sits still, so no parallax is ever produced and init never triggers. The loop
mode keeps the robot translating in gentle arcs until the filter publishes,
then stops immediately. This made initialization deterministic (~3 s).

### Why stereo goes through `stereo_sync` (RGBD), not RTAB-Map stereo mode
RTAB-Map's *stereo* input callback has no synchronization combo with a 2D laser
scan (only stereo / stereo+odom exist), so the scan is never attached and the
occupancy grid stays empty. Its *RGBD* callback **does** support scan
(`rgbd + scan`). We therefore pack the stereo pair into an `RGBDImage` with
`stereo_sync` and run RTAB-Map in RGBD mode — keeping stereo visual loop closure
**and** a clean LiDAR occupancy grid.

### Why Nav2 starts before RTAB-Map
Nav2's lifecycle manager aborts the entire bringup if a configure/activate
service call is starved of CPU (it gives up in milliseconds). RTAB-Map RGBD +
`stereo_sync` are CPU-heavy at startup. Bringing Nav2 up first, on an otherwise
idle CPU, lets it activate cleanly (~1 s); the global costmap tolerates a missing
`/map` and picks it up once RTAB-Map starts publishing.

### Why `camera_info` is rewritten for RTAB-Map
The simulated cameras publish already-rectified images, but their `camera_info`
still carries non-zero distortion `D`. Feeding that to RTAB-Map would rectify
twice. `stereo_camera_info_relay` republishes the pair with `D = 0` and the
baseline encoded in the projection matrix `P`.

## 7. Obstacle avoidance

Both the global and local costmaps fuse **two** sensors:

- `/scan` (2D LiDAR) — primary planar obstacles.
- `/depth_camera/points` (depth point cloud) — obstacles the LiDAR plane misses
  (low or overhanging objects), height-filtered to `[0.12, 1.0] m`.

The global costmap also uses RTAB-Map's `/map` as its static layer.
