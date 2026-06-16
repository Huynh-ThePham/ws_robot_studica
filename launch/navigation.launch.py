#!/usr/bin/env python3
"""Autonomous navigation stack for the Studica robot: RTAB-Map SLAM + Nav2.

Run the simulation + odometry stack first (it provides /scan, /odom, the
TF odom -> base_footprint from OpenVINS VIO, robot TF, and /clock):

    bash scripts/start_all.sh           # terminal 1

Then bring up navigation:

    ros2 launch mobile_robot navigation.launch.py            # build a map
    ros2 launch mobile_robot navigation.launch.py localization:=true  # reuse map

What this launch adds on top of the running sim:
  * stereo_camera_info_relay: republishes the rectified /camera_left|right pair
    with corrected camera_info (zero D, baseline in P) on /stereo/{left,right}/*.
  * RTAB-Map (rtabmap_slam/rtabmap): STEREO visual SLAM with appearance-based
    (bag-of-words) loop closure + a 2D-LiDAR occupancy grid, driven by the
    external VIO odometry (TF odom -> base_footprint). Publishes TF map -> odom
    and the /map grid.
  * Nav2 (nav2_bringup/navigation_launch.py): dual-sensor costmaps (LiDAR /scan +
    depth /depth_camera/points), NavFn planner, MPPI controller, behaviors,
    BT navigator -> /cmd_vel. Requires depth bridge running (start_all.sh).
    No amcl/map_server: localization + map come from RTAB-Map.
  * RViz with the Nav2 view (set goals with the "Nav2 Goal" tool).

Args:
  use_sim_time (true)   use /clock
  localization (false)  false = mapping (fresh map); true = localize on the
                        existing RTAB-Map database (no new nodes added)
  database_path         RTAB-Map db file (default ~/.ros/rtabmap.db)
  params_file           Nav2 params (default config/nav2/nav2_params.yaml)
  rviz (false)          open Nav2 RViz (display.rviz already runs in terminal 1)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    # Resolve our own files relative to this script so the launch also works
    # when run from the source tree (no colcon build required), matching the
    # rest of this package.
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    default_params = os.path.join(pkg_dir, 'config', 'nav2', 'nav2_params.yaml')
    default_rviz = os.path.join(pkg_dir, 'config', 'nav2.rviz')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    localization = LaunchConfiguration('localization')
    database_path = LaunchConfiguration('database_path')
    params_file = LaunchConfiguration('params_file')
    rviz = LaunchConfiguration('rviz')

    args = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('localization', default_value='false'),
        DeclareLaunchArgument(
            'database_path',
            default_value=os.path.join(os.path.expanduser('~'), '.ros', 'rtabmap.db')),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('rviz', default_value='false'),
    ]

    relay_script = os.path.join(pkg_dir, 'scripts', 'stereo_camera_info_relay.py')

    # --- Stereo camera_info relay (must start before stereo_sync) ---
    stereo_relay = ExecuteProcess(
        cmd=['python3', relay_script, '--ros-args', '-p', 'use_sim_time:=true'],
        output='screen',
    )

    # --- stereo_sync: pack the rectified stereo pair into a single RGBDImage.
    # RTAB-Map's *stereo* callback cannot be synchronized with a 2D laser scan
    # (no stereo+scan2d sync combo exists), but its *RGBD* callback CAN
    # (rgbdScan2d). So we feed stereo through stereo_sync and run RTAB-Map in
    # RGBD mode -> we keep stereo visual loop closure AND a clean LiDAR grid. ---
    stereo_sync = Node(
        package='rtabmap_sync', executable='stereo_sync', name='stereo_sync',
        output='screen',
        parameters=[{
            'approx_sync': True,
            'use_sim_time': use_sim_time,
            'qos': 1,                     # relay publishes RELIABLE
            'qos_camera_info': 1,
            'topic_queue_size': 30,
            'sync_queue_size': 30,
        }],
        remappings=[
            ('left/image_rect', '/stereo/left/image_rect'),
            ('right/image_rect', '/stereo/right/image_rect'),
            ('left/camera_info', '/stereo/left/camera_info'),
            ('right/camera_info', '/stereo/right/camera_info'),
            ('rgbd_image', '/stereo/rgbd_image'),
        ],
    )

    # --- RTAB-Map: RGBD visual SLAM (appearance-based loop closure) fed from the
    # stereo pair + 2D-LiDAR occupancy grid, driven by the external OpenVINS VIO
    # odometry (TF odom -> base_footprint). RTAB-Map owns map -> odom and /map. ---
    rtabmap_params = {
        'frame_id': 'base_footprint',
        'map_frame_id': 'map',
        'odom_frame_id': 'odom',          # odometry from TF (vio_odom_relay)
        'subscribe_rgbd': True,           # stereo packed as RGBDImage
        'rgbd_cameras': 1,
        'subscribe_scan': True,           # 2D occupancy grid for Nav2
        'subscribe_stereo': False,
        'subscribe_depth': False,
        'subscribe_rgb': False,
        'subscribe_odom_info': False,
        'approx_sync': True,              # rgbd (15 Hz) vs scan (10 Hz)
        'topic_queue_size': 30,
        'sync_queue_size': 30,
        'wait_for_transform': 0.3,
        'use_sim_time': use_sim_time,
        'database_path': database_path,
        'qos_image': 1,                   # stereo_sync publishes RELIABLE
        'qos_camera_info': 1,
        'qos_scan': 2,                    # /scan: best-effort tolerant
        # Loop closure: appearance (bag-of-words) detection + visual PnP check.
        'Reg/Strategy': '0',              # 0 = Vis (visual registration)
        'Reg/Force3DoF': 'true',          # planar ground robot
        'Vis/EstimationType': '1',        # 3D->2D PnP (stereo gives 3D points)
        'Vis/MinInliers': '15',
        'Kp/MaxFeatures': '500',
        'RGBD/CreateOccupancyGrid': 'true',
        'RGBD/NeighborLinkRefining': 'true',
        'RGBD/ProximityBySpace': 'true',
        'RGBD/AngularUpdate': '0.05',
        'RGBD/LinearUpdate': '0.05',
        'RGBD/OptimizeFromGraphEnd': 'false',
        'Rtabmap/DetectionRate': '1.5',   # loop-closure detection rate (Hz)
        # Occupancy grid (/map) from the 2D laser scan (cleaner than stereo depth).
        'Grid/Sensor': '0',               # 0 = laser scan
        'Grid/CellSize': '0.05',
        'Grid/RangeMax': '7.0',
        'Grid/RayTracing': 'true',
        'Grid/3D': 'false',
    }
    remaps = [
        ('rgbd_image', '/stereo/rgbd_image'),
        ('scan', '/scan'),
    ]

    mapping_params = dict(rtabmap_params, **{'Mem/IncrementalMemory': 'true'})
    rtabmap_mapping = Node(
        package='rtabmap_slam', executable='rtabmap', name='rtabmap',
        output='screen', parameters=[mapping_params], remappings=remaps,
        arguments=['--delete_db_on_start'],
        condition=UnlessCondition(localization),
    )

    loc_params = dict(rtabmap_params, **{
        'Mem/IncrementalMemory': 'false',
        'Mem/InitWMWithAllNodes': 'true',
    })
    rtabmap_localization = Node(
        package='rtabmap_slam', executable='rtabmap', name='rtabmap',
        output='screen', parameters=[loc_params], remappings=remaps,
        condition=IfCondition(localization),
    )

    # --- Nav2 (planner + controller + behaviors + BT, no amcl/map_server) ---
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'autostart': 'true',
            'use_composition': 'False',
        }.items(),
    )

    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', default_rviz],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(rviz),
    )

    # Bring-up order matters for stability. Nav2's lifecycle_manager aborts the
    # whole bringup if a configure/activate service call is starved of CPU (it
    # gives up in milliseconds). RTAB-Map RGBD + stereo_sync are CPU-heavy at
    # startup, so we bring Nav2 up FIRST on an otherwise idle CPU (it activates
    # in ~1 s), then start the SLAM front-end. Nav2's global costmap tolerates a
    # missing /map at activation and picks it up once RTAB-Map starts publishing.
    nav2_delayed = TimerAction(period=2.0, actions=[nav2])
    stereo_sync_delayed = TimerAction(period=12.0, actions=[stereo_sync])
    rtabmap_nodes = TimerAction(
        period=15.0,
        actions=[rtabmap_mapping, rtabmap_localization],
    )

    return LaunchDescription(
        args + [stereo_relay, nav2_delayed, stereo_sync_delayed,
                rtabmap_nodes, rviz_node])
