#!/usr/bin/env python3
"""Launch Ignition Gazebo + RViz2 with full sensor bridging."""

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description() -> LaunchDescription:
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    scripts = os.path.join(pkg_dir, 'scripts')

    return LaunchDescription([
        ExecuteProcess(
            cmd=[os.path.join(scripts, 'start_all.sh')],
            output='screen',
        ),
    ])
