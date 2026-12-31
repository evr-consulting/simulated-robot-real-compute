"""Launches the safety gate with its configuration.

    ros2 launch evr_safety safety_gate.launch.py

Then the teleop MUST publish to the gate, not to the robot:
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_raw

Release (at startup and after each fault), with a zero command:
    ros2 service call /safety/acknowledge std_srvs/srv/Trigger
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("evr_safety"), "config", "safety_gate.yaml"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value=default_config),
            Node(
                package="evr_safety",
                executable="safety_gate",
                name="safety_gate",
                output="screen",
                parameters=[LaunchConfiguration("config")],
            ),
        ]
    )
