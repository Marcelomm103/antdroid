"""ROS 2 Launch file for running the Antdroid Edge Controller in Digital Twin / Sim Mode."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory("antdroid_bringup")
    edge_launch = os.path.join(bringup_share, "launch", "edge.launch.py")

    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(edge_launch),
                launch_arguments={
                    "use_mock_hardware": "true",
                    "enable_hardware_imu": "false",
                    "enable_rt_scheduling": "false",
                    "use_sim_time": "false",
                }.items(),
            )
        ]
    )
