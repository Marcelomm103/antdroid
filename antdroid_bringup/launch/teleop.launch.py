"""ROS 2 Launch file for Antdroid Teleoperation (PS4 DualShock 4 + MotionIntent Shim @ 20 Hz)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory("antdroid_bringup")
    ds4_config = os.path.join(bringup_share, "config", "ds4_teleop.yaml")

    use_joystick_arg = DeclareLaunchArgument(
        "use_joystick",
        default_value="false",
        description="Launch joy_node and teleop_twist_joy for PS4 DualShock 4",
    )

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        condition=IfCondition(LaunchConfiguration("use_joystick")),
    )

    teleop_twist_node = Node(
        package="teleop_twist_joy",
        executable="teleop_node",
        name="teleop_twist_joy_node",
        parameters=[ds4_config],
        condition=IfCondition(LaunchConfiguration("use_joystick")),
    )

    shim_node = Node(
        package="antdroid_bringup",
        executable="teleop_intent_shim_node",
        name="teleop_intent_shim",
        output="screen",
        parameters=[ds4_config],
    )

    return LaunchDescription(
        [
            use_joystick_arg,
            joy_node,
            teleop_twist_node,
            shim_node,
        ]
    )
