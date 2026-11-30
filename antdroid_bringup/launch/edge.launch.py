"""ROS 2 Launch file for the Antdroid Edge Survival Layer on Raspberry Pi 5 (or Mock/Twin)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    edge_share = get_package_share_directory("antdroid_edge")
    loco_share = get_package_share_directory("antdroid_locomotion")
    desc_share = get_package_share_directory("hexapod_description")

    default_cal_yaml = os.path.join(edge_share, "config", "servo_calibration.yaml")
    default_geom_yaml = os.path.join(loco_share, "config", "hexapod_geometry.yaml")
    default_xacro = os.path.join(desc_share, "urdf", "antdroid.urdf.xacro")

    use_mock_hw_arg = DeclareLaunchArgument(
        "use_mock_hardware",
        default_value="false",
        description="Use in-memory loopback I2C mock instead of /dev/i2c-1",
    )
    enable_hw_imu_arg = DeclareLaunchArgument(
        "enable_hardware_imu",
        default_value="true",
        description="Read MPU6050 on /dev/i2c-3 directly",
    )
    enable_rt_arg = DeclareLaunchArgument(
        "enable_rt_scheduling",
        default_value="true",
        description="Attempt SCHED_FIFO real-time scheduling and mlockall",
    )
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Synchronize with simulation /clock",
    )

    robot_description = ParameterValue(
        Command(["xacro ", default_xacro]),
        value_type=str,
    )

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            }
        ],
    )

    edge_node = Node(
        package="antdroid_edge",
        executable="edge_control_node",
        name="antdroid_edge_node",
        output="screen",
        parameters=[
            {
                "use_mock_hardware": LaunchConfiguration("use_mock_hardware"),
                "enable_hardware_imu": LaunchConfiguration("enable_hardware_imu"),
                "enable_rt_scheduling": LaunchConfiguration("enable_rt_scheduling"),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "calibration_yaml_path": default_cal_yaml,
                "geometry_yaml_path": default_geom_yaml,
                "control_rate_hz": 500.0,
                "pwm_update_rate_hz": 50.0,
                "telemetry_rate_hz": 50.0,
            }
        ],
    )

    return LaunchDescription(
        [
            use_mock_hw_arg,
            enable_hw_imu_arg,
            enable_rt_arg,
            use_sim_time_arg,
            rsp_node,
            edge_node,
        ]
    )
