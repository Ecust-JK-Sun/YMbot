"""Run only the Cartesian force guard, using an existing robot/sensor stack."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory("basic_control"), "cfg",
                          "x_axis_admittance_preview.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=config),
        DeclareLaunchArgument("enable_motion", default_value="false"),
        Node(
            package="basic_control", executable="x_axis_admittance",
            name="x_axis_admittance", output="screen",
            parameters=[LaunchConfiguration("params_file"), {
                "enable_motion": ParameterValue(LaunchConfiguration("enable_motion"), value_type=bool),
            }],
        ),
    ])
