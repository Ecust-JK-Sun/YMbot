import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_super_lio = get_package_share_directory("super_lio")
    config_yaml = os.path.join(pkg_super_lio, "config", "hesai_XT16.yaml")
    rviz_config = os.path.join(pkg_super_lio, "rviz", "lio.rviz")
    rviz_flag = LaunchConfiguration("rviz")

    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            Node(
                package="super_lio",
                executable="static_tf_from_params.py",
                name="static_tf_from_params",
                output="screen",
                parameters=[config_yaml],
            ),
            Node(
                package="super_lio",
                executable="super_lio_node",
                name="super_lio_node",
                output="screen",
                parameters=[config_yaml],
                arguments=["--ros-args", "--log-level", "info"],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="super_lio",
                arguments=["-d", rviz_config, "--ros-args", "--log-level", "warn"],
                condition=IfCondition(rviz_flag),
            ),
        ]
    )
