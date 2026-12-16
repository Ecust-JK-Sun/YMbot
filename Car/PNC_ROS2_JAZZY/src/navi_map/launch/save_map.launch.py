from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = Path(get_package_share_directory("navi_map"))
    filename = LaunchConfiguration("filename")

    return LaunchDescription([
        DeclareLaunchArgument(
            "filename",
            default_value=str(pkg_share / "maps" / "lab202"),
            description="Output map path without a file extension",
        ),
        Node(
            package="nav2_map_server",
            executable="map_saver_cli",
            name="map_save",
            output="screen",
            arguments=["-t", "/projected_map", "-f", filename],
        ),
    ])
