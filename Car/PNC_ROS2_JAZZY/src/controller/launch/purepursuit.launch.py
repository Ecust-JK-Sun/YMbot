from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    pkg = Path(get_package_share_directory("controller"))
    return LaunchDescription([
        Node(
            package="controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[
                str(pkg / "config" / "purepursuit.yaml"),
                str(pkg / "config" / "controller_server.yaml"),
            ],
        )
    ])
