from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    pkg = Path(get_package_share_directory("navi_map"))
    return LaunchDescription([
        Node(
            package="navi_map",
            executable="ransac_ground_node",
            name="ransac_ground_node",
            output="screen",
            parameters=[str(pkg / "config" / "sim.yaml")],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz_ground",
            arguments=["-d", str(pkg / "rviz" / "ground.rviz")],
        ),
    ])
