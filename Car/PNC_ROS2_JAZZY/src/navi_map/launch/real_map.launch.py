from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = Path(get_package_share_directory("navi_map"))

    return LaunchDescription([
        Node(
            package="octomap_server",
            executable="octomap_server_node",
            name="octomap_server",
            output="screen",
            parameters=[{
                "resolution": 0.01,
                "frame_id": "map",
                "base_frame_id": "imu",
                "pointcloud_min_z": -3.6,
                "pointcloud_max_z": 6.0,
                # Crop occupied voxels relative to the ground at z=0.
                "occupancy_min_z": -3.6,
                "occupancy_max_z": 6.0,
            }],
            remappings=[("cloud_in", "/lio/cloud_imu")],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz_map",
            arguments=["-d", str(pkg_share / "rviz" / "map_maintain.rviz")],
            output="screen",
        ),
    ])
