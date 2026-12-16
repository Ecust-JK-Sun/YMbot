from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    pkg = Path(get_package_share_directory("navi_map"))
    return LaunchDescription([
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[{"yaml_filename": str(pkg / "maps" / "lab10flour.yaml")}],
            remappings=[("/map", "/merged_map")],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_mission_map",
            output="screen",
            parameters=[{"autostart": True, "node_names": ["map_server"]}],
        ),
        Node(
            package="navi_map",
            executable="map_maintain_node",
            name="map_maintain_node",
            output="screen",
            parameters=[str(pkg / "config" / "missionmarker_map.yaml")],
        ),
        Node(
            package="navi_map",
            executable="navi_map_missionmaker",
            name="navi_map_missionmaker",
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz",
            arguments=["-d", str(pkg / "rviz" / "missionmarker.rviz")],
        ),
    ])
