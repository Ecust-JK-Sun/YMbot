from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    pkg = Path(get_package_share_directory("navi_map"))
    default_map_yaml = str(pkg / "maps" / "lab202flour.yaml")
    costmap_params = str(pkg / "config" / "global_inflation_local_obstacle_ros2.yaml")
    map_yaml = LaunchConfiguration("map")
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    inflation_radius = ParameterValue(LaunchConfiguration("inflation_radius"), value_type=float)

    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=default_map_yaml),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("publish_static_robot_tf", default_value="false"),
        DeclareLaunchArgument("use_nav2_costmap", default_value="true"),
        DeclareLaunchArgument("inflation_radius", default_value="0.3"),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="map_to_robot_static_tf",
            arguments=[
                "--x", "0", "--y", "0", "--z", "0",
                "--roll", "0", "--pitch", "0", "--yaw", "0",
                "--frame-id", "map",
                "--child-frame-id", "robot",
            ],
            condition=IfCondition(LaunchConfiguration("publish_static_robot_tf")),
        ),
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[{"yaml_filename": map_yaml, "use_sim_time": use_sim_time}],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_map",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": True,
                "bond_timeout": 10.0,
                "node_names": ["map_server"],
            }],
        ),
        Node(
            package="navi_map",
            executable="inflated_map_publisher.py",
            name="inflated_map_publisher",
            output="screen",
            condition=UnlessCondition(LaunchConfiguration("use_nav2_costmap")),
            parameters=[{
                "use_sim_time": use_sim_time,
                "map_yaml": map_yaml,
                "map_topic": "/map",
                "inflated_topic": "/global_costmap_node/costmap",
                "inflation_radius": inflation_radius,
                "publish_rate": 1.0,
            }],
        ),
        Node(
            package="nav2_costmap_2d",
            executable="nav2_costmap_2d",
            name="global_costmap_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_nav2_costmap")),
            parameters=[costmap_params, {"use_sim_time": use_sim_time}],
            remappings=[
                ("costmap", "/global_costmap_node/costmap"),
                ("costmap_updates", "/global_costmap_node/costmap_updates"),
            ],
        ),
        Node(
            package="nav2_costmap_2d",
            executable="nav2_costmap_2d",
            name="local_costmap_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_nav2_costmap")),
            parameters=[costmap_params, {"use_sim_time": use_sim_time}],
            remappings=[
                ("costmap", "/local_costmap_node/costmap"),
                ("costmap_updates", "/local_costmap_node/costmap_updates"),
            ],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_costmap",
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_nav2_costmap")),
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": True,
                # Standalone Costmap2DROS does not create a bond; see Nav2 issue #4693.
                "bond_timeout": 0.0,
                "node_names": ["global_costmap_node", "local_costmap_node"],
            }],
        ),
    ])
