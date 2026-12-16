from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    front_pkg = Path(get_package_share_directory("front2end_search"))
    navi_pkg = Path(get_package_share_directory("navi_map"))
    controller_pkg = Path(get_package_share_directory("controller"))

    return LaunchDescription([
        DeclareLaunchArgument("start_costmap", default_value="true"),
        DeclareLaunchArgument("controller", default_value="true"),
        DeclareLaunchArgument("map", default_value=str(navi_pkg / "maps" / "lab202flour.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("publish_static_robot_tf", default_value="false"),
        DeclareLaunchArgument("use_nav2_costmap", default_value="true"),
        DeclareLaunchArgument("inflation_radius", default_value="0.4"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(navi_pkg / "launch" / "global_inflation_local_obstacle.launch.py")),
            condition=IfCondition(LaunchConfiguration("start_costmap")),
            launch_arguments={
                "map": LaunchConfiguration("map"),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "publish_static_robot_tf": LaunchConfiguration("publish_static_robot_tf"),
                "use_nav2_costmap": LaunchConfiguration("use_nav2_costmap"),
                "inflation_radius": LaunchConfiguration("inflation_radius"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(controller_pkg / "launch" / "purepursuit.launch.py")),
            condition=IfCondition(LaunchConfiguration("controller")),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz_search",
            arguments=["-d", str(navi_pkg / "rviz" / "navi_2d.rviz")],
            parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        ),
        Node(
            package="front2end_search",
            executable="planning_server",
            name="planning_server",
            output="screen",
            parameters=[str(front_pkg / "config" / "navigation.yaml")],
        ),
    ])
