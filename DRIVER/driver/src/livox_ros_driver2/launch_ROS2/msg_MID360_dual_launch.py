#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # 获取 livox_ros_driver2 包的 share 目录
    package_share_dir = get_package_share_directory("livox_ros_driver2")
    config_dir = os.path.join(package_share_dir, "config")

    # 两个雷达分别使用的 JSON 配置文件
    lidar1_config = os.path.join(
        config_dir,
        "MID360_config_1_dual.json"
    )

    lidar2_config = os.path.join(
        config_dir,
        "MID360_config_2_dual.json"
    )

    # Launch 参数
    xfer_format = LaunchConfiguration("xfer_format")
    multi_topic = LaunchConfiguration("multi_topic")
    data_src = LaunchConfiguration("data_src")
    publish_freq = LaunchConfiguration("publish_freq")
    output_type = LaunchConfiguration("output_type")

    # 雷达1驱动节点
    livox1_node = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        namespace="livox1",
        name="livox_lidar_publisher1",
        output="screen",
        emulate_tty=True,
        parameters=[
            {
                "xfer_format": ParameterValue(
                    xfer_format,
                    value_type=int
                ),
                "multi_topic": ParameterValue(
                    multi_topic,
                    value_type=int
                ),
                "data_src": ParameterValue(
                    data_src,
                    value_type=int
                ),
                "publish_freq": ParameterValue(
                    publish_freq,
                    value_type=float
                ),
                "output_data_type": ParameterValue(
                    output_type,
                    value_type=int
                ),
                "user_config_path": lidar1_config,
                "frame_id": "livox1_frame",
                "enable_lidar_bag": True,
                "enable_imu_bag": True,
            }
        ],
    )

    # 雷达2驱动节点
    livox2_node = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        namespace="livox2",
        name="livox_lidar_publisher2",
        output="screen",
        emulate_tty=True,
        parameters=[
            {
                "xfer_format": ParameterValue(
                    xfer_format,
                    value_type=int
                ),
                "multi_topic": ParameterValue(
                    multi_topic,
                    value_type=int
                ),
                "data_src": ParameterValue(
                    data_src,
                    value_type=int
                ),
                "publish_freq": ParameterValue(
                    publish_freq,
                    value_type=float
                ),
                "output_data_type": ParameterValue(
                    output_type,
                    value_type=int
                ),
                "user_config_path": lidar2_config,
                "frame_id": "livox2_frame",
                "enable_lidar_bag": True,
                "enable_imu_bag": True,
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "xfer_format",
                default_value="1",
                description=(
                    "0: PointCloud2, "
                    "1: livox_ros_driver2/CustomMsg"
                ),
            ),
            DeclareLaunchArgument(
                "multi_topic",
                default_value="1",
                description="Whether each LiDAR publishes a separate topic",
            ),
            DeclareLaunchArgument(
                "data_src",
                default_value="0",
                description="Data source type",
            ),
            DeclareLaunchArgument(
                "publish_freq",
                default_value="10.0",
                description="Point cloud publishing frequency",
            ),
            DeclareLaunchArgument(
                "output_type",
                default_value="0",
                description="Output data type",
            ),
            livox1_node,
            livox2_node,
        ]
    )
