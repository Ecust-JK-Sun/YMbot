"""Default sensor startup: the original SDO publisher, without PDO activation."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('master', default_value='0'),
        DeclareLaunchArgument('position', default_value='0'),
        DeclareLaunchArgument('rate_hz', default_value='20.0',
                              description='SDO target rate; actual rate is limited by read time'),
        DeclareLaunchArgument('lowpass_enabled', default_value='true'),
        DeclareLaunchArgument('lowpass_cutoff_hz', default_value='1.0'),
        DeclareLaunchArgument('lowpass_reset_gap_sec', default_value='0.5'),
    ]
    publisher = Node(
        package='kl6e_force_sensor', executable='kl6e_force_publisher', output='screen',
        parameters=[{
            'master': ParameterValue(LaunchConfiguration('master'), value_type=int),
            'position': ParameterValue(LaunchConfiguration('position'), value_type=int),
            'rate_hz': ParameterValue(LaunchConfiguration('rate_hz'), value_type=float),
            'wrench_topic': '/kl6e/wrench',
            'raw_topic': '/kl6e/wrench_raw',
            'frame_id': 'sensor_frame',
            'lowpass_enabled': ParameterValue(LaunchConfiguration('lowpass_enabled'), value_type=bool),
            'lowpass_cutoff_hz': ParameterValue(LaunchConfiguration('lowpass_cutoff_hz'), value_type=float),
            'lowpass_reset_gap_sec': ParameterValue(LaunchConfiguration('lowpass_reset_gap_sec'), value_type=float),
        }],
    )
    return LaunchDescription([*arguments, publisher])
