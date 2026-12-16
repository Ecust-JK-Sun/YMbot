"""One ordinary-user entry point; safe to include from another robot launch."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('kl6e_force_sensor'), 'config', 'force_pipeline.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=config),
        DeclareLaunchArgument('enable_monitor', default_value='auto',
                              description='auto uses YAML; true/false overrides the GUI setting'),
        Node(package='kl6e_force_sensor', executable='force_pipeline', output='screen',
             name='ft_force_pipeline',
             parameters=[{
                 'config_file': ParameterValue(LaunchConfiguration('config_file'), value_type=str),
                 'enable_monitor': ParameterValue(LaunchConfiguration('enable_monitor'), value_type=str),
             }],
             additional_env={'FASTDDS_BUILTIN_TRANSPORTS': 'UDPv4'},
             sigterm_timeout='20', sigkill_timeout='5'),
    ])
