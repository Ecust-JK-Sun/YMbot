import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

_LAUNCH_DIR = Path(__file__).resolve().parent
if _LAUNCH_DIR.as_posix() not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR.as_posix())
from ymbot_moveit_srdf import ymbot_srdf_path  # noqa: E402


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("ymbot_d", package_name="ymbot_d_moveit_config")
        .robot_description(mappings={
            TextSubstitution(text="ymbot_urdf_file"): LaunchConfiguration(
                "ymbot_urdf_file", default="ymbot_d.urdf"
            ),
        })
        .robot_description_semantic(ymbot_srdf_path())
        .to_moveit_configs()
    )
    # This entry is used by two_arm_chajie -> demo_moveit_backend. Keep its
    # default explicit instead of inheriting MoveIt's 15 Hz limit.
    return LaunchDescription([
        DeclareLaunchArgument("publish_frequency", default_value="50.0",
                              description="Maximum dynamic TF publication rate in Hz"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             respawn=True, output="screen",
             parameters=[moveit_config.robot_description,
                         {"publish_frequency": LaunchConfiguration("publish_frequency")}]),
    ])
