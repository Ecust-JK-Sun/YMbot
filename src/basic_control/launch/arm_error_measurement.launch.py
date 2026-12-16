"""Bring up the real dual-arm control stack and the robot TF tree.

This launch file intentionally excludes cameras, perception, tag transforms,
and grasp-pose publishers.  It provides the robot-side infrastructure for an
arm error measurement experiment; the measurement/ground-truth device is
expected to be started separately.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration


def _find_workspace_root():
    """Find the workspace in both source and isolated-install layouts."""
    search_starts = (Path(__file__).resolve().parent, Path.cwd().resolve())
    for start in search_starts:
        for candidate in (start, *start.parents):
            driver_dir = candidate / "utils" / "ymbot_d_sharedmemory_driver"
            if driver_dir.is_dir():
                return candidate

    # Keep launch generation usable when only the ROS packages are installed.
    # In that case callers can override driver_executable/driver_library_path.
    return Path.cwd().resolve()


def generate_launch_description():
    workspace_root = _find_workspace_root()
    driver_dir = workspace_root / "utils" / "ymbot_d_sharedmemory_driver"
    driver_candidates = (
        driver_dir / "build_local" / "ymbot_d_eumotor_interface",
        driver_dir / "build" / "ymbot_d_eumotor_interface",
    )
    default_driver_executable = next(
        (path for path in driver_candidates if path.is_file()),
        driver_candidates[-1],
    )

    real_robot_arg = DeclareLaunchArgument(
        "real_robot",
        default_value="true",
        description=(
            "Start the bundled low-level real-robot driver. Set false only "
            "when "
            "the driver/shared-memory service is already running externally."
        ),
    )
    driver_executable_arg = DeclareLaunchArgument(
        "driver_executable",
        default_value=str(default_driver_executable),
        description="Path to ymbot_d_eumotor_interface.",
    )
    driver_library_path_arg = DeclareLaunchArgument(
        "driver_library_path",
        default_value=str(driver_dir / "lib"),
        description=(
            "Directory containing the low-level driver's shared libraries."
        ),
    )
    moveit_start_delay_arg = DeclareLaunchArgument(
        "moveit_start_delay",
        default_value="3.0",
        description=(
            "Seconds to wait for the real driver before starting MoveIt."
        ),
    )
    rviz_start_delay_arg = DeclareLaunchArgument(
        "rviz_start_delay",
        default_value="2.0",
        description=(
            "Seconds to wait after the MoveIt backend before starting RViz."
        ),
    )
    start_rviz_arg = DeclareLaunchArgument(
        "start_rviz",
        default_value="true",
        description="Whether to start RViz for TF and robot-state inspection.",
    )

    driver_process = ExecuteProcess(
        cmd=[LaunchConfiguration("driver_executable")],
        name="ymbot_d_eumotor_interface",
        output="screen",
        additional_env={
            "LD_LIBRARY_PATH": [
                LaunchConfiguration("driver_library_path"),
                ":",
                EnvironmentVariable("LD_LIBRARY_PATH", default_value=""),
            ],
        },
        condition=IfCondition(LaunchConfiguration("real_robot")),
    )

    moveit_launch_dir = Path(
        get_package_share_directory("ymbot_d_moveit_config")
    ) / "launch"
    backend = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(moveit_launch_dir / "demo_moveit_backend.launch.py")
        )
    )
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(moveit_launch_dir / "moveit_rviz.launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("start_rviz")),
    )

    def _start_moveit_stack(context, *args, **kwargs):
        moveit_delay = float(
            context.perform_substitution(
                LaunchConfiguration("moveit_start_delay")
            )
        )
        rviz_delay = float(
            context.perform_substitution(
                LaunchConfiguration("rviz_start_delay")
            )
        )
        return [
            TimerAction(
                period=moveit_delay,
                actions=[
                    GroupAction(
                        actions=[
                            backend,
                            TimerAction(period=rviz_delay, actions=[rviz]),
                        ]
                    )
                ],
            )
        ]

    return LaunchDescription(
        [
            real_robot_arg,
            driver_executable_arg,
            driver_library_path_arg,
            moveit_start_delay_arg,
            rviz_start_delay_arg,
            start_rviz_arg,
            driver_process,
            OpaqueFunction(function=_start_moveit_stack),
        ]
    )
