"""双臂插接：启动机器人、头部初始化、双夹爪及 MoveIt/RViz。"""

import os
from pathlib import Path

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
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    real_robot_arg = DeclareLaunchArgument(
        'real_robot',
        default_value='true',
        description='Whether to start the real robot driver',
    )
    real_robot = LaunchConfiguration('real_robot')
    force_sensor_arg = DeclareLaunchArgument('enable_force_sensor', default_value='false')
    force_monitor_arg = DeclareLaunchArgument('force_sensor_monitor', default_value='auto')
    force_config_arg = DeclareLaunchArgument(
        'force_sensor_config', default_value=PathJoinSubstitution([
            FindPackageShare('kl6e_force_sensor'), 'config', 'force_pipeline.yaml']))
    force_sensor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('kl6e_force_sensor'), 'launch', 'force_pipeline.launch.py'])),
        launch_arguments={
            'config_file': LaunchConfiguration('force_sensor_config'),
            'enable_monitor': LaunchConfiguration('force_sensor_monitor'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('enable_force_sensor')),
    )
    demo_timer_arg = DeclareLaunchArgument(
        'demo_start_delay',
        default_value='3.0',
        description='Seconds before starting the MoveIt backend.',
    )
    rviz_timer_arg = DeclareLaunchArgument(
        'rviz_start_delay',
        default_value='2.0',
        description='Extra seconds after the MoveIt backend starts before RViz.',
    )
    # 按要求保留该参数；本 launch 不启动读取 JSON 的节点。
    anydex_grasp_json_path_arg = DeclareLaunchArgument(
        'anydex_grasp_json_path',
        default_value='/home/ymzz/Fusionvision_cup/grasp_results/latest_grasp.json',
        description='Reserved AnyDex grasp JSON path; no JSON publisher is started.',
    )

    # Source, normal install and an isolated overlay can have different depths.
    ws_root = next((str(p) for p in Path(__file__).resolve().parents
                    if (p/'src/basic_control').is_dir() and (p/'utils').is_dir()),
                   os.path.abspath(os.path.join(_THIS_DIR, '..', '..', '..', '..', '..')))
    driver_path = os.path.join(ws_root, 'utils', 'ymbot_d_sharedmemory_driver')
    driver_executable_candidates = (
        os.path.join(driver_path, 'build_local', 'ymbot_d_eumotor_interface'),
        os.path.join(driver_path, 'build', 'ymbot_d_eumotor_interface'),
    )
    executable_path = next(
        (path for path in driver_executable_candidates if os.path.exists(path)),
        driver_executable_candidates[-1],
    )
    driver_excutable = ExecuteProcess(
        cmd=[executable_path],
        output='screen',
        additional_env={
            'LD_LIBRARY_PATH': [
                os.path.join(driver_path, 'lib'),
                ':',
                EnvironmentVariable('LD_LIBRARY_PATH', default_value=''),
            ],
        },
        condition=IfCondition(real_robot),
    )

    # MoveIt 后端启动后，再延时启动 RViz。
    moveit_config_path = os.path.join(
        ws_root, 'install', 'ymbot_d_moveit_config',
        'share', 'ymbot_d_moveit_config', 'launch',
    )
    backend = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_config_path, 'demo_moveit_backend.launch.py'),
        ),
    )
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_config_path, 'moveit_rviz.launch.py'),
        ),
    )

    def _staged_launch(context, *args, **kwargs):
        demo_delay = float(context.perform_substitution(LaunchConfiguration('demo_start_delay')))
        rviz_delay = float(context.perform_substitution(LaunchConfiguration('rviz_start_delay')))
        return [
            TimerAction(
                period=demo_delay,
                actions=[GroupAction([
                    backend,
                    TimerAction(period=rviz_delay, actions=[rviz]),
                ])],
            ),
        ]

    staged = OpaqueFunction(function=_staged_launch)

    # 延迟 5 秒初始化头部位置。
    neck_initialization = TimerAction(
        period=5.0,
        actions=[ExecuteProcess(
            cmd=[
                'ros2', 'run', 'remote_operate_pkg', 'neck_control',
                '--ros-args', '-p', 'target_positions:=[0.0, -0.959931]',
            ],
            output='screen',
            name='neck_initialization',
        )],
    )

    gripper_controller = Node(
        package='zhixing_gripper',
        executable='gripper',
        name='zhixing_gripper_controller',
        output='screen',
        parameters=[{
            'side': 'both',
            'left_port': '/dev/ttyUSB0',
            'right_port': '/dev/ttyUSB1',
            'left_model': 'ctag2f90d',
            'right_model': 'ctag2f120',
            'left_close_position': 9000,
            'right_close_position': 12000,
            'left_speed': 10,
            'right_speed': 70,
            'left_force': 50,
            'right_force': 50,
            # 左侧加减速度沿用驱动默认值 50。
            'right_acceleration': 2500,
            'right_deceleration': 2500,
        }],
        condition=IfCondition(real_robot),
    )

    return LaunchDescription([
        real_robot_arg,
        force_sensor_arg,
        force_monitor_arg,
        force_config_arg,
        demo_timer_arg,
        rviz_timer_arg,
        # anydex_grasp_json_path_arg,

        # 机器人驱动
        driver_excutable,
        #neck_initialization,

        # 知行双夹爪
        gripper_controller,

        # MoveIt + RViz
        staged,
        force_sensor,
    ])
