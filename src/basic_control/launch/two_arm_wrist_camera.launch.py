"""启动双臂驱动、双夹爪、MoveIt/RViz 和双腕相机静态 TF。"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    real_robot_arg = DeclareLaunchArgument(
        'real_robot',
        default_value='true',
        description='Whether to start the real robot driver and grippers.',
    )
    real_robot = LaunchConfiguration('real_robot')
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
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true', description='Whether to open RViz.',
    )

    launch_path = Path(__file__).resolve()
    workspace_root = next(
        (parent for parent in launch_path.parents
         if (parent / 'src/basic_control').is_dir() and (parent / 'utils').is_dir()),
        launch_path.parents[5],
    )
    driver_path = workspace_root / 'utils' / 'ymbot_d_sharedmemory_driver'
    driver_name = 'ymbot_d_eumotor_interface'
    local_driver = driver_path / 'build_local' / driver_name
    driver_executable = local_driver if local_driver.exists() else driver_path / 'build' / driver_name
    robot_driver = ExecuteProcess(
        cmd=[str(driver_executable)],
        output='screen',
        additional_env={
            'LD_LIBRARY_PATH': [
                str(driver_path / 'lib'),
                ':',
                EnvironmentVariable('LD_LIBRARY_PATH', default_value=''),
            ],
        },
        condition=IfCondition(real_robot),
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
            'right_acceleration': 2500,
            'right_deceleration': 2500,
        }],
        condition=IfCondition(real_robot),
    )

    moveit_share = FindPackageShare('ymbot_d_moveit_config')
    backend = IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
        moveit_share, 'launch', 'demo_moveit_backend.launch.py',
    ])))
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            moveit_share, 'launch', 'moveit_rviz.launch.py',
        ])),
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )
    staged_moveit = TimerAction(
        period=LaunchConfiguration('demo_start_delay'),
        actions=[GroupAction([
            backend,
            TimerAction(period=LaunchConfiguration('rviz_start_delay'), actions=[rviz]),
        ])],
    )

    # 与 control_integration_anydexgrasp.launch.py 使用相同的相机外参。
    left_wrist_camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='left_wrist_camera_tf',
        arguments=[
            '--x', '0.05316299386324162',
            '--y', '0.008761918298043351',
            '--z', '-0.0987017099252924',
            '--qx', '-0.6925103305357219',
            '--qy', '0.7211905620348202',
            '--qz', '0.013122006932269422',
            '--qw', '0.01189236171981509',
            '--frame-id', 'Left_Arm_Link8',
            '--child-frame-id', 'left_color_optical_frame',
        ],
    )

    # 临时外参按左右腕安装朝向一致、右腕局部 Z 偏移 -30 mm 估算。
    right_wrist_camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='right_wrist_camera_tf',
        arguments=[
            '--x', '0.06316299386324162',
            '--y', '0.008761918298043351',
            '--z', '-0.1287017099252924',
            '--qx', '-0.6925103305357219',
            '--qy', '0.7211905620348202',
            '--qz', '0.013122006932269422',
            '--qw', '0.01189236171981509',
            '--frame-id', 'Right_Arm_Link8',
            '--child-frame-id', 'right_color_optical_frame',
        ],
    )

    return LaunchDescription([
        real_robot_arg,
        demo_timer_arg,
        rviz_timer_arg,
        use_rviz_arg,
        SetLaunchConfiguration('ymbot_urdf_file', 'ymbot_d.before_ft_sensor.urdf'),
        robot_driver,
        gripper_controller,
        staged_moveit,
        left_wrist_camera_tf,
        right_wrist_camera_tf,
    ])
