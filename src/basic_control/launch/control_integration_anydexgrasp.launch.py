import os

import launch
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    RegisterEventHandler,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch.event_handlers import OnProcessStart

from ament_index_python.packages import get_package_share_directory

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    pkg_share = get_package_share_directory('basic_control')
    tag_config = os.path.join(pkg_share, 'cfg', 'tags_36h11_top.yaml')

    real_robot_arg = DeclareLaunchArgument(
        "real_robot",
        default_value="true",
        description="Whether to start the real robot driver",
    )
    real_robot = LaunchConfiguration("real_robot")

    # 底层电机驱动（控制+反馈话题）
    ws_root = os.path.abspath(os.path.join(_THIS_DIR, "..", "..", "..", "..", ".."))
    ymbot_d_sharedmemory_driver_path = os.path.join(ws_root, "utils", "ymbot_d_sharedmemory_driver")
    driver_executable_candidates = (
        os.path.join(ymbot_d_sharedmemory_driver_path, "build_local", "ymbot_d_eumotor_interface"),
        os.path.join(ymbot_d_sharedmemory_driver_path, "build", "ymbot_d_eumotor_interface"),
    )
    executable_path = next(
        (path for path in driver_executable_candidates if os.path.exists(path)),
        driver_executable_candidates[-1],
    )
    driver_lib_path = os.path.join(ymbot_d_sharedmemory_driver_path, "lib")
    driver_excutable = ExecuteProcess(
        cmd=[executable_path],
        output="screen",
        additional_env={
            "LD_LIBRARY_PATH": [
                driver_lib_path,
                ":",
                EnvironmentVariable("LD_LIBRARY_PATH", default_value=""),
            ],
        },
        condition=launch.conditions.IfCondition(real_robot),
    )

    # Moveit + rviz
    moveit_config_path = os.path.join(ws_root, "install", "ymbot_d_moveit_config", "share", "ymbot_d_moveit_config", "launch")
    # /home/oy/ymbot/install/ymbot_d_moveit_config/share/ymbot_d_moveit_config/launch
    demo_timer_arg = DeclareLaunchArgument(
        "demo_start_delay",
        default_value="3.0",
        description="Seconds after launch before starting MoveIt stack (real driver settle time).",
    )
    rviz_timer_arg = DeclareLaunchArgument(
        "rviz_start_delay",
        default_value="2.0",
        description="Extra seconds after MoveIt backend starts before RViz (joint_state_broadcaster runs first).",
    )

    backend = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_config_path, "demo_moveit_backend.launch.py"))
    )
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_config_path, "moveit_rviz.launch.py"))
    )

    def _staged_launch(context, *args, **kwargs):
        demo_delay = float(context.perform_substitution(LaunchConfiguration("demo_start_delay")))
        rviz_delay = float(context.perform_substitution(LaunchConfiguration("rviz_start_delay")))
        return [
            TimerAction(
                period=demo_delay,
                actions=[
                    GroupAction(
                        [
                            backend,
                            TimerAction(period=rviz_delay, actions=[rviz]),
                        ]
                    )
                ],
            )
        ]
    staged = OpaqueFunction(function=_staged_launch)
    
    # 初始化头部相机位置（延迟5s）
    neck_initialization = TimerAction(
        period=5.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2',
                    'run',
                    'remote_operate_pkg',
                    'neck_control',
                    '--ros-args',
                    '-p',
                    'target_positions:=[0.0, -0.959931]'
                ],
                output='screen',
                name='neck_initialization'
            )
        ]
    )

        # 知行双夹爪控制节点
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
            'right_speed': 10,

            'left_force': 50,
            'right_force': 10,

            # 左侧没有在原命令里指定，将使用节点默认值：
            # left_acceleration = 50
            # left_deceleration = 50

            'right_acceleration': 1000,
            'right_deceleration': 1000,
        }],
        # real_robot:=false 时不要访问真实串口
        condition=launch.conditions.IfCondition(real_robot),
    )

    # 夹爪节点创建 /hand_grasp 订阅后，自动发布一次张开指令
    gripper_initialization = ExecuteProcess(
        cmd=[
            'ros2',
            'topic',
            'pub',
            '--once',
            '--wait-matching-subscriptions',
            '1',
            '/hand_grasp',
            'std_msgs/msg/Float32MultiArray',
            '{data: [0.0, 0.0]}',
        ],
        output='screen',
        name='gripper_initialization',
        condition=launch.conditions.IfCondition(real_robot),
    )   


    
    # 左腕相机外参：Left_Arm_Link8 -> left_color_optical_frame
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

    anydex_grasp_json_path_arg = DeclareLaunchArgument(
        'anydex_grasp_json_path',
        default_value=(
            '/home/ymzz/Fusionvision_cup/grasp_results/latest_grasp.json'
        ),
        description='Path to the latest AnyDex grasp JSON file.',
    )

    # 读取 AnyDexGrasp JSON，发布相机系抓取位姿和夹爪闭合宽度。
    anydex_grasp_json_publisher = Node(
        package='basic_control',
        executable='anydex_grasp_json_publisher',
        name='anydex_grasp_json_publisher',
        output='screen',
        parameters=[{
            'json_path': LaunchConfiguration('anydex_grasp_json_path'),
            'pose_topic': '/anydexgrasp/two_finger_pose',
            'width_topic': '/anydexgrasp/gripper_close_width',
            'publish_rate': 10.0,
            'file_check_period': 0.5,
        }],
    )

    # AnyDexGrasp PoseStamped: left_color_optical_frame -> base_link
    anydex_pose_transformer = Node(
        package='basic_control',
        executable='anydex_pose_transformer',
        name='anydex_pose_transformer',
        output='screen',
        parameters=[{
            'input_topic': '/anydexgrasp/two_finger_pose',
            'output_topic': '/anydexgrasp/two_finger_pose_base',
            'target_frame': 'base_link',
            'use_latest_tf': True,
            'publish_tf': True,
            'child_frame_id': 'anydex_two_finger_grasp_pose',

            # 冻结第一次成功转换到 base_link 下的抓取位姿
            'freeze_first_pose': True,

            # 以 10 Hz 重复发布冻结后的位姿，避免超时消失
            'republish_rate': 10.0,
        }],
    )

    # 创建一个零平移、只有姿态偏置的静态 TF
    def make_orientation_offset_tf(
        name,
        parent_frame,
        child_frame,
        qx,
        qy,
        qz,
        qw,
    ):
        return Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=name,
            output='screen',
            arguments=[
                '--x', '0.0',
                '--y', '0.0',
                '--z', '0.0',
                '--qx', qx,
                '--qy', qy,
                '--qz', qz,
                '--qw', qw,
                '--frame-id', parent_frame,
                '--child-frame-id', child_frame,
            ],
        )

    # 在原 AnyDex 抓取坐标系下增加一个姿态旋转后的坐标系
    anydex_rotated_grasp_tf = make_orientation_offset_tf(
        name='anydex_rotated_grasp_tf',
        parent_frame='anydex_two_finger_grasp_pose',
        child_frame='anydex_two_finger_grasp_pose_rotated',
         qx='0.70710678',
         qy='0.0',
         qz='-0.70710678',
         qw='0.0',
    )


    return LaunchDescription(
        [
            real_robot_arg,
            demo_timer_arg,
            rviz_timer_arg,
            anydex_grasp_json_path_arg,

            # 机器人驱动
            driver_excutable,
            neck_initialization,

            # 知行双夹爪
            gripper_controller,
            #gripper_initialization,

            # moveit + rviz
            staged,
            
            left_wrist_camera_tf,
            anydex_grasp_json_publisher,
            anydex_pose_transformer,
            anydex_rotated_grasp_tf,
            
        ]
    )
