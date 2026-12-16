from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    ExecuteProcess,
    DeclareLaunchArgument,
    TimerAction,
    RegisterEventHandler,
    OpaqueFunction,
    LogInfo,
)
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch.event_handlers import OnProcessStart
from launch.conditions import IfCondition

EFFECTORS = {'hand', 'gripper'}


def _normalize_effector(value: str) -> str:
    if value is None:
        return 'auto'
    value = str(value).strip().lower()
    return value if value else 'auto'


def _validate_effector_arg(arg_name: str, value: str):
    valid_values = EFFECTORS | {'auto'}
    if value not in valid_values:
        raise RuntimeError(
            f"Invalid value for '{arg_name}': '{value}'. "
            f"Valid values are: {sorted(valid_values)}"
        )


def _resolve_end_effector_plan(end_effector: str, left_effector: str, right_effector: str):
    """A global selection overrides the two side selections."""
    end = _normalize_effector(end_effector)
    left = _normalize_effector(left_effector)
    right = _normalize_effector(right_effector)
    _validate_effector_arg('end_effector', end)
    _validate_effector_arg('left_effector', left)
    _validate_effector_arg('right_effector', right)

    if end != 'auto':
        left = right = end
    if left == right:
        return [] if left == 'auto' else [(left, 'both')]

    # The current Inspire driver always opens both ports, even with a side parameter.
    if 'hand' in (left, right):
        raise RuntimeError(
            'inspire_hand requires both serial ports. Use end_effector:=hand '
            'for both hands or select gripper on one or both sides.'
        )
    return [('gripper', 'left' if left == 'gripper' else 'right')]


def _make_effector_process(effector_type: str, side: str):
    if effector_type == 'gripper':
        return [
            Node(
                package='zhixing_gripper',
                executable='gripper',
                name='zhixing_gripper_controller',
                output='screen',
                parameters=[{
                    'side': side,

                    'left_port': '/dev/ttyUSB0',
                    'right_port': '/dev/ttyUSB1',
                    'left_model': 'ctag2f90d',
                    'right_model': 'ctag2f120',

                    'left_open_position': 0,
                    'right_open_position': 0,
                    'left_close_position': 9000,
                    'right_close_position': 12000,

                    'left_speed': 10,
                    'right_speed': 70,
                    'left_force': 50,
                    'right_force': 50,

                    'left_acceleration': 50,
                    'left_deceleration': 50,
                    'right_acceleration': 1000,
                    'right_deceleration': 1000,
                }],
                condition=IfCondition(LaunchConfiguration('real_robot')),
            )
        ]

    return [
        Node(package='inspire_hand', executable='inspire_hand_sub', output='screen'),
        Node(package='inspire_hand', executable='hand_grasp_state_pub', output='screen'),
    ]


def _build_end_effector_actions(context):
    plan = _resolve_end_effector_plan(
        LaunchConfiguration('end_effector').perform(context),
        LaunchConfiguration('left_effector').perform(context),
        LaunchConfiguration('right_effector').perform(context),
    )
    actions = [LogInfo(msg=f'[run.launch.py] resolved_plan={plan}')]
    for effector_type, side in plan:
        actions.extend(_make_effector_process(effector_type, side))
    return actions


def generate_launch_description():
    real_robot_arg = DeclareLaunchArgument(
        name='real_robot',
        default_value='true',
        description='Control real robot (true/false)'
    )

    enable_chassis_driver_arg = DeclareLaunchArgument(
        name='enable_chassis_driver',
        default_value='false',
        description='Start the chassis driver (true/false)'
    )

    enable_vr_receiver_arg = DeclareLaunchArgument(
        name='enable_vr_receiver',
        default_value='true',
        description='Start VR receiver (true/false); set false to disable VR control'
    )

    force_sensor_arg = DeclareLaunchArgument(
        'enable_force_sensor', default_value='false', choices=['true', 'false'],
        description='Start the KL6E force pipeline'
    )
    force_monitor_arg = DeclareLaunchArgument(
        'force_sensor_monitor', default_value='auto', choices=['auto', 'true', 'false'],
        description='Use the YAML monitor setting (auto) or override it'
    )
    # Resolve the sensor package only when the pipeline is requested.
    force_config_arg = DeclareLaunchArgument(
        'force_sensor_config',
        default_value=IfElseSubstitution(
            LaunchConfiguration('enable_force_sensor'),
            PathJoinSubstitution([FindPackageShare('kl6e_force_sensor'),
                                  'config', 'force_pipeline.yaml']),
        ),
        description='KL6E configuration file (defaults to the packaged force_pipeline.yaml)'
    )
    force_sensor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('kl6e_force_sensor'), 'launch', 'force_pipeline.launch.py'])),
        launch_arguments={
            'config_file': LaunchConfiguration('force_sensor_config'),
            'enable_monitor': LaunchConfiguration('force_sensor_monitor'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('enable_force_sensor')),
    )

    enable_hand_control_arg = DeclareLaunchArgument(
        name='enable_hand_control',
        default_value='true',
        description='Enable selected hands or grippers (true/false)'
    )

    init_delay_arg = DeclareLaunchArgument(
        name='init_delay',
        default_value='5.0',
        description='Delay before initialization in seconds'
    )

    # auto-不显式指定
    end_effector_arg = DeclareLaunchArgument(
        name='end_effector',
        default_value='auto',
        description='End effector type: auto | hand | gripper'
    )

    left_effector_arg = DeclareLaunchArgument(
        name='left_effector',
        default_value='auto',
        description='Left effector: auto | gripper | hand (hand requires both sides)'
    )

    right_effector_arg = DeclareLaunchArgument(
        name='right_effector',
        default_value='auto',
        description='Right effector: auto | gripper | hand (hand requires both sides)'
    )

    enable_data_collection_arg = DeclareLaunchArgument(
        name='enable_data_collection',
        default_value='false',
        description='Start LeRobot data collector node (true/false)'
    )

    enable_policy_inference_arg = DeclareLaunchArgument(
        name='enable_policy_inference',
        default_value='true',
        description='Start LeRobot policy inference node (true/false)'
    )

    dataset_root_arg = DeclareLaunchArgument(
        name='dataset_root',
        default_value='/home/zhou/vla/lerobot-mujoco-tutorial/real_vr_data',
        description='LeRobot dataset root directory'
    )

    dataset_repo_id_arg = DeclareLaunchArgument(
        name='dataset_repo_id',
        default_value='ymbot_real_vr',
        description='LeRobot dataset repo_id'
    )

    dataset_task_arg = DeclareLaunchArgument(
        name='dataset_task',
        default_value='VR teleoperation',
        description='Task text saved with each recorded frame'
    )

    dataset_image_topic_arg = DeclareLaunchArgument(
        name='dataset_image_topic',
        default_value='/top/top/color/image_raw',
        description='Main observation image topic'
    )

    dataset_wrist_left_image_topic_arg = DeclareLaunchArgument(
        name='dataset_wrist_left_image_topic',
        default_value='/left/left/color/image_rect_raw',
        description='Left wrist observation image topic'
    )

    dataset_wrist_right_image_topic_arg = DeclareLaunchArgument(
        name='dataset_wrist_right_image_topic',
        default_value='/right/right/color/image_rect_raw',
        description='Right wrist observation image topic'
    )

    policy_type_arg = DeclareLaunchArgument(
        name='policy_type',
        default_value='smolvla',
        description='Policy type: smolvla | act'
    )

    policy_dataset_root_arg = DeclareLaunchArgument(
        name='policy_dataset_root',
        default_value='/home/zhou/vla/lerobot-mujoco-tutorial/omy_pnp_language',
        description='Dataset root used for policy metadata/stats'
    )

    policy_dataset_repo_id_arg = DeclareLaunchArgument(
        name='policy_dataset_repo_id',
        default_value='omy_pnp_language',
        description='Dataset repo_id used for policy metadata/stats'
    )

    policy_path_arg = DeclareLaunchArgument(
        name='policy_path',
        default_value='/home/zhou/vla/lerobot-mujoco-tutorial/ckpt/smolvla_omy/checkpoints/last/pretrained_model',
        description='Policy checkpoint path'
    )

    policy_task_arg = DeclareLaunchArgument(
        name='policy_task',
        default_value='Put mug cup on the plate',
        description='Task text passed to the policy'
    )

    policy_device_arg = DeclareLaunchArgument(
        name='policy_device',
        default_value='cuda',
        description='Policy device: cuda | cpu'
    )

    head_camera_launch = ExecuteProcess(
        cmd=[
            'ros2', 'launch', 'start_robot',
            'gemini2L_recorder_launch.py',
            'publish_tf:=false'
        ],
        output='log',
        name='head_camera_launch'
    )

    set_head_camera_params = ExecuteProcess(
        cmd=[
            'bash', '-c',
            'set -e; '
            'echo "[head_cam] waiting for /top/top/set_color_exposure ..."; '
            'until ros2 service type /top/top/set_color_exposure >/dev/null 2>&1; do sleep 0.2; done; '
            'ros2 service call /top/top/set_color_auto_exposure std_srvs/srv/SetBool "{data: false}"; '
            'ros2 service call /top/top/set_color_exposure orbbec_camera_msgs/srv/SetInt32 "{data: 5000}"; '
            'ros2 service call /top/top/set_color_gain orbbec_camera_msgs/srv/SetInt32 "{data: 1}"; '
            'ros2 service call /top/top/get_color_exposure orbbec_camera_msgs/srv/GetInt32 "{}"; '
            'ros2 service call /top/top/get_color_gain orbbec_camera_msgs/srv/GetInt32 "{}"; '
        ],
        output='screen',
        name='set_head_camera_params'
    )

    head_cam_handler = RegisterEventHandler(
        OnProcessStart(
            target_action=head_camera_launch,
            on_start=[
                TimerAction(
                    period=9.0,
                    actions=[set_head_camera_params]
                )
            ]
        )
    )

    return LaunchDescription([

        # 参数声明
        real_robot_arg,
        enable_chassis_driver_arg,
        enable_vr_receiver_arg,
        force_sensor_arg,
        force_monitor_arg,
        force_config_arg,
        enable_hand_control_arg,
        init_delay_arg,
        end_effector_arg,
        left_effector_arg,
        right_effector_arg,
        enable_data_collection_arg,
        enable_policy_inference_arg,
        dataset_root_arg,
        dataset_repo_id_arg,
        dataset_task_arg,
        dataset_image_topic_arg,
        dataset_wrist_left_image_topic_arg,
        dataset_wrist_right_image_topic_arg,
        policy_type_arg,
        policy_dataset_root_arg,
        policy_dataset_repo_id_arg,
        policy_path_arg,
        policy_task_arg,
        policy_device_arg,

        # Resolve serial port conflicts before starting any hardware.
        OpaqueFunction(function=_build_end_effector_actions,
                       condition=IfCondition(LaunchConfiguration('enable_hand_control'))),

        # 启动硬件及控制器
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('ymbot_d_control'),
                    'launch/activate_multiple_groups.launch.py'
                ])
            ]),
            launch_arguments={
                'real_robot': LaunchConfiguration('real_robot')
                # 使用动态参数
            }.items()
        ),

        # 初始化关节位置
        TimerAction(
            period=LaunchConfiguration('init_delay'),
            actions=[
                ExecuteProcess(
                    cmd=[
                        'ros2',
                        'run',
                        'remote_operate_pkg',
                        'joint_control',
                        '--ros-args',
                        '-p',
                        'target_positions:=[0.3330656, 0.5756263, -0.2275085, -1.0084006, 0.0725765, 0.8318011, -0.3763047, '
                        '-0.3330656, -0.5756263, 0.2275085, 1.0084006, -0.0725765, 0.8318011, 0.3763047, 0.0, -1.04719755]'
                    ],
                    output='screen',
                    name='joint_initialization'
                )
            ]
        ),

        force_sensor,

        # 启动底盘驱动节点
        ExecuteProcess(
            cmd=['ros2', 'run', 'chassis_driver_node', 'chassis_driver_node'],
            output='screen',
            name='chassis_driver_node',
            condition=IfCondition(LaunchConfiguration('enable_chassis_driver'))
        ),

        # 启动VR指令发送节点
        ExecuteProcess(
            cmd=['ros2', 'run', 'vr_receiver_tcp', 'vr_receiver_tcp'],
            output='screen',
            name='vr_receiver_node',
            condition=IfCondition(LaunchConfiguration('enable_vr_receiver'))
        ),

        # LeRobot/SmolVLA 数据采集节点；由 VR 手柄发布 /record_command 控制开始/结束
        Node(
            package='start_robot',
            executable='real_lerobot_collector',
            name='real_lerobot_collector',
            output='screen',
            parameters=[
                {
                    'root': LaunchConfiguration('dataset_root'),
                    'repo_id': LaunchConfiguration('dataset_repo_id'),
                    'task': LaunchConfiguration('dataset_task'),
                    'image_topic': LaunchConfiguration('dataset_image_topic'),
                    'wrist_left_image_topic': LaunchConfiguration('dataset_wrist_left_image_topic'),
                    'wrist_right_image_topic': LaunchConfiguration('dataset_wrist_right_image_topic'),
                }
            ],
            condition=IfCondition(LaunchConfiguration('enable_data_collection')),
        ),

        # LeRobot/SmolVLA/ACT 推理节点；由 VR 手柄发布 /policy_command 控制开始/结束
        Node(
            package='start_robot',
            executable='real_policy_inference',
            name='real_policy_inference',
            output='screen',
            parameters=[
                {
                    'policy_type': LaunchConfiguration('policy_type'),
                    'dataset_root': LaunchConfiguration('policy_dataset_root'),
                    'dataset_repo_id': LaunchConfiguration('policy_dataset_repo_id'),
                    'policy_path': LaunchConfiguration('policy_path'),
                    'task': LaunchConfiguration('policy_task'),
                    'device': LaunchConfiguration('policy_device'),
                    'image_topic': LaunchConfiguration('dataset_image_topic'),
                    'wrist_left_image_topic': LaunchConfiguration('dataset_wrist_left_image_topic'),
                    'wrist_right_image_topic': LaunchConfiguration('dataset_wrist_right_image_topic'),
                    'command_topic': '/policy_command',
                }
            ],
            condition=IfCondition(LaunchConfiguration('enable_policy_inference')),
        ),

        # ik解 & 碰撞检测
        ExecuteProcess(
            cmd=['ros2', 'run', 'ik_solver_pkg', 'ik_servo_node_coll'],
            output='log'
        ),

        # 启动腕部相机节点
        ExecuteProcess(
            cmd=[
                'ros2', 'launch', 'start_robot', 'rs_multi_camera_launch.py'
            ],
            output='log'
        ),

        # 启动头部相机节点
        head_camera_launch,

        # 设置头部相机曝光/增益
        head_cam_handler

    ])
