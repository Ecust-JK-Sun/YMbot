import os

import launch
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration


_THIS_DIR = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    real_robot_arg = DeclareLaunchArgument(
        "real_robot",
        default_value="true",
        description="是否启动真实机器人底层电机驱动",
    )
    csv_path_arg = DeclareLaunchArgument(
        "csv_path",
        default_value="/home/ymzz/FusionVision/object_coordinates.csv",
        description="FusionVision 实时覆盖写入的 CSV 文件路径",
    )
    confidence_threshold_arg = DeclareLaunchArgument(
        "confidence_threshold",
        default_value="0.70",
        description="FusionVision 检测置信度阈值",
    )
    max_file_age_arg = DeclareLaunchArgument(
        "max_file_age",
        default_value="-1.0",
        description="CSV 最大允许年龄；小于等于0表示关闭过期检查",
    )
    real_robot = LaunchConfiguration("real_robot")
    csv_path = LaunchConfiguration("csv_path")
    confidence_threshold = LaunchConfiguration("confidence_threshold")
    max_file_age = LaunchConfiguration("max_file_age")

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
    moveit_config_path = os.path.join(
        ws_root,
        "install",
        "ymbot_d_moveit_config",
        "share",
        "ymbot_d_moveit_config",
        "launch",
    )
    demo_timer_arg = DeclareLaunchArgument(
        "demo_start_delay",
        default_value="3.0",
        description="启动 MoveIt 后端前的等待时间，单位秒",
    )
    rviz_timer_arg = DeclareLaunchArgument(
        "rviz_start_delay",
        default_value="2.0",
        description="MoveIt 后端启动后再启动 RViz 的等待时间，单位秒",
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
    # 相机外参在该头部姿态下标定，改变姿态后需要重新标定。
    neck_initialization = TimerAction(
        period=5.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    "ros2",
                    "run",
                    "remote_operate_pkg",
                    "neck_control",
                    "--ros-args",
                    "-p",
                    "target_positions:=[0.0, -0.959931]",
                ],
                output="screen",
                name="neck_initialization",
                condition=launch.conditions.IfCondition(real_robot),
            )
        ],
    )

    # 已标定的机器人基座到彩色相机光学坐标系静态 TF
    body_to_camera_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="body_to_top_color_optical_tf",
        output="screen",
        arguments=[
            "--x", "0.012721549613394598",
            "--y", "0.00763994930403987",
            "--z", "0.2639212238370455",
            "--qx", "-0.6738105754843187",
            "--qy", "0.6649227599180326",
            "--qz", "-0.2359240200985642",
            "--qw", "0.21953789752343478",
            "--frame-id", "Body_Link5",
            "--child-frame-id", "top_color_optical_frame",
        ],
    )

    # FusionVision CSV -> 相机坐标系下的动态抓取 TF
    fusionvision_grasp_tf = Node(
        package="basic_control",
        executable="fusionvision_grasp_tf_publisher",
        name="fusionvision_grasp_tf_publisher",
        output="screen",
        parameters=[{
            "csv_path": csv_path,
            "camera_frame": "top_color_optical_frame",
            "center_frame": "cup_center",
            "left_frame": "box1_left_grasp_raw",
            "right_frame": "box1_right_grasp_raw",
            "target_class": "cup",
            "confidence_threshold": confidence_threshold,
            "max_file_age": max_file_age,
            "timer_period": 0.05,
        }],
    )

    # 左右抓取姿态固定修正
    left_grasp_orientation_correction = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="box1_left_grasp_orientation_correction",
        output="screen",
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "0.0",
            # "--qx", "-0.4956177",
            # "--qy", "0.5456210",
            # "--qz", "-0.4497753",
            # "--qw", "0.5043442",
            "--qx", "-0.5171451",
            "--qy", "0.5647206",
            "--qz", "-0.4255475",
            "--qw", "0.4822456",
            "--frame-id", "box1_left_grasp_raw",
            "--child-frame-id", "box1_left_grasp",
        ],
    )
    right_grasp_orientation_correction = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="box1_right_grasp_orientation_correction",
        output="screen",
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "0.0",
            # "--qx", "0.4956177",
            # "--qy", "0.5456210",
            # "--qz", "0.4497753",
            # "--qw", "0.5043442",
            "--qx", "0.5171451",
            "--qy", "0.5647206",
            "--qz", "0.4255475",
            "--qw", "0.4822456",
            "--frame-id", "box1_right_grasp_raw",
            "--child-frame-id", "box1_right_grasp",
        ],
    )

    # 连续多帧稳定检测
    stable_grasp_pose = Node(
        package="basic_control",
        executable="stable_grasp_pose_publisher",
        name="box1_stable_grasp_pose_publisher",
        output="screen",
        parameters=[{
            "parent_frame": "base_link",
            "left_frame": "box1_left_grasp",
            "right_frame": "box1_right_grasp",
            "left_topic": "/box1_left_grasp/stable_pose",
            "right_topic": "/box1_right_grasp/stable_pose",
            "sample_count": 5,
            "position_tolerance": 0.02,
            "orientation_tolerance_deg": 10.0,
            "timer_period": 0.05,
            "freeze_when_stable": False,
            "max_tf_age": 1.0,
        }],
    )

    # 抓取任务不在本 launch 中启动，继续在独立终端运行 lift_drop_three_box.py。
    return LaunchDescription(
        [
            real_robot_arg,
            csv_path_arg,
            confidence_threshold_arg,
            max_file_age_arg,
            demo_timer_arg,
            rviz_timer_arg,

            # 机器人驱动
            driver_excutable,
            neck_initialization,
            # moveit + rviz
            staged,
            # 相机外参
            body_to_camera_tf,
            # FusionVision 抓取位姿解算
            fusionvision_grasp_tf,
            #left_grasp_orientation_correction,
            #right_grasp_orientation_correction,
            #stable_grasp_pose,
        ]
    )
