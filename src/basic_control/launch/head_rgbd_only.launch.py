#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    color_width = LaunchConfiguration("color_width")
    color_height = LaunchConfiguration("color_height")
    color_fps = LaunchConfiguration("color_fps")
    color_exposure = LaunchConfiguration("color_exposure")
    color_gain = LaunchConfiguration("color_gain")

    depth_width = LaunchConfiguration("depth_width")
    depth_height = LaunchConfiguration("depth_height")
    depth_fps = LaunchConfiguration("depth_fps")

    depth_registration = LaunchConfiguration("depth_registration")

    head_camera_node = Node(
        package="orbbec_camera",
        executable="orbbec_camera_node",
        name="top",
        namespace="/top/top",
        output="screen",
        parameters=[
            {
                "camera_name": "top",

                # =========================
                # 彩色图
                # =========================
                "enable_color": True,
                "color_width": ParameterValue(color_width, value_type=int),
                "color_height": ParameterValue(color_height, value_type=int),
                "color_fps": ParameterValue(color_fps, value_type=int),

                # 你前面日志显示实际使用的是 YUYV，所以这里直接用 YUYV
                "color_format": "YUYV",

                "enable_color_auto_exposure": False,
                "color_exposure": ParameterValue(color_exposure, value_type=int),
                "color_gain": ParameterValue(color_gain, value_type=int),
                "enable_color_auto_white_balance": True,

                # =========================
                # 深度图
                # =========================
                "enable_depth": True,
                "depth_width": ParameterValue(depth_width, value_type=int),
                "depth_height": ParameterValue(depth_height, value_type=int),
                "depth_fps": ParameterValue(depth_fps, value_type=int),
                "depth_format": "Y16",
                "enable_depth_scale": True,

                # 是否把深度图对齐到彩色图
                # 排查阶段建议 false，更稳定
                # 如果后面要在彩色图像素上直接取深度，可以改成 true
                "depth_registration": ParameterValue(depth_registration, value_type=bool),
                "align_mode": "HW",
                "align_target_stream": "COLOR",

                # =========================
                # 关闭不需要的输出
                # =========================
                "enable_point_cloud": False,
                "enable_colored_point_cloud": False,
                "enable_ir": False,

                # =========================
                # 稳定性相关
                # =========================
                "publish_tf": False,
                "enable_frame_sync": False,
                "use_hardware_time": False,
            }
        ],
    )

    set_head_camera_params = ExecuteProcess(
        cmd=[
            "bash", "-ec",
            'call() { timeout --verbose 15s ros2 service call "/top/top/$1" "$2" "$3"; }; '
            'echo "[head_cam] applying manual color exposure and gain"; '
            'call set_color_auto_exposure std_srvs/srv/SetBool "{data: false}"; '
            'call set_color_exposure orbbec_camera_msgs/srv/SetInt32 "{data: $1}"; '
            'call set_color_gain orbbec_camera_msgs/srv/SetInt32 "{data: $2}"; '
            'call get_color_exposure orbbec_camera_msgs/srv/GetInt32 "{}"; '
            'call get_color_gain orbbec_camera_msgs/srv/GetInt32 "{}"',
            "set_head_camera_params", color_exposure, color_gain,
        ],
        output="screen",
        name="set_head_camera_params",
    )
    head_cam_handler = RegisterEventHandler(
        OnProcessStart(
            target_action=head_camera_node,
            on_start=[TimerAction(period=9.0, actions=[set_head_camera_params])],
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "color_width",
                default_value="640",
                description="Color image width",
            ),
            DeclareLaunchArgument(
                "color_height",
                default_value="400",
                description="Color image height",
            ),
            DeclareLaunchArgument(
                "color_fps",
                default_value="15",
                description="Color image FPS",
            ),
            DeclareLaunchArgument(
                "color_exposure",
                default_value="5000",
                description="Manual color exposure",
            ),
            DeclareLaunchArgument(
                "color_gain",
                default_value="1",
                description="Manual color gain",
            ),
            DeclareLaunchArgument(
                "depth_width",
                default_value="640",
                description="Depth image width",
            ),
            DeclareLaunchArgument(
                "depth_height",
                default_value="400",
                description="Depth image height",
            ),
            DeclareLaunchArgument(
                "depth_fps",
                default_value="15",
                description="Depth image FPS",
            ),
            DeclareLaunchArgument(
                "depth_registration",
                default_value="false",
                description="Whether to align depth to color image",
            ),
            head_cam_handler,
            head_camera_node,
        ]
    )
