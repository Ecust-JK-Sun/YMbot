## 1.双臂控制
ros2 launch basic_control for_calibration.launch.py

## 2.aruco 位姿识别
ros2 launch ros2_aruco aruco_recognition.launch.py
python broadcast_aruco_frame.py

## 3.easy_handeye标定
ros2 launch easy_handeye2 calibrate.launch.py \
    name:=my_eye_on_base_calib \
    calibration_type:=eye_on_base \
    robot_base_frame:=Body_Link5 \
    robot_effector_frame:=Left_Arm_Link8 \
    tracking_base_frame:=top_color_optical_frame \
    tracking_marker_frame:=aruco_marker_582


    ros2 launch easy_handeye2 publish.launch.py name:=标定结果name
    ros2 launch easy_handeye2 evaluate.launch.py name:=标定结果name



##  vr遥控操作相机标定
# 启动左腕相机
source /opt/ros/jazzy/setup.bash
source ~/YMbot_ROS2/install/setup.bash

ros2 launch start_robot rs_launch.py \
  camera_name:=left \
  camera_namespace:=left \
  serial_no:="'352122273648'" \
  publish_tf:=false \
  rgb_camera.color_format:=RGB8 \
  enable_depth:=false \
  enable_infra:=false \
  enable_infra1:=false \
  enable_infra2:=false

# 设置 D405 分辨率
source /opt/ros/jazzy/setup.bash
source ~/YMbot_ROS2/install/setup.bash

ros2 param set /left/left enable_color false

ros2 param set /left/left \
  depth_module.color_profile \
  1280x720x30

ros2 param set /left/left \
  depth_module.color_format \
  RGB8

ros2 param set /left/left enable_color true

# 启动机器人和 VR
conda activate lerobot
source /opt/ros/jazzy/setup.bash
source ~/YMbot_ROS2/install/setup.bash

ros2 launch start_robot run.launch.py \
  enable_policy_inference:=false \
  enable_data_collection:=false \
  end_effector:=auto

# 启动 ChArUco 识别
conda activate lerobot
source /opt/ros/jazzy/setup.bash
source ~/YMbot_ROS2/install/setup.bash

ros2 launch ros2_aruco aruco_recognition.launch.py

# 启动标定
conda deactivate
conda deactivate

source /opt/ros/jazzy/setup.bash
source ~/YMbot_ROS2/install/setup.bash

ros2 launch easy_handeye2 calibrate.launch.py \
  name:=left_wrist_eye_in_hand_charuco_trial2 \
  calibration_type:=eye_in_hand \
  robot_base_frame:=Body_Link5 \
  robot_effector_frame:=Left_Arm_Link8 \
  tracking_base_frame:=left_color_optical_frame \
  tracking_marker_frame:=charuco_board
  # （name:=left_wrist_eye_in_hand_charuco_trial2  name自己修改）

# 评估结果
发布标定结果
conda deactivate
conda deactivate

source /opt/ros/jazzy/setup.bash
source ~/YMbot_ROS2/install/setup.bash

ros2 launch easy_handeye2 publish.launch.py \
  name:=left_wrist_eye_in_hand_charuco_trial2

启动标定界面
source /opt/ros/jazzy/setup.bash
source ~/YMbot_ROS2/install/setup.bash

ros2 launch easy_handeye2 evaluate.launch.py \
  name:=left_wrist_eye_in_hand_charuco_trial2


## 头部相机标定
1.启动头部相机
source /opt/ros/jazzy/setup.bash
source ~/YMbot_ROS2/install/setup.bash

ros2 launch start_robot gemini2L_recorder_launch.py \
  camera_name:=top \
  publish_tf:=false \
  enable_color:=true \
  color_width:=640 \
  color_height:=400 \
  color_fps:=30 \
  color_format:=RGB8 \
  enable_color_auto_exposure:=false \
  color_exposure:=8000 \
  color_gain:=20 \
  enable_depth:=false \
  enable_ir:=false

2.机器人与VR同上
source /opt/ros/jazzy/setup.bash
source ~/YMbot_ROS2/install/setup.bash

ros2 launch start_robot run.launch.py \
  enable_policy_inference:=false \
  enable_data_collection:=false \
  end_effector:=auto

3.头部相机识别标定板
conda activate lerobot
source /opt/ros/jazzy/setup.bash
source ~/YMbot_ROS2/install/setup.bash

ros2 run ros2_aruco aruco_node --ros-args \
  --params-file ~/YMbot_ROS2/src/ros2_aruco/ros2_aruco/config/aruco_parameters.yaml \
  -p image_topic:=/top/top/color/image_raw \
  -p camera_info_topic:=/top/top/color/camera_info \
  -p camera_frame:=top_color_optical_frame \
  -p image_is_rectified:=false \
  -p charuco_board_frame:=charuco_board

4.头部相机标定
conda deactivate
conda deactivate

source /opt/ros/jazzy/setup.bash
source ~/YMbot_ROS2/install/setup.bash

ros2 launch easy_handeye2 calibrate.launch.py \
  name:=head_eye_on_base_charuco_trial3 \
  calibration_type:=eye_on_base \
  robot_base_frame:=Body_Link5 \
  robot_effector_frame:=Left_Arm_Link8 \
  tracking_base_frame:=top_color_optical_frame \
  tracking_marker_frame:=charuco_board

5.发布标定结果
ros2 launch easy_handeye2 publish.launch.py \
  name:=head_eye_on_base_charuco_trial3



##  相机坐标系确定
# 启动腕部相机 
ros2 launch start_robot rs_launch.py   camera_name:=left   camera_namespace:=left   serial_no:="'352122273648'"   publish_tf:=true   enable_color:=true   enable_depth:=true   enable_infra:=false   enable_infra1:=true   enable_infra2:=true   depth_module.depth_profile:=424x240x30   depth_module.infra_profile:=424x240x30   rgb_camera.color_format:=RGB8   depth_module.infra1_format:=Y8   depth_module.infra2_format:=Y8

#  光学与深度坐标系关系
ros2 run tf2_ros tf2_echo   left_depth_optical_frame   left_infra1_optical_frame

# 坐标系位置查询
ros2 topic echo /left/left/color/camera_info --once
ros2 topic echo /left/left/depth/camera_info --once
ros2 topic echo /left/left/infra1/camera_info --once
ros2 topic echo /left/left/infra2/camera_info --once


## 头部相机启动
ros2 launch start_robot gemini2L_recorder_launch.py   camera_name:=top   publish_tf:=true   enable_color:=true   color_width:=640   color_height:=400   color_fps:=30   color_format:=RGB8   enable_color_auto_exposure:=false   color_exposure:=8000   color_gain:=20   enable_depth:=true   enable_ir:=true


ros2 topic echo /top/top/color/camera_info --once
ros2 topic echo /top/top/depth/camera_info --once
ros2 run tf2_ros tf2_echo \
  top_depth_optical_frame \
  top_color_optical_frame

