# Super_Lio_jazzy

This is the ROS2 Jazzy migration of the `Super-LIO-orin` workspace.

The migration keeps the Orin version's runtime interface:

- Input topics default to `/livox/lidar` and `/livox/imu`.
- Dynamic TF keeps `world -> robot`.
- Static TF keeps `robot -> imu` and `map -> world`.
- Orin-specific outputs are preserved:
  - `/lio/odom`
  - `/lio/imu/odom`
  - `/lio/robo/odom`
  - `/lio/path`
  - `/lio/path_robot`
  - `/lio/cloud_imu`
  - `/lio/cloud_world`
  - `/lio/danger_box`
  - `/lio/global_map`
  - `/mavros/vision_pose/pose` when `lio.output.robot` is enabled

## Requirements

- Ubuntu 24.04
- ROS2 Jazzy
- C++20
- Eigen, PCL, glog, TBB
- `livox_ros_driver2`

## Build

```bash
cd Super_Lio_jazzy
colcon build
source install/setup.bash
```

## Run

```bash
ros2 launch super_lio Livox_mid360.py
```

Relocalization:

```bash
ros2 launch super_lio relocation.py
```
