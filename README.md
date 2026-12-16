# YMbot · ROS 2 Jazzy

本仓库保留四个工作空间。各自的 `build/`、`install/`、`log/` 独立生成。根目录的 `colcon` 通过 `Car/COLCON_IGNORE` 和 `DRIVER/COLCON_IGNORE` 跳过两个子目录。进入相应工作空间后即可单独构建。

| 从仓库根目录进入 | 功能 | 入口 |
|---|---|---|
| `.` | 整机、双臂、VR 和底盘驱动 | [run.launch.py](src/start_robot/launch/run.launch.py) |
| `DRIVER/driver` | Livox SDK2 与 MID-360 驱动 | [单雷达](DRIVER/driver/src/livox_ros_driver2/launch_ROS2/msg_MID360_launch.py)、[双雷达](DRIVER/driver/src/livox_ros_driver2/launch_ROS2/msg_MID360_dual_launch.py) |
| `Car/Super_Lio_jazzy` | Super-LIO 建图、重定位和 Python 导航客户端 | [建图](Car/Super_Lio_jazzy/src/super_lio/launch/Livox_mid360.py)、[重定位](Car/Super_Lio_jazzy/src/super_lio/launch/relocation.py)、[moveto](Car/Super_Lio_jazzy/src/moveto_nav/moveto_nav/moveto.py) |
| `Car/PNC_ROS2_JAZZY` | 二维投影、代价地图、路径规划和跟踪 | [二维投影](Car/PNC_ROS2_JAZZY/src/navi_map/launch/real_map.launch.py)、[导航](Car/PNC_ROS2_JAZZY/src/front2end_search/launch/navigation.launch.py) |

## 分别构建

以下命令从仓库根目录执行，适用于已安装 ROS 2 Jazzy 及相关依赖的 Bash 环境。建议使用未加载旧版工作空间的终端。编译依赖包括 PCL、Eigen、glog、TBB、OpenCV、Protobuf、OMPL、yaml-cpp 和 ROS 消息包。地图投影和导航运行时还使用 OctoMap 与 Nav2。

```bash
source /opt/ros/jazzy/setup.bash
repo="$PWD"
export CMAKE_BUILD_PARALLEL_LEVEL=4

# 雷达驱动使用仓库中单独构建的 SDK。
(
  set -e
  cd "$repo/DRIVER/driver"
  colcon build --packages-select livox_sdk2 --cmake-args -DCMAKE_BUILD_TYPE=Release
  sdk="$PWD/install/livox_sdk2"
  colcon build --packages-select livox_ros_driver2 --cmake-args \
    -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy \
    -DLIVOX_LIDAR_SDK_LIBRARY="$sdk/lib/liblivox_lidar_sdk_shared.so" \
    -DLIVOX_LIDAR_SDK_INCLUDE_DIR="$sdk/include"
)

# Super-LIO 需要 Livox 的消息定义。
(
  set -e
  source "$repo/DRIVER/driver/install/setup.bash"
  cd "$repo/Car/Super_Lio_jazzy"
  colcon build --parallel-workers 2
)

# PNC 可单独构建。
(
  set -e
  cd "$repo/Car/PNC_ROS2_JAZZY"
  colcon build --parallel-workers 2
)
```

Livox SDK2 和驱动分别基于 `f5d9375` 和 `13eb05e` 的本机源码快照，包含编译适配和设备配置。仓库已保留 ROS 2 的 `package.xml`。上游驱动的 `build.sh` 会清理工作空间产物并替换清单，日常构建使用上面的命令即可。

## 加载和检查

从仓库根目录在新终端加载需要的工作空间。只运行导航工具时无需加载整机工作空间。

```bash
source /opt/ros/jazzy/setup.bash
source DRIVER/driver/install/local_setup.bash
source Car/Super_Lio_jazzy/install/local_setup.bash
source Car/PNC_ROS2_JAZZY/install/local_setup.bash
ros2 pkg prefix livox_ros_driver2
ros2 pkg prefix super_lio
ros2 pkg prefix front2end_search
ros2 launch front2end_search navigation.launch.py --show-args
```

检查包路径是否指向当前仓库，尤其是本机保留多套同名工作空间时。整机和导航仍独立启动。整机已构建时可单独加载根目录的 `install/local_setup.bash`。

## 现场地图

Git 排除了现场地图、分段点云、历史路线和采集日志。新检出可以编译，重定位和导航还需在本地放置同一场景的地图。

- 三维重定位读取 [relocation.yaml](Car/Super_Lio_jazzy/src/super_lio/config/relocation.yaml) 指定的点云。当前文件为 `Car/Super_Lio_jazzy/src/super_lio/map/map_clean_20261209.pcd`。位置按编译时的源码目录解析，仓库移动后需要重新构建。建图配置 [livox_360.yaml](Car/Super_Lio_jazzy/src/super_lio/config/livox_360.yaml) 默认关闭地图保存。
- 二维导航需要配套的 YAML 和图像。源码默认使用 `lab202flour.yaml`，原机器的安装版使用 `lab202_261204.yaml`。保留源码默认值，在启动时用 `map` 显式指定场景。可用下面的命令仅检查参数。

```bash
map_yaml="$PWD/Car/PNC_ROS2_JAZZY/src/navi_map/maps/lab202_261204.yaml"
ros2 launch front2end_search navigation.launch.py map:="$map_yaml" --show-args
```

## 整机联用注意事项

- [Car/command.txt](Car/command.txt) 保留原现场记录，其中目录和操作步骤可能过时。修改源码或传入启动参数，避免直接编辑生成的安装文件。
- 导航控制器与 VR 接收器都会发布 `/key_cmd_vel`。当前没有控制权仲裁。自主导航时请关闭 VR 速度发布和其他手动速度源，整机启动可用 `enable_vr_receiver:=false` 关闭整个 VR 接收节点。底盘驱动只运行一份。
- 路径跟踪需要有效路径、及时更新的里程计、客户端心跳和路径位置检查。单发 `/start` 无法替代完整流程。`moveto_nav` 提供目标、心跳、到达和取消处理，目标坐标使用米，航向角使用度。
- SLAM 的 `robot` 和整机的 `base_footprint_link` 仍需按实际安装关系核对。此处未加入新的 TF 或改写 URDF。
