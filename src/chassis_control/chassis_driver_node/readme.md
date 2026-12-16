# YMBOT 底盘单项测试

这里的驱动通过 TCP 向云迹底盘发送前进速度和绕 Z 轴的角速度。驱动转发显式零速，并在速度话题连续 0.3 秒无新指令时发送零速。连接丢失会清除底盘驱动内的待发速度。重连时先发送零速，再接收新的速度话题消息。

## 编译和启动

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select chassis_driver_node
source install/setup.bash
ros2 run chassis_driver_node chassis_driver_node
```

各终端使用机器人实际的 ROS 域号。驱动的默认 TCP 地址是 `192.168.10.10:31001`，可用 ROS 参数 `server_address` 和 `server_port` 修改。速度话题默认是 `/key_cmd_vel`，可用 `key_vel_move_base_topic` 修改。测试期间只让 `chassis_motion_test` 发布该话题，退出 VR 和键盘遥控，底盘驱动也只运行一个实例。

连接状态话题默认为 `/chassis_driver_node/connected`，表示主机侧 TCP 已连接且初始零速发送成功。底盘固件是否执行停车，需要看实车。先在净空区域确认物理急停，低速点动并验证结束、取消和上游断流都能停车。TCP 断开期间主机无法送达零速，现场须确认底盘断联后的停车行为。

## 试跑和标定单项动作

以下命令默认预览。先从短时点动验证速度、方向和停车，再做独立预跑标定。将示例时长换成现场标定值，检查现场净空并确认有人看护后，加 `--execute` 执行。每段必须有独立超时。

```bash
# 短直行和短转向预览
ros2 run chassis_driver_node chassis_motion_test --drive 0.05 --speed 0.05 --duration 1 --timeout 3
ros2 run chassis_driver_node chassis_motion_test --turn 5 --speed 0.15 --duration 0.58 --timeout 3

# 1 m 和连续 5 圈的名义时间示例
ros2 run chassis_driver_node chassis_motion_test --drive 1 --speed 0.10 --duration 10 --timeout 15
ros2 run chassis_driver_node chassis_motion_test --turn 1800 --speed 0.20 --duration 157.08 --timeout 170
```

`--drive` 的单位是米，负数表示后退。沿行进方向量距离，后退 1 m 实测到 99 cm 记为 99 cm。用起始车体左侧为横向正方向。用地面标线和车体两个固定参考点测量终点位置与航向。

`--turn` 的单位是度，左转为正，右转为负。用固定视频或观察员数完整圈，停稳后测余角，并换算为带符号的实际累计角度。比如左转累计 `1796°` 的误差是 `−4°`。正式测量每项先做 3 次，保持速度和指令时长一致，每次重新对齐起点。

## 确认里程计并记录实测

```bash
ros2 topic list -t
ros2 topic find nav_msgs/msg/Odometry
ros2 run tf2_ros tf2_echo odom base_link
```

先确认话题的发布节点、时间戳、频率、坐标系和运动正负方向。底盘驱动本身只发布 TCP 连接状态。若 ROS 没有反馈，请按实际底盘型号和固件核对厂商只读接口。可用里程计话题通过 `--odom-topic /odom` 传入，或者用 `--tf-parent odom --tf-child base_link` 选择直接的动态 TF。若里程计直接连到 `base_footprint_link`，将子帧改成现场实际值。

在定时试验中同时加 `--odom-topic` 或 TF 参数，并用 `--log run.csv` 保存指令和反馈。日志按 20 Hz 采样，时间戳为 ROS 时间，同时记录反馈自身的时间戳。终端打印从段首到停稳后的相对位移和展开航向。若需要保留反馈原始消息，可同步使用 `ros2 bag record` 记录速度话题和实际反馈话题。

把外部测量和有完整反馈的里程计读数分别填入 CSV。一行一次测试，`action` 使用 `forward`、`reverse`、`left` 或 `right`。转圈只填角度列，里程计列均可留空。前进和后退的 `heading_deg` 填相对起始朝向的变化，左为正。后退时里程计输出的起始轴 `x` 为负，填表时取相反数并转换为厘米。

```csv
action,trial,distance_cm,lateral_cm,heading_deg,odom_distance_cm,odom_lateral_cm,odom_heading_deg
forward,1,97.3,1.2,0.6,98.0,1.0,0.5
left,1,,,1796.0,,,1798.0
```

```bash
ros2 run chassis_driver_node chassis_motion_test --measurements trials.csv
```

汇总给出逐次误差、有符号均值和最大绝对误差。有里程计时，里程计误差单独按里程计读数减外部实测计算。

## A 到 B 固定路线

把 [示例 YAML](config/route.example.yaml) 复制成现场路线，按实际标线填写各段目标。每段结束发送零速并停留约 1 秒，再开始下一段。

```bash
# 标定时长试跑的预览
ros2 run chassis_driver_node chassis_motion_test --route route.yaml
# 有可靠里程计时按相对距离和累计转角停车
ros2 run chassis_driver_node chassis_motion_test --route route.yaml --mode odom --odom-topic /odom
```

定时模式使用每段的 `duration`。里程计模式使用 `target` 停止，`timeout` 超时或反馈失效会停车并退出。直线段使用起步朝向上的距离投影，角度段累计跨 ±180° 的转角。预览通过并核对实际净空后，按需加 `--execute`。用 Ctrl+C 取消。

## 本地回归测试

编译并加载此包后运行以下测试。测试进程使用 ROS 域 178、独立话题和 `127.0.0.1` 上的假 TCP 底盘。

```bash
/usr/bin/python3 src/chassis_control/chassis_driver_node/test/test_chassis_integration.py
```
