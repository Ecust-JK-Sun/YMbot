# 知行混合双夹爪 ROS 2 驱动

当前机器人配置：

- 左臂：CTAG2F90-D，默认 `/dev/ttyUSB0`
- 右臂：CTAG2F120，默认 `/dev/ttyUSB1`
- 通信：Modbus RTU，115200 baud，8N1，从站地址 1

两种夹爪共用 `0x0100～0x0108` 控制寄存器，但位置范围、运动参数和反馈寄存器按型号分别处理。

## 构建

```bash
cd ~/YMbot_ROS2
colcon build --packages-select zhixing_gripper
source install/setup.bash
```

## 只运行右侧 CTAG2F120

```bash
ros2 run zhixing_gripper gripper --ros-args \
  -p side:=right \
  -p right_port:=/dev/ttyUSB1 \
  -p right_slave_address:=1 \
  -p right_open_position:=0 \
  -p right_close_position:=3000 \
  -p right_speed:=20 \
  -p right_force:=20 \
  -p right_acceleration:=2000 \
  -p right_deceleration:=2000
```

CTAG2F120 的位置单位是 `100 units/mm`。例如 `3000` 表示 `30 mm`；当前安全范围为
`0～12000`（`0～120 mm`）。

## 同时运行左右夹爪

```bash
ros2 run zhixing_gripper gripper --ros-args \
  -p side:=both \
  -p left_port:=/dev/ttyUSB0 \
  -p right_port:=/dev/ttyUSB1
```

控制话题 `/hand_grasp` 的两个元素依次代表 `[左, 右]`，每个值都会在
`0.0～1.0` 内线性映射到对应夹爪的 `open_position～close_position`：

- `0.0` 表示完全张开。
- `0.5` 表示一半闭合。
- `1.0` 表示完全闭合。
- 超出范围的值会被裁剪到 `0.0～1.0`。

```bash
# 只闭合左手
ros2 topic pub --once /hand_grasp std_msgs/msg/Float32MultiArray \
  "{data: [1.0, 0.0]}"

# 两侧张开
ros2 topic pub --once /hand_grasp std_msgs/msg/Float32MultiArray \
  "{data: [0.0, 0.0]}"

# 左侧半闭合，右侧闭合 25%
ros2 topic pub --once /hand_grasp std_msgs/msg/Float32MultiArray \
  "{data: [0.5, 0.25]}"
```

状态话题 `/hand_grasp_state` 同样按 `[左, 右]` 排列，并将实际位置
归一化为 `0.0～1.0`。旧的 `*_state_threshold` 参数仅为兼容已有启动命令保留，
连续状态反馈不再使用该参数。

## 分型号参数

| 参数 | 左侧 CTAG2F90-D 默认值 | 右侧 CTAG2F120 默认值 |
|---|---:|---:|
| `*_open_position` | `0` | `0` |
| `*_close_position` | `9000` | `12000`（120 mm） |
| `*_speed` | `10` | `100` |
| `*_force` | `50` | `50` |
| `*_acceleration` | `50` | `2500` |
| `*_deceleration` | `50` | `2500` |

其中 `*` 替换为 `left` 或 `right`。第一次测试应使用较小的闭合位置和力。

## 只读监控

左侧 CTAG2F90-D：

```bash
ros2 run zhixing_gripper gripper_info \
  --model ctag2f90d --port /dev/ttyUSB0 --slave-id 1 --once
```

右侧 CTAG2F120：

```bash
ros2 run zhixing_gripper gripper_info \
  --model ctag2f120 --port /dev/ttyUSB1 --slave-id 1 --once
```

只读工具仅使用 Modbus 功能码 `0x03`，不会使能或触发夹爪运动。同一串口不能同时由控制节点、
监控工具或厂家上位机占用。

## 硬件动作完成状态

控制节点在 `/hand_grasp_status` 发布 `std_msgs/msg/String`，内容为 JSON，
`left/right` 各包含 `valid`、`command_id`、`target`（归一化目标位置）、`position`
（归一化实际位置）、`target_force`（目标力矩百分比）、`position_reached`、
`torque_reached`、`ready`、`alarm`、`model`、`feedback_valid`。
`feedback_valid` 表示读取成功、命令已下发且匹配、已过触发后的稳定等待且无软件故障锁定；
`valid = feedback_valid && alarm == 0`。读取失败时两者均为 `false`，不会把失败当作动作完成。
原始 `alarm` 始终保留，驱动不全局屏蔽报警。插接脚本可通过
`ignore_left_drop_alarm:=true` 单独忽略左侧 90D 的掉落位，详见工作区 `README_START.md`。

```bash
ros2 topic echo /hand_grasp_status
```

- 90D：按厂家伺服步进协议读取状态字 `0x0401`，位置到达掩码 `0x0001`，
  力矩到达掩码 `0x0008`，准备完成掩码 `0x0010`；报警读取 `0x0402/0x0403`。
- 120：按厂家闭环步进协议读取力矩到达 `0x0601`、位置到达 `0x0602`、
  准备完成 `0x0604`；报警读取 `0x0612`。

`left_force/right_force` 写入目标力矩寄存器 `0x0105`。力矩到达由夹爪硬件判定，
原始电流反馈与该百分比不直接比较。闭合完成可使用 `ready && (position_reached || torque_reached)`；
张开应要求位置到达。位置到达不表示成功抓到物体，力矩到达也可能由机械阻挡产生。

`command_id` 在接收新命令时递增；只有命令已下发且触发后经过 `0.2 s`，状态才可有效。
重复相同目标会确认新的命令编号，但不会重复触发夹爪，保留高频控制时的去重行为。
实际型号和力矩/速度参数以 launch 覆盖值为准。
