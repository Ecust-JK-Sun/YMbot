# 六维力传感器现场读取流程

当前日常流程使用 **IgH + PDO 双进程 → 一阶低通 → 重力补偿 → 软件置零**。
日常推荐 [PDO 统一启动与管理](README_PIPELINE.md)，下方“PDO + DC 同步启动流程”保留原逐项命令。
本文按 master 0、position 0 编写；这代表操作入口，不代表这些进程当前已经启动。
前面第 1～7 步为原 SDO 独立排查路径，不需要和 PDO 统一入口同时运行。
机器人启动命令不在本文中，重力补偿和标定采集要求机器人已发布关节状态和 TF。

## 读取方法与数据流

| 方法 | 程序 | 输出与用途 | 当前使用方式 |
| --- | --- | --- | --- |
| SDO 单次读取 | `ethercat upload` | 终端显示一个分量 | 检查底层读数 |
| SDO ROS 发布 | `kl6e_force_publisher` | 未滤波、低通后的两个六轴 ROS 话题 | 保留作独立排查 |
| 原生 C++ SDO 测速 | `kl6e_sdo_benchmark` | CSV 和耗时统计，不发布 ROS | 独立测速；已有测试约 20.5 组/秒 |
| 独立 PDO CSV | `kl6e_pdo_logger` | CSV，不发布 ROS | 独立排查设备更新问题 |
| PDO 双进程 | `kl6e_pdo_acquirer` + `kl6e_pdo_publisher` | 原始/滤波话题与诊断，目标 50 Hz | 当前日常读取入口，20 ms 总线/DC 周期 |

原生 SDO 测速的结果不能当作 Python SDO 发布节点的实际频率。
Python 发布节点默认目标 20 Hz，现场曾约 9～13 Hz，以实际接收为准。
TwinCAT 尚未部署，相关准备资料见 [TwinCAT 迁移说明](../../docs/twincat_migration/README.md)。

```text
传感器 → IgH → PDO 采集与 ROS 转发 ─────→ /kl6e/wrench_raw（未滤波）
                        └→ 一阶低通 → /kl6e/wrench（补偿前、已滤波）
                                            ↓ 重力补偿
                                  /kl6e/wrench_compensated
                                            ↓ 固定启动均值扣除
                                  /kl6e/wrench_compensated_zeroed
```

| 话题 | 含义 | 发布节点 |
| --- | --- | --- |
| `/kl6e/wrench_raw` | 未滤波、未补偿的六轴读数 | SDO `kl6e_force_publisher` 或 PDO `kl6e_pdo_publisher` |
| `/kl6e/wrench` | 默认经过 1 Hz 低通的补偿输入 | SDO `kl6e_force_publisher` 或 PDO `kl6e_pdo_publisher` |
| `/kl6e/wrench_compensated` | 已扣除模型零偏、重力和重力矩，按 TF sensor 轴表达 | `ft_gravity_compensator` |
| `/kl6e/wrench_compensated_zeroed` | 补偿结果再减去本次启动的固定六轴均值 | `ft_wrench_software_zero` |

六轴消息类型为 `geometry_msgs/msg/WrenchStamped`，力单位 N，力矩单位 N·m。
SDO 两个话题来自同一次六轴读取，原始读数轴向沿用传感器测量轴；
`frame_id=sensor_frame` 本身不代表已经完成物理轴向校验。补偿结果会做轴向转换。
当前 SDO 和 PDO ROS 转发均发布原始/滤波双话题；两种硬件读取方式二选一。

## 1. 停止旧的采集和发布进程

在各自原终端 Ctrl+C 停止已有传感器发布、SDO/PDO CSV 或测速程序。
切换读取方式时，也停止补偿和软件置零，稍后按顺序重启。
使用 PDO 双进程时，采集和转发两个进程都要停止；只停转发不会释放主站。

本节测试 SDO 时只运行一个 SDO 发布节点。独立测速工具和 PDO 程序不与它混用。
已有 IgH 主站服务可以保留；先检查状态，不需要每次重启主站。

## 2. 检查主站、链路和一次原始读数

```bash
sudo /usr/local/sbin/ethercatctl status
ls -l /dev/EtherCAT*
sudo ethercat master
sudo ethercat slaves
```

应能找到 `/dev/EtherCAT0`，主站显示 `Link: UP`，从站列表中能发现传感器。
仅用 SDO 上传时，主站显示 Idle、Active: no 本身不表示读取失败；
`Link: DOWN` 或从站数为 0 时，先检查电源、网线、传感器接口与网卡绑定。

主站尚未启动时，确认下面网卡名确实是连接传感器的网卡，再执行：

```bash
sudo ip link set enx6c1ff757fe6d up
sudo /usr/local/sbin/ethercatctl start
sudo udevadm trigger
sudo udevadm settle
```

更换 USB 网卡或拓展坞后，核对 `ip link` 和 `/etc/ethercat.conf` 中绑定的 MAC、网卡名，
不要直接沿用旧接口名。本文不修改主站配置。

若网卡已经是 `UP`，但仍显示 `NO-CARRIER`、`Link: DOWN`，先查看实际速率宣告：

```bash
sudo ethtool enx6c1ff757fe6d
```

2026-11-07 检查发现该 USB 网卡只宣告 10 Mb/s，恢复后传感器对端宣告的是 100 Mb/s 全双工。
对这块已确认支持 10/100/1000 Mb/s 的专用网卡，可用以下运行时设置恢复常规速率宣告：

```bash
sudo ethtool -s enx6c1ff757fe6d autoneg on advertise 0x02f
sudo ethtool enx6c1ff757fe6d
sudo ethercat master
sudo ethercat slaves
```

确认 `Speed: 100Mb/s`、`Duplex: Full`、`Link detected: yes`，主站能识别传感器。
同时检查传感器供电以及 USB 网卡到传感器 IN 口的网线和接头；若接收/对齐误码继续增加，
先排查链路再启动力控。此次恢复与残留误码记录见
[2026-11-07 链路检查](../../ft_diagnostics/ethercat_link_restore_20261107.md)。

在尚未启动采集程序时，可以逐条上传检查六轴：

```bash
sudo ethercat upload -m 0 -p 0 -t float 0x6000 3  # Fx，N
sudo ethercat upload -m 0 -p 0 -t float 0x6000 4  # Fy，N
sudo ethercat upload -m 0 -p 0 -t float 0x6000 5  # Fz，N
sudo ethercat upload -m 0 -p 0 -t float 0x6000 6  # Mx，N·m
sudo ethercat upload -m 0 -p 0 -t float 0x6000 7  # My，N·m
sudo ethercat upload -m 0 -p 0 -t float 0x6000 8  # Mz，N·m
```

每条命令只读一次；施力前后需要重新执行才能比较。
日常补偿流程不执行 `0x8000` 硬件置零写入；改变硬件零点会使原标定零偏失配。

## 3. 加载环境并启动 SDO + 低通发布

每个普通用户 ROS 终端都先执行以下环境设置。
所有终端的 `ROS_DOMAIN_ID` 必须一致，未指定时使用 0；若机器人已在其他域运行，沿用其域号。
UDP 设置用于避开 root 发布端和普通用户订阅端之间的 Fast DDS 共享内存权限问题。

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
```

首次使用新入口或代码更新后构建一次；不要用 sudo 构建：

```bash
colcon build --symlink-install --packages-select kl6e_force_sensor ft_sensor_calibration
source install/setup.bash
```

**终端 A：启动传感器发布，保持此终端运行。**

```bash
sudo env ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" FASTDDS_BUILTIN_TRANSPORTS=UDPv4 bash -c \
  'source /opt/ros/jazzy/setup.bash && source /home/ymzz/YMbot_ROS2/install/setup.bash && exec ros2 launch kl6e_force_sensor force_sensor.launch.py master:=0 position:=0 lowpass_enabled:=true lowpass_cutoff_hz:=1.0'
```

启动日志应包括“一阶低通 开启”和“未滤波数据 -> /kl6e/wrench_raw”。
这个 launch 只启动 SDO 发布，不启动机器人、补偿或软件置零。

截止频率默认 1 Hz，使用实际读取间隔计算指数平滑系数。
低通保留持续外力，不会自动把外力归零，也不会提高 SDO 频率。
如需关闭滤波对照，停止终端 A 后把命令中的 `lowpass_enabled:=true` 改为 `false` 再启动；
此时两个话题输出相同六轴值。改变滤波或重启上游后，重新初始化后续软件置零。
时间戳是六轴顺序读取的主机时间中点，不是传感器硬件采样时刻。

## 4. 确认未滤波值和低通值都在更新

**终端 B：先加载第 3 步的环境，再依次检查。**

```bash
ros2 topic list -t
ros2 topic info /kl6e/wrench_raw -v
ros2 topic info /kl6e/wrench -v
ros2 topic echo /kl6e/wrench_raw --qos-reliability best_effort
```

两个力话题的 `Publisher count` 均应为 1，节点为 `kl6e_force_publisher`。
最后一条命令持续显示；观察时间戳推进，并在施加、保持和释放外力时确认六轴变化。
按 Ctrl+C 结束 echo，再检查低通输出和频率：

```bash
ros2 topic echo /kl6e/wrench --qos-reliability best_effort
# 上一条 Ctrl+C 结束后，单独执行：
ros2 topic hz /kl6e/wrench
```

只取一条消息可以加 `--once`，但单条消息不能判断数据是否持续更新。
只有收到新 ROS 消息也不能证明硬件测量在更新，仍需做施力响应对照。

| 现象 | 下一步检查 |
| --- | --- |
| `/kl6e/wrench_raw` 未发现 | 查看终端 A 是否启动成功；核对节点版本、实际是否使用 PDO、两端域号与 DDS 设置 |
| 有话题但 echo 无数据 | 查看发布端告警；核对 UDP 设置、域号和 best_effort 订阅 |
| 时间戳不再推进 | 排查发布中断或旧消息显示，保留发布端错误日志 |
| 时间戳推进、六轴完全重复且施力不变 | 对照底层 SDO 读数，排查设备测量更新和读取链路 |
| 未滤波值变化、低通值长时间不变 | 检查当前低通节点参数、实际发布者和所订阅话题 |
| 终端随施力变化、监视器不变 | 核对监视器显示话题、接收状态和消息年龄 |

若底层也不变，在原终端停止传感器采集和发布后，再使用第 2 步的单次 SDO 命令对照。
先定位数据在哪一层停止更新，再继续补偿，不用软件置零掩盖读数冻结。

## 5. 启动监视器

**终端 C：先加载第 3 步环境，再运行：**

```bash
ros2 run kl6e_force_sensor kl6e_force_monitor --raw-topic /kl6e/wrench_raw
```

这里显式把界面的“原始读数”接到真正未滤波的话题，方便判断传感器是否随外力变化。
若要查看低通后的补偿输入，将该参数改为 `--raw-topic /kl6e/wrench`。
不指定参数时，监视器默认也是 `/kl6e/wrench`，所以“原始读数”这一界面名称本身
不能区分是否经过低通，始终以界面显示的话题为准。

补偿运行后可切换“重力补偿后”“补偿后软件置零”以及同轴向对比。
监视器只订阅，不读取 EtherCAT，也不启动传感器发布。
点击“开始记录”保存收到的有效消息，默认目录为
`/home/ymzz/YMbot_ROS2/ft_monitor_data/`。

## 6. 使用已有参数运行重力补偿

前提：机器人已经发布 `/joint_states` 和 `base_link → sensor_frame` 的有效 TF，
且第 4 步施力响应正常。补偿不需要重新启动静态标定采集节点。

**终端 D：先加载第 3 步环境，再运行：**

```bash
ros2 run ft_sensor_calibration gravity_compensator --ros-args \
  -p calibration_file:=/home/ymzz/YMbot_ROS2/ft_calibration_data_document/gravity_samples_20261104_150055_881204/gravity_document_fit_20261104_151751_871444/gravity_calibration.yaml \
  -p fit_variant:=document_fit \
  -p input_topic:=/kl6e/wrench
```

这里使用已生成的 2026-11-04 15:17 文档方法参数，后续有新拟合结果时替换完整路径。
`output_dir:=ft_calibration_data_4` 仅指定采集目录，不会自动生成或切换补偿参数。
补偿输出为 `/kl6e/wrench_compensated`。补偿节点只订阅 ROS 力、关节状态和 TF，
不读写 EtherCAT，不覆盖两个传感器输入话题。
换姿态后先等待默认低通过渡约 1～2 秒，再评价静态残差。
用未参与标定的多个停稳、无接触姿态验证；单个姿态接近零不能代表所有姿态都准确。

## 7. 启动补偿后软件置零

**终端 E：先加载第 3 步环境，再运行：**

```bash
ros2 run ft_sensor_calibration wrench_software_zero --ros-args \
  -p warmup_sec:=3.0 \
  -p window_sec:=4.0 \
  -p min_samples:=20 \
  -p output_dir:=/home/ymzz/YMbot_ROS2/ft_software_zero_data
```

从收到连续有效数据开始，先等待 3 秒，再用约 4 秒稳定数据计算固定六轴均值。
整个初始化阶段保持机械臂停稳、无接触，直到提示“软件置零完成”；
窗口不稳定或数据不足时继续等待。软件无法识别恒定外力，初始化时不能带外部接触。
完成前不发布新数据；完成后输出到 `/kl6e/wrench_compensated_zeroed`。
此后持续外力会保留，换姿态不会重新置零。

```bash
ros2 service call /ft_wrench_software_zero/status std_srvs/srv/Trigger '{}'
ros2 topic echo /kl6e/wrench_compensated_zeroed --qos-reliability best_effort
```

初始化均值保存在 `ft_software_zero_data/software_zero_时间戳.json`。
传感器断电重启、上游补偿/滤波重启或参数及零偏改变后，停止并重新启动软件置零节点。
不要同时运行两个软件置零节点。固定偏移扣除不能修复姿态相关的标定误差。

## 重新标定时才使用：静态采集与离线计算

先保持 SDO 发布和机器人关节/TF 运行。采集的是 `/kl6e/wrench`，即补偿前的低通值，
不要把补偿后或软件置零后的话题作为此处输入。
新终端加载第 3 步环境后执行：

```bash
ros2 run ft_sensor_calibration collect_static_samples --ros-args \
  -p wrench_topic:=/kl6e/wrench \
  -p wrench_stamp_source:=host_poll_midpoint \
  -p window_sec:=4.0 \
  -p output_dir:=/home/ymzz/YMbot_ROS2/ft_calibration_data_4
```

节点默认读取 `/joint_states` 判断稳定性，按对应时刻的 TF 记录
`sensor_frame` 相对 `base_link` 的姿态。采集节点不移动机器人、不自动定时保存。

<details>
<summary>历史 1 ms 配置的故障输出（当前启动使用下文 20 ms 参数）</summary>

```text
(base) ymzz@ymzz-default-string-2:~/YMbot_ROS2$ sudo /home/ymzz/YMbot_ROS2/install/kl6e_force_sensor_pdo/lib/kl6e_force_sensor_pdo/kl6e_pdo_acquirer \
  --master 0 \
  --position 0 \
  --cycle-us 1000 \
  --rate 50 \
  --dc-assign 0x300
PDO acquisition only: master=0, position=0, bus=1000Hz, samples=50Hz -> /tmp/kl6e_pdo.sock (nonblocking; ROS bridge may start later)
cycles=0 OP=0 WKC=0 WC_state=0 systemTime=0 ipc_sent=1 ipc_drops=0 bus_queue_drops=0Failed to get slave info: Invalid argument

PDO stopped: slave not discovered: check Link UP and ethercat slaves
```

</details>

滤波稳定后，再停稳、无接触保持至少 4 秒，另开已加载环境的终端手动保存：

```bash
ros2 service call /ft_gravity_collector/capture std_srvs/srv/Trigger '{}'
```

每次保存最近 4 秒的有效窗口。换不同腕部朝向重复，目标 15 组，
整个会话中保持工具、负载、夹爪状态和硬件零点一致。
数据保存在 `ft_calibration_data_4/gravity_samples_时间戳/capture_XX/`，
各 capture 是累计快照，不要将它们重复拼接。

采集完成后，将下面路径中的时间戳替换为本次实际会话目录：

```bash
ros2 run ft_sensor_calibration fit_gravity_compensation \
  /home/ymzz/YMbot_ROS2/ft_calibration_data_4/gravity_samples_时间戳 \
  --method document
```

确认采集期间负载、夹爪和零点始终不变时，可追加 `--load-and-zero-unchanged`。
新结果写入会话内 `gravity_document_fit_时间戳/gravity_calibration.yaml`。
把第 6 步的 `calibration_file` 换成新文件，再启动补偿、重新初始化软件置零并验证新姿态。

## 独立实验入口

以下工具不属于上面的日常启动顺序：

- [原生 C++ SDO 测速](README.md#原生-sdo-测速c无-ros)：直接读六轴，记录整组耗时和错误；不发布 ROS。
- [独立 PDO CSV](README.md#pdo-高速采集c)：独立采集记录；不发布 ROS。
- [PDO 双进程 50 Hz 验证](../kl6e_force_sensor_pdo/README.md)：只有独立采集进程读 EtherCAT，转发进程发布 ROS；此前偶发测量停滞仍待排查。
- [TwinCAT 环境准备](../../docs/twincat_migration/HOST_READINESS.md)：当前未切换主站。

测试前停止日常 SDO 发布和其他同主站采集程序，按对应说明单独运行。
PDO 静态采集使用 `wrench_stamp_source:=host_pdo_receive`；SDO 使用 `host_poll_midpoint`。
两种读取入口使用相同的低通参数和话题约定，时间源及硬件启动命令不同。

## PDO + DC 同步启动流程（50 Hz，供后续高频读取使用）

### 日常推荐：PDO 统一入口

现有 PDO、低通、重力补偿、软件置零和监视器已整合到独立管理器；下面原来的多终端命令保留作逐项排查。
先按 [统一入口说明](README_PIPELINE.md) 完成一次构建和普通用户采集权限配置，重新登录后，
机器人和主站沿用原方式手动启动。日常只需：

```bash
bash /home/ymzz/YMbot_ROS2/src/kl6e_force_sensor/scripts/start_force_stack.sh
```

统一入口当前使用 20 ms 总线周期、50 Hz 输出、5 Hz 低通和同一份 document_fit 参数；
下方保留的原多终端命令仍使用当时的 1 Hz 低通。统一入口以 config/force_pipeline.yaml 为准，修改后需从原入口退出并重启。
监视器新增软件置零启停和重新置零按钮；其他程序可以调用相同 ROS 服务。
它与下面多终端流程二选一，不能重复启动。首次切换前先停止旧链路和导纳/力控。
接口、父 launch 使用方法、日志和退出行为见 [PDO 统一启动与管理](README_PIPELINE.md)。

### 原多终端路径（保留用于排查）

2026-11-05 现场启用 DC 后，操作者反馈持续读取暂未再次卡住，实测原始和补偿话题约
50 Hz。下面保留本次使用的参数，便于每次启动；目前不能据此认定此前停滞的根因已确定。
2026-11-06 又出现同步错误退出 OP；下面采集命令已增加实时调度与内存锁定选项，
DC 应用时间采用连续单调时间基准，是否消除同步错误仍需实机验证。
当前按需求将总线交换与 DC SYNC0 周期设为 **20 ms（`--cycle-us 20000`）**，
ROS 输出目标仍为 50 Hz；已有程序支持这个参数，无需切换恢复预览即可调整周期。
SDO 与本流程二选一。本流程不需要修改前面的 SDO 命令或重新计算标定参数。

```text
传感器 → PDO 采集（20 ms 总线周期，DC 同步）
       → 本地 IPC → ROS 转发（目标 50 Hz）├→ /kl6e/wrench_raw（未滤波）
                                        └→ 一阶低通 → /kl6e/wrench
                                            ↓ 重力补偿（可选）
                                  /kl6e/wrench_compensated
                                            ↓ 软件置零（可选）
                                  /kl6e/wrench_compensated_zeroed
```

**只查看原始读数，完成准备和终端 1～3 即可；使用补偿时，再启动终端 4～5。**
这里的 `/kl6e/wrench_raw` 是 PDO 原始数据，`/kl6e/wrench` 默认是 1 Hz 一阶低通后的数据，
后续重力补偿和软件置零均使用滤波后的输入。滤波仅在 ROS 转发端计算，采集与 DC 配置保持原样。
机器人启动方式沿用项目原流程，本文不重复启动机器人。

### 准备：停止旧读取程序、确认主站

切换方式前，在原终端 Ctrl+C 停止已有的 SDO 发布、PDO 采集/转发、独立 CSV 和测速程序；
已有补偿、软件置零也先停止，避免新旧实例重复运行。
主站服务保持运行，检查链路和从站：

```bash
sudo ethercat master
sudo ethercat slaves
```

确认 `Link: UP`、能发现传感器；否则先按前文主站检查步骤处理。
下面所有 ROS 终端显式使用本次现场的 **ROS_DOMAIN_ID=7**，并统一使用 UDPv4。
若项目域号改变，需同时调整机器人、ROS 转发、监视器、补偿和软件置零终端。

首次构建或程序更新后执行一次；日常启动可跳过：

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
# 日常整合只构建 Python 包；不要无意重编译尚未切换的 C++ 恢复预览。
colcon build --symlink-install --packages-select kl6e_force_sensor ft_sensor_calibration
source install/setup.bash
```

### 终端 1：启动 PDO 的 ROS 转发（普通用户）

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=7
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

ros2 run kl6e_force_sensor_pdo kl6e_pdo_publisher --ros-args \
  -p lowpass_enabled:=true \
  -p lowpass_cutoff_hz:=1.0 \
  -p lowpass_reset_gap_sec:=0.5
```

保持此终端运行。采集进程尚未启动时，等待数据是正常的。
此进程只做 IPC 接收和 ROS 发布，不读取 EtherCAT；不需要 sudo。
启动日志会显示低通开关、截止频率和未滤波话题。关闭滤波对照时，将
`lowpass_enabled:=true` 改为 `false` 再重启转发，两个力话题会输出相同读数。
滤波参数仅在启动时读取；更新代码后按上面的构建命令构建并重启转发，已运行的旧进程不会自动更新。
仅更新这次转发端低通时，已经正常运行的 PDO + DC 采集可保持运行；停止旧转发、
补偿和软件置零后，重新启动转发，再启动补偿与软件置零即可，无需重启主站。
**本次同步稳定性升级增加了 IPC 时序字段，需要同时重启采集和转发；上面仅更新低通的说明不适用于本次升级。**
重启前先按现有控制流程停止导纳/力控并确认机器人停稳；传感器数据恢复不应自动恢复运动。

### 终端 2：启动独立 PDO 采集，并启用 DC

```bash
sudo /home/ymzz/YMbot_ROS2/install/kl6e_force_sensor_pdo/lib/kl6e_force_sensor_pdo/kl6e_pdo_acquirer \
  --master 0 \
  --position 0 \
  --cycle-us 20000 \
  --rate 50 \
  --dc-assign 0x300 \
  --rt-priority 50 \
  --lock-memory 1
```

保持此终端运行。此进程不需要加载 ROS 环境。
`--cycle-us 20000` 同时设置 20 ms 总线交换和 DC SYNC0 周期；`--rate 50` 设置六轴数据目标频率为 50 Hz。
该配置下总线与输出目标均为 50 Hz，`--rate` 不能超过 50；实际输出以订阅端测量为准。
周期参数仅在启动时读取；在停止导纳/力控并确认机器人停稳后，重启采集使其生效。
**`--dc-assign 0x300` 是本次启用 DC 的关键参数，日常使用本路径时保留它。**
该参数来自厂家 ESI 的 DC-Synchron 模式；不填写时程序默认不配置 DC。
DC、周期和主站参数传给采集程序，不传给 `kl6e_pdo_publisher`。
`--rt-priority 50` 只为 PDO 周期线程申请 SCHED_FIFO，`--lock-memory 1` 锁定采集进程内存，
申请失败会报错退出，不会静默回退。默认不绑定 CPU；可选的 `--cpu N` 留待专门对照验证。
DC 相位仍为 0，输出目标仍为 50 Hz；本次周期调整不启用后文的恢复预览。

### 终端 3：启动监视器查看 PDO 原始读数

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=7
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

ros2 run kl6e_force_sensor kl6e_force_monitor --raw-topic /kl6e/wrench_raw
```

界面选择“原始读数”，确认话题为 `/kl6e/wrench_raw`，这是未滤波对照。
要看低通后的补偿输入，改用 `--raw-topic /kl6e/wrench` 启动监视器。
先施加、保持和释放外力，确认六轴读数确实变化，再继续后续补偿。
“开始记录”会将收到的有效消息保存到工作区的 `ft_monitor_data/`。

### 终端 4：启动重力补偿（可选）

前提：机器人已发布 `/joint_states` 及有效 TF。使用现有标定文件：

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=7
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

ros2 run ft_sensor_calibration gravity_compensator --ros-args \
  -p calibration_file:=/home/ymzz/YMbot_ROS2/ft_calibration_data_document/gravity_samples_20261104_150055_881204/gravity_document_fit_20261104_151751_871444/gravity_calibration.yaml \
  -p fit_variant:=document_fit \
  -p input_topic:=/kl6e/wrench
```

保持此终端运行，监视器选择“重力补偿后”查看 `/kl6e/wrench_compensated`。
默认 1 Hz 低通有滞后，换姿态后等待约 1～2 秒，再评价静态补偿残差。
后续重新标定时，将 `calibration_file` 替换为本次确认使用的新 YAML 路径。 0.0072°。

￼
￼
14:21

### 终端 5：启动补偿后软件置零（可选）

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=7
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

ros2 run ft_sensor_calibration wrench_software_zero --ros-args \
  -p warmup_sec:=3.0 \
  -p window_sec:=4.0 \
  -p min_samples:=20 \
  -p output_dir:=/home/ymzz/YMbot_ROS2/ft_software_zero_data
```

保持机械臂停稳、无接触，连续有效数据满足条件后约 7 秒提示“软件置零完成”。
之后在监视器选择“补偿后软件置零”，对应 `/kl6e/wrench_compensated_zeroed`。
仅启动时计算一次固定均值，之后施力应仍有响应；不执行传感器硬件置零。
传感器断电重启、切换采集方式、转发重启、滤波参数或上游补偿/零偏变化后，
调用 `/ft_wrench_software_zero/restart` 并停稳初始化（旧安装未加载新增接口时仍可重启节点）。
低通保留持续外力，不会自动将外力归零。

### 额外终端：检查频率、发布者和停滞诊断

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=7
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

ros2 topic info /kl6e/wrench -v
ros2 topic info /kl6e/wrench_raw -v
ros2 topic hz /kl6e/wrench
```

`Publisher count` 应为 1，发布节点为 `kl6e_pdo_publisher`。测频率命令按 Ctrl+C 结束后，
可以逐条执行下面的检查，每条持续命令同样用 Ctrl+C 结束：

```bash
ros2 topic hz /kl6e/wrench_compensated
ros2 topic hz /kl6e/wrench_compensated_zeroed
ros2 topic echo /kl6e_pdo_publisher/diagnostics
```

原始和补偿输出目标约 50 Hz，实际取决于总线、主机调度、TF 和消息处理情况。
20 ms 总线交换对应 50 Hz；总线与 ROS 输出频率不代表传感器 ADC 独立样本更新率。

现场时序诊断示例：[2026-11-06 14:48 检查](../../ft_diagnostics/admittance_timing_20261106_144803.md)。
该次 SAFEOP / 不完整工作计数导致四个力话题全部断流，而关节和 TF 仍在更新；
应同时看有效样本序号、最后有效样本年龄和 AL/WC 状态，不能只看节点存在或 IPC 心跳。
后续若要测试更高输出频率，需在停止采集后同时缩短 `--cycle-us` 并调整 `--rate`，重新验证整条链路；
本节保留本次验证使用的 50 Hz。
频率正常也要确认施力响应与 `systemTime_raw` 推进；若六轴和设备时间长时间不变，
保留诊断，不能仅凭 OP、WKC 或新消息时间戳认定测量正常。
同步改进启用后，在诊断中确认 `timing_available=1`、`scheduler_policy=1`、
`rt_priority=50`、`memory_locked=1`；观察 `dc_sync_difference_ns`、`dc_monitor_errors`、
`max_send_interval_us` 和唤醒迟到直方图的增量。
`dc_sync_difference_ns=-1` 表示未知/本次读取失败，不能当作偏差为零。
完整字段及更新注意事项见 [PDO 同步稳定性说明](../kl6e_force_sensor_pdo/README.md#同步稳定性改进与启用)。

### 如需重新采集标定数据

当前重新采集保留 `base_link` 参考系，`sensor_frame` 已按传感器本体方向建模。
PDO 时间源使用 `host_pdo_receive`，输入改为未滤波的 `/kl6e/wrench_raw`。
完整 TF 检查和操作见 [base_link 重新采集指南](../../docs/FT_BASE_LINK_COLLECTION.md)。
另开已加载上述 ROS 环境的终端：

```bash
ros2 run ft_sensor_calibration collect_static_samples --ros-args \
  --params-file /home/ymzz/YMbot_ROS2/src/ft_sensor_calibration/config/collector.yaml
```

停稳、无接触后，按前文方式调用 `/ft_gravity_collector/capture` 手动保存。
仅运行已有参数的在线补偿时，不需要启动此采集节点。

### 停止与下次启动

退出时先停止软件置零、补偿和监视器，再停止 PDO 采集与 ROS 转发。
**终端 2 的采集进程退出才会释放主站，只关闭监视器或 ROS 转发不会停止采集。**
下次按终端 1 → 2 → 3 → 4（可选）→ 5（可选）的顺序启动。

### 第二阶段：运行期故障处理预览（当前未切换）

源码已增加持续故障记录、可选有限次数重新配置请求，以及恢复后的人工放行。
当前正常运行的进程继续使用原版本；新版本在 `build/pdo_recovery_preview` 和
`install/pdo_recovery_preview` 独立构建，运行期间不要执行上文覆盖常规安装目录的构建命令。
自动重试默认关闭，恢复后不会自动恢复力话题或机器人运动。
后续停机切换、参数和放行服务见 [PDO 运行期故障处理说明](../kl6e_force_sensor_pdo/RUNTIME_RECOVERY.md)。
