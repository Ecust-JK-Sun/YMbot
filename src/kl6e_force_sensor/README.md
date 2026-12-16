# KL6E-C50 六维力传感器读取工具

当前日常使用 **PDO → 一阶低通 → 重力补偿 → 软件置零**。
推荐使用 [PDO 统一启动与管理](README_PIPELINE.md)：一个启动入口管理采集、处理和监视器，
界面及 ROS 服务均可启停/重新执行软件置零。原 SDO 和独立工具入口保留作单独排查。

日常启动请按 [现场读取流程](README.STRAT.md) 的 PDO 路径执行：主站检查 → PDO 与低通发布 →
施力响应验证 → 监视器 → 重力补偿 → 软件置零。首次查看真正未滤波的读数时，使用
`/kl6e/wrench_raw`，或给监视器加 `--raw-topic /kl6e/wrench_raw`。
下文保留各工具的参数和实验方法，不需要把所有程序同时启动。

通过已启动的 IgH EtherCAT 主站，读取 `0x6000:02` 的 systemTime
和 `0x6000:03～08` 的六维力数据，并保存为 CSV。
原有记录工具写 CSV；新增 `kl6e_force_publisher` 可发布 ROS 2 六维力话题。
这些程序均不启动主站或执行传感器硬件置零。
运行环境需要安装 IgH 的 `ethercat` 命令。

此前曾恢复原 SDO 读取。PDO ROS 实机测试出现过测量值停止更新，
根因尚未确认。现已增加 [独立 PDO 采集 + ROS 转发双进程方案](../kl6e_force_sensor_pdo/README.md)，
供 50 Hz 实机验证；原 SDO 回退入口保留。
启动 SDO 前先停止 `kl6e_pdo_acquirer`、`kl6e_pdo_publisher` 和原生 PDO CSV 程序。
新增固定 SDO 启动入口 `ros2 launch kl6e_force_sensor force_sensor.launch.py`，
只启动原有 `kl6e_force_publisher`；原 `ros2 run` 命令也保留。
详细恢复命令见 [现场启动说明](README.STRAT.md)。

## 实时监视界面

`kl6e_force_monitor` 使用 PyQt5 + Matplotlib，订阅已发布的 ROS 2 话题。
先启动 EtherCAT 主站和 `kl6e_force_publisher`，在普通用户的新终端运行：

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 run kl6e_force_sensor kl6e_force_monitor
```

各终端保持相同 `ROS_DOMAIN_ID`。界面默认查看原始六轴数据；查看补偿结果时，
另外运行 `ft_sensor_calibration gravity_compensator`。补偿节点未运行不影响原始查看。
当前监视器默认原始话题为未滤波的 `/kl6e/wrench_raw`。SDO/PDO 发布节点的
`/kl6e/wrench` 是低通后的补偿输入；补偿前（低通滤波）模式查看其换算至 TF 轴的 aligned 输出。

- 六轴数值、合力/合力矩模长、上下两组实时曲线，分量可以分别隐藏。
- 时间窗口支持 10/30/60 秒，显示均值、样本标准差和向量 RMS。
- 五种模式：原始 `/kl6e/wrench_raw`、补偿后 `/kl6e/wrench_compensated`、补偿前后对比、
  补偿后软件置零 `/kl6e/wrench_compensated_zeroed`、补偿前（低通滤波）`/kl6e/wrench_aligned`。
  对比使用同轴向的 `/kl6e/wrench_aligned` 和补偿结果，只匹配完全相同的时间戳和
  `frame_id`。曲线和统计只用匹配样本；数值卡显示最新补偿值。
- 所有模式直接显示各自话题原值。原始 raw 为传感器测量轴；aligned、补偿后、软件置零后
  为当前 TF `sensor_frame` 轴，不在界面重复乘标定旋转，力矩原点仍在传感器。
  界面按当前数据源明确标记轴向，数值卡、曲线和统计采用相同数据。
  统一入口自动传入相同标定文件；独立启动监视器默认读取安装的 force_pipeline.yaml，
  使用其他标定时传入 `--calibration-file 路径 --fit-variant document_fit`。
- 顶部显示所选离线标定的时间、质量、测量轴质心、参考系和拟合 RMSE。当前新结果为
  0.800929 kg、0.9926 N / 0.06341 N·m，保留“待独立姿态验证”，不把软件置零等同于标定通过。
  关联报告不可用或与参数来源不一致时，不显示旧报告误差。
- 实际接收频率按最近 5 秒有效消息的主机接收间隔计算。消息年龄使用 ROS 时间戳，
  对 SDO 来说不是硬件采样延迟。收到 ROS 消息不保证传感器内部采样一定在更新。
- 默认 1 秒未接收数据或消息时间戳过期时提示异常，旧数值变灰并标记过期；
  未收到数据用“—”，不会补成零。非有限六轴数值、零时间戳、空 frame 拒收并计数。
- “暂停曲线”仅暂停滚动，数值、统计、接收和记录继续。“清空曲线”清除界面历史，
  已写入的 CSV 保留。

点击“开始记录”后，记录四个输入话题所有收到的有效消息，与显示模式无关。
CSV 保存话题原值及原轴向：raw 为传感器测量轴，其他来源为 TF sensor 轴，见 `axes` 列。
界面不追加轴向转换；CSV、TF 和补偿话题的各自坐标约定见 `axes` 列和源标签。
新增来源在 CSV 中标记为 `zeroed`，原 `raw/aligned/compensated` 来源保留。
默认保存到启动目录的 `ft_monitor_data/wrench_日期时间.csv`，例如从工作区根目录
启动时为 `/home/ymzz/YMbot_ROS2/ft_monitor_data/`。文件包含来源、话题、轴约定、
坐标系、整数纳秒消息/接收时间戳和六轴读数，单位 N/N·m。停止记录或关闭窗口时
保存剩余队列；界面显示写入条数、丢弃条数和写盘错误。

可先用本地 50 Hz 模拟数据体验界面。模拟模式不启动 ROS，也不向真实话题发布：

```bash
ros2 run kl6e_force_sensor kl6e_force_monitor --demo
```

可配置输入和记录目录：

```bash
ros2 run kl6e_force_sensor kl6e_force_monitor \
  --raw-topic /kl6e/wrench \
  --aligned-topic /kl6e/wrench_aligned \
  --compensated-topic /kl6e/wrench_compensated \
  --zeroed-topic /kl6e/wrench_compensated_zeroed \
  --output-dir /home/ymzz/YMbot_ROS2/ft_monitor_data \
  --stale-sec 1.0
```

界面订阅现有力话题，新增软件置零启停/重新采样服务按钮，不额外读取 EtherCAT或调用机器人控制服务。ROS 接收在独立
线程运行，界面绘图最多 10 次/秒。每话题最多缓存 20000 条、约 62 秒历史，每条
曲线最多绘制约 2000 个点；统计和记录使用接收到的完整数据。CSV 采用后台缓冲
写盘，队列最多 8192 条；过载时丢弃并显示计数，避免写盘阻塞接收。
监视器增加主机 CPU/内存/DDS 开销，实际对读取频率的影响仍需在目标机器测量。

依赖为系统 Python 的 `python3-pyqt5`、`python3-matplotlib` 和 `python3-numpy`，
本机已安装。新机器可通过 `rosdep install --from-paths src/kl6e_force_sensor --ignore-src -y`
安装包中声明的依赖。新增入口后编译：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select kl6e_force_sensor
source install/setup.bash
```

## 补偿后的启动软件置零（独立数据源）

先保持原来的机器人、传感器发布和 `gravity_compensator` 运行，再在普通用户新终端启动：

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

ros2 run ft_sensor_calibration wrench_software_zero --ros-args \
  -p warmup_sec:=3.0 \
  -p window_sec:=4.0 \
  -p min_samples:=20 \
  -p output_dir:=/home/ymzz/YMbot_ROS2/ft_software_zero_data
```

从收到连续有效数据开始，先等待 3 秒，再用约 4 秒、至少 20 条稳定数据计算六轴均值。
请在整个初始化阶段保持停稳且无外部接触；软件只能检查读数波动，不能识别恒定外力。
窗口不稳定、数据不足或中断时继续等待，初始化完成前不发布新话题。默认最大数据间隔
0.5 秒，数据年龄不超过 0.5 秒；窗口每轴标准差上限为力 0.5 N、力矩 0.05 N·m。

终端提示“软件置零完成”后，新话题发布 `原补偿值 - 固定启动均值`，六轴均扣除。
原输入话题、标定参数和补偿节点不变。新消息保留输入时间戳、坐标系和力矩参考原点，
不会旋转坐标、平移力矩原点或低通滤波。之后的姿态变化与接触外力不会触发重新置零。

```bash
ros2 topic echo /kl6e/wrench_compensated_zeroed --qos-reliability best_effort --once
ros2 service call /ft_wrench_software_zero/status std_srvs/srv/Trigger '{}'
ros2 topic echo /ft_wrench_software_zero/zero_info --once
```

监视器重启后可选择“补偿后软件置零”，与“重力补偿后”分别观察。清空曲线、暂停曲线
或重启监视器均不会重新计算均值。启动均值、窗口标准差、样本数和时间范围保存为
`ft_software_zero_data/software_zero_时间戳.json`，每次启动写新文件，不加载旧均值。
保存失败则不发布新数据，可通过状态服务查看错误。

**每次传感器断电重启、上游补偿节点重启或其零偏/标定参数变化后，停止并重新启动
`wrench_software_zero`，停稳等待重新计算均值。** 普通消息中断后恢复不会自动更新均值，
本节点无法从力消息判断传感器是否断电。不要同时运行两个软件置零节点。
这一步修正启动时的固定偏移；姿态相关的模型误差仍需另外验证。

第一次使用新增入口前构建两个包：

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ft_sensor_calibration kl6e_force_sensor
source install/setup.bash
```

## ROS 2 实时发布（SDO）

新增文件 `kl6e_force_sensor/kl6e_force_publisher.py`，复用原 CSV 程序的
`read_sdo()`，依次读取 `0x6000:03～08`。原 CSV 程序保持原样。
现已加入默认 1 Hz 的一阶低通。一次六轴读取同时生成未滤波和滤波两个话题，
不增加 SDO 请求。后续补偿与软件置零继续使用 `/kl6e/wrench`，即滤波后的输入。

```text
SDO 六轴 → /kl6e/wrench_raw（未滤波，对照）
        → 一阶低通 → /kl6e/wrench → 重力补偿 → 原软件置零
```

先按已有方式启动 IgH 主站，并用 `sudo ethercat slaves` 确认型号和从站位置。
下面按 master 0、position 0 举例；设备位置不同须修改参数。

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select kl6e_force_sensor ft_sensor_calibration
source install/setup.bash
ros2 run kl6e_force_sensor kl6e_force_publisher --ros-args \
  -p master:=0 -p position:=0 -p frame_id:=sensor_frame
```

若提示 `/dev/EtherCAT0` 的访问权限不足，可仅将发布节点以 root 运行。
下面会加载系统 ROS 和本工作区，并保留当前 ROS_DOMAIN_ID：

```bash
sudo env ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" FASTDDS_BUILTIN_TRANSPORTS=UDPv4 bash -c \
  'source /opt/ros/jazzy/setup.bash && source /home/ymzz/YMbot_ROS2/install/setup.bash && exec ros2 run kl6e_force_sensor kl6e_force_publisher'
```

这里给 root 发布端设置 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`，避开与普通用户之间的
Fast DDS 共享内存权限问题。现场曾出现“话题能发现，但 echo/hz 无数据”，
普通用户只读订阅改为 UDP 后已验证能收到真实读数。
若发布节点已在运行，可以先在订阅/采集终端执行下面的命令，无需重启发布节点：

```bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 topic echo /kl6e/wrench --qos-reliability best_effort --once
```

同一终端后续启动 `ros2 topic hz` 或采集节点会继承该设置；其他终端需要分别设置。
该环境变量影响之后创建的 DDS 节点，不会修改已经运行的节点。

默认接口：

| 话题 | 消息/含义 |
| --- | --- |
| `/kl6e/wrench` | `geometry_msgs/msg/WrenchStamped`，默认低通后；force=N、torque=Nm，frame_id=`sensor_frame` |
| `/kl6e/wrench_raw` | 同一次读取的未滤波六轴，时间戳及坐标系与主话题一致 |
| `/kl6e_force_publisher/read_duration_sec` | `std_msgs/msg/Float64`，最近一组完整六轴 SDO 读取耗时（秒），包含因过慢而丢弃的组 |

发布程序不变换坐标、不减零偏、不做重力补偿。轴顺序沿用原程序，物理方向和正负号
仍需对照厂家定义确认；frame_id 只是声明，不能代替实际轴方向校验。
`header.stamp` 是六轴读取开始/结束的**主机 ROS 时间中点**，不是硬件 ADC
采样时刻；`systemTime` 的时基尚未确认，因此没有将其伪装成 ROS 时间戳。
SDO 分量依次读取，仅适合静止标定/观察，不用于快速动态力控。
SDO 上传成功也不代表设备内部采样一定在更新，仍需检查实际读数变化和设备状态。

低通采用每轴独立的一阶指数平滑：

```text
alpha = 1 - exp(-2*pi*cutoff_hz*dt)
y[k] = (1-alpha)*y[k-1] + alpha*x[k]
```

`dt` 来自两次完整有效读取的主机单调时间中点之差，不假定实际达到目标频率。
首次读取直接初始化为当前六轴；有效数据间隔超过默认 0.5 秒时，也从当前读数
重新初始化，避免长时间混入旧状态。无效/失败的读取不更新滤波器，两个话题均不发布。
这是低通，不执行置零；持续外力会保留下来，不会被逐渐消除。
两个话题仍标注本次读取的主机时间戳，滤波存在历史滞后，不代表新的硬件采样时间。
默认 1 Hz 可以先用于静止观察；更低截止频率更平滑、响应更慢。
改变姿态后先等待约 1～2 秒让默认滤波过渡结束，再评价静态补偿残差。
启动或改变滤波参数后，重启后续软件置零节点，停稳无接触等待初始化完成。
低通不会提高 SDO 读取频率，也不能修复设备数据停止更新。

默认启动入口可显式设置滤波：

```bash
sudo env ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" FASTDDS_BUILTIN_TRANSPORTS=UDPv4 bash -c \
  'source /opt/ros/jazzy/setup.bash && source /home/ymzz/YMbot_ROS2/install/setup.bash && exec ros2 launch kl6e_force_sensor force_sensor.launch.py master:=0 position:=0 lowpass_enabled:=true lowpass_cutoff_hz:=1.0'
```

关闭滤波进行对照时，将 `lowpass_enabled:=true` 改为 `false`；`ros2 run` 对应参数为
`--ros-args -p lowpass_enabled:=false`，此时两个力话题输出相同读数。
Python SDO 和 PDO ROS 转发节点均采用这一滤波规则，默认使用相同的参数和原始/滤波双话题。
独立 C++ SDO 测速、PDO CSV 和 PDO 硬件采集进程不做该低通；PDO 的滤波仅在 ROS 转发端计算。

每个参数在启动时指定，运行中固定：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `wrench_topic` | `/kl6e/wrench` | 力话题 |
| `raw_topic` | `/kl6e/wrench_raw` | 未滤波对照话题，必须与力话题不同 |
| `frame_id` | `sensor_frame` | 消息坐标系 |
| `rate_hz` | `20.0` | 目标轮询频率，实际以 `ros2 topic hz` 为准 |
| `master` / `position` | `0` / `0` | 主站编号和从站位置 |
| `timeout_sec` | `0.2` | 每次 SDO 命令超时 |
| `max_read_duration_sec` | `0.1` | 整组六轴最长读取耗时，超出则不发布力数据 |
| `ethercat_executable` | `ethercat` | IgH CLI 路径 |
| `lowpass_enabled` | `true` | 默认启用低通；false 时主话题直通 |
| `lowpass_cutoff_hz` | `1.0` | 六轴共同使用的截止频率 Hz，须为正数 |
| `lowpass_reset_gap_sec` | `0.5` | 有效读取间隔超过此值时从当前读数重置滤波 |

任一轴失败、超时或出现 NaN/Inf 时整组丢弃，不发布旧值或补零。循环超期后跳过
错过的周期，不补发过期数据。如果持续提示读取耗时过长，先检查耗时/通信；
需要更高频或同步数据时应使用 PDO 路径。

另一终端加载相同 ROS 环境（ROS_DOMAIN_ID 也应一致）后检查：

```bash
ros2 topic echo /kl6e/wrench --qos-reliability best_effort --once
ros2 topic hz /kl6e/wrench
ros2 topic echo /kl6e_force_publisher/read_duration_sec --once
```

接入现有静止采集包时，先确保真实 `/joint_states` 和 `base_link -> sensor_frame`
TF 正常，再运行：

```bash
ros2 run ft_sensor_calibration collect_static_samples --ros-args \
  -p wrench_topic:=/kl6e/wrench \
  -p wrench_type:=geometry_msgs/msg/WrenchStamped \
  -p wrench_stamp_source:=host_poll_midpoint \
  -p sensor_frame:=sensor_frame \
  -p window_sec:=4.0 \
  -p output_dir:=ft_calibration_data
```

SDO 建议先用 4 秒窗口，保留默认最少 20 样本和稳定性阈值，根据实测频率检查
是否满足要求。`host_poll_midpoint` 使 NPZ 的 `sensor_timestamp_ns` 为 `-1`
（硬件时间未知），`sample_timestamp_ns` 保留主机轮询中点用于历史 TF 同步，JSON
明确记录时间源。移动后等待至少 4 秒，确认整个窗口无接触，再调用：

```bash
ros2 service call /ft_gravity_collector/capture std_srvs/srv/Trigger '{}'
```

## 直接运行

在工作区根目录执行，无需构建：

```bash
sudo python3 src/kl6e_force_sensor/kl6e_force_sensor/kl6e_force_logger.py \
  --interval 0.1 --duration 60 --output logs/force.csv
```

省略 `--duration` 可持续记录，按 Ctrl+C 停止。
省略 `--output` 会在 `logs/` 下生成带日期时间的 CSV。
已有文件不会被覆盖。

## ROS 2 包入口

在已加载 ROS 2 环境的工作区根目录执行：

```bash
colcon build --packages-select kl6e_force_sensor
source install/setup.bash
ros2 run kl6e_force_sensor kl6e_force_logger --interval 0.1 --duration 60
```

以上入口需要当前用户具有 EtherCAT 主站设备访问权限。
若只有 root 可以访问，可使用前述 `sudo python3` 直接运行方式。

CSV 包含时间戳、经过时间、整组读取耗时、systemTime、六维力、状态及错误信息。
力的单位为 N，力矩单位为 Nm。出错行的缺失值留空。
七次 SDO 读取依次执行，六个分量并非同时采样。
目标采样间隔不能保证；读取耗时超期时跳过错过的周期。
原生 SDO 的实际吞吐量可用下方 C++ 程序单独验证。

## 原生 SDO 测速（C++，无 ROS）

新增 `native/kl6e_sdo_benchmark.cpp`，常驻打开主站句柄，直接调用
`ecrt_master_sdo_upload()`，依次读取 `0x6000:03～08` 六轴。
不启动子进程，不申请或激活周期主站、不配置 PDO、不执行 SDO 写入或硬件置零。
六轴逐个读取，不是同一时刻的同步快照；主机读取中点不是传感器采样时间。
不额外读取 systemTime，以免第七次 SDO 请求影响本次六轴测速。

### 构建

```bash
cd /home/ymzz/YMbot_ROS2
cmake -S src/kl6e_force_sensor/native -B build/kl6e_sdo_native \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build/kl6e_sdo_native -j2
ctest --test-dir build/kl6e_sdo_native --output-on-failure
```

测试程序使用假的 IgH API，不链接 libethercat、不访问设备。
实际运行只使用下面的 `kl6e_sdo_benchmark`，不使用带 `test_` 的二进制。

### 测量最大吞吐量与施力响应

先停止独立 PDO 采集进程、原生 PDO CSV 工具、旧 SDO 发布/记录程序，
保留 EtherCAT 主站服务。确认链路 UP、从站位置 0 可发现。
不需要 source ROS，也不需要启动 ROS 转发、补偿或软件置零节点。
采用 `--rate 0` 连续读取，测量通信本身能达到的吞吐量：

```bash
cd /home/ymzz/YMbot_ROS2
sudo ./build/kl6e_sdo_native/kl6e_sdo_benchmark \
  --master 0 --position 0 --rate 0 --duration 30 \
  --group-budget-ms 20 \
  --output ft_sdo_data/sdo_native_max_01.csv
```

保持机械臂姿态不变，先留几秒无外力基线，再轻施加/释放外力和力矩。
终端约每秒显示一次最新六轴和耗时；CSV 保存每次尝试，包括失败的部分读取。
轴范围变化也可能来自噪声或漂移，程序不会把数值变化自动判定为外力。

若最大吞吐量有余量，再验证 50 Hz 的定时读取，使用新文件名：

```bash
sudo ./build/kl6e_sdo_native/kl6e_sdo_benchmark \
  --master 0 --position 0 --rate 50 --duration 60 \
  --group-budget-ms 20 \
  --output ft_sdo_data/sdo_native_50hz_01.csv
```

目标时间槽过期时跳过，不补读、不以旧值补齐频率。文件存在时拒绝覆盖。
`--duration 0` 表示持续运行至 Ctrl+C；此测速程序为计算精确分位数保留耗时样本，
建议先做 30～60 秒测试，长时间记录会增加统计内存。

### 输出与判读

输出为指定 CSV，以及同名附加 `.summary.json`，例如
`ft_sdo_data/sdo_native_max_01.csv.summary.json`。

| 项目 | 含义 |
| --- | --- |
| `actual_valid_hz` | 有效完整六轴组数 / 整个测量时长，包含等待、失败及记录开销 |
| `valid_group_read_ms` | 成功六轴读取总耗时的 min / mean / p50 / p95 / p99 / max |
| `all_group_read_ms` | 所有尝试耗时，包括失败与中断，不代表完整六轴吞吐量 |
| `timeout_errors` | 明确返回 `-ETIMEDOUT` 或 SDO abort `0x05040000` 的组数 |
| `failed_groups` | 超时、SDO 错误、长度错误及非有限数值，包含上述超时组 |
| `over_budget_groups` | 所有尝试耗时超过 `--group-budget-ms` 的次数，与通信超时分别计数 |
| `missed_target_slots` | 定时模式错过的读取时间槽；不限速时为 0 |
| `longest_identical_run` / `longest_identical_sec` | 连续六轴全相同的最大组数和观测跨度，失败会打断连续性 |
| `axes` | 各轴调用耗时分布，以及成功组的 min / max / peak_to_peak / mean / std |

CSV 含每组 `read_duration_ms`、六轴、每轴读取耗时、完成轴数、失败子索引、
API 返回码和 SDO abort code。失败后未完成的轴留空，不写假零值。
结束时若出现通信/数据错误或没有完整有效组，进程退出码为 1；单纯超出耗时预算
不作为通信错误。退出时查看摘要，不能只按退出码判断是否达到 50 Hz。

**`--group-budget-ms` 只是测速阈值，不是设置设备/内核超时。**
IgH 此阻塞接口没有逐次超时参数，超时由主站和设备处理；部分失败可能只返回
通用 `EIO`，所以显式超时计数不是所有底层超时的完整计数。
`--duration` 和 Ctrl+C 都可能需要等待正在处理的 SDO 请求返回。
不修改系统主站周期或内核超时以达成测速结果。

判断 50 Hz 能力应结合实际有效频率、成功组 p95/p99/max、错误和超期计数，
并确认施力时读数响应。不能通过重复发布同一组读取来满足 50 Hz。
连续相同值仅作为观察指标，不能单独证明传感器冻结。

## PDO 高速采集（C++）

已根据从站 `6-AxisForce`、Revision `0x00020111` 的实际 `ethercat cstruct`
输出添加 `native/kl6e_pdo_logger.cpp`。此原生工具单独通过 CMake 构建；
现有 Python SDO 工具仍使用原来的 `ros2 run` 入口。

固定映射如下，程序不添加传感器置零命令，也不重新设计映射：

| 项目 | 配置 |
| --- | --- |
| Vendor / Product | `0x00000666` / `0x26483052` |
| SM2 / RxPDO | `0x1601`：两个 LED 位及 14 位填充，共 2 字节 |
| SM3 / TxPDO | `0x1a00`：`0x6000:01～08`，每项 32 位，共 32 字节 |
| 状态 / 时间 | `0x6000:01` / `0x6000:02`，原始 32 位无符号值 |
| 六维力 | `0x6000:03～08`，按 IEEE 754 REAL32 解析 |

SM2 也参与周期交换以维持其看门狗，LED 输出置为 0。
只在从站为 OP 且数据域工作计数完整时记录；状态字仅原样保存，未解释厂商状态位。
因此 CSV 的 `status=ok` 表示通信有效及数值有限，不表示传感器状态字已通过诊断。

### 构建及运行

在工作区根目录执行（需 CMake、C++17 编译器及 IgH 开发库）：

```bash
cmake -S src/kl6e_force_sensor/native -B build/kl6e_pdo_native -DCMAKE_BUILD_TYPE=Release
cmake --build build/kl6e_pdo_native -j2
```

主站已启动后，进行 10 秒验证：

```bash
sudo ./build/kl6e_pdo_native/kl6e_pdo_logger \
  --rate 50 --duration 10 --output logs/force_pdo_check.csv
```

正常应看到 `OP=1`、`WC_state=2`（`EC_WC_COMPLETE`），退出时显示
`Record frequency` 接近 50 Hz；启动期间短暂的无效总线周期会计入
`invalid_bus_cycles`，不会写入 CSV。记录时长从周期循环开始计算，包含从站进入 OP 的等待时间。

验证后记录 60 秒：

```bash
sudo ./build/kl6e_pdo_native/kl6e_pdo_logger \
  --rate 50 --duration 60 --output logs/force_pdo_50hz.csv
```

输出文件不可重复；换用新文件名。`--duration 0` 表示持续记录，Ctrl+C 停止并排空写入队列。

### 周期、DC 和记录有效性

- `--cycle-us 1000`：默认目标总线周期 1 ms；`--rate 50`：每 20 ms 选取一次有效过程数据。
- 采用绝对时间等待；错过的总线周期会跳过并累计为 `missed_bus_slots`。
- CSV 由独立线程写入。队列满时丢弃新记录并累计 `queue_drops`，不会阻塞总线。
- CSV 时间戳 `timestamp_unix_ns` 是主机时间，以循环开始时的墙钟加单调时钟增量构造；
  `elapsed_s`、`cycle_lateness_us` 分别表示经过时间、周期唤醒延迟。它们不是传感器采样时刻。
- `systemTime`、`systemStatus` 原样记录为无符号整数；`working_counter` 用于监测过程数据交换。
- 默认不配置 DC。支持 DC 不代表必须启用，也不能据此推断 AssignActivate。
  若设备要求同步模式，默认配置可能无法进入 OP，或进入 OP 后不更新测量值。
  需查厂商 ESI 的 `Dc/AssignActivate` 和同步模式说明。
- `--dc-assign HEX` 仅用于已确认的 AssignActivate；当前实现启用 SYNC0，周期等于
  `--cycle-us`，相移为 0，SYNC1 为 0。只有厂商模式与该配置一致时才使用，禁止猜填数值。
- 普通 Ubuntu 调度及 USB 网卡的 1 ms 稳定性未经实测；总线的有效通信频率也不代表 ADC 更新率。
  此 CSV 工具不发布 ROS 2 话题；ROS 版见新增 `kl6e_force_sensor_pdo` 包。

如果没有有效记录，先查看 `sudo ethercat slaves -v` 的 AL 状态、主站内核日志和设备 DC 要求，
不要把强制切换 OP 当作修复。一个主站同时只能由一个周期应用占用，运行前停止其他 PDO 采集程序。

IgH API 参考：<https://docs.etherlab.org/ethercat/1.6/doxygen/group__ApplicationInterface.html>
