# KL6E-C50：独立 PDO 采集 + ROS 2 转发

本页是独立的 PDO 读取入口。完整启动顺序见
[现场说明中的 PDO + DC 流程](../kl6e_force_sensor/README.STRAT.md#pdo--dc-同步启动流程50-hz供后续高频读取使用)。
当前 ROS 转发端已加入与 SDO 相同的一阶低通，默认 1 Hz：
`/kl6e/wrench_raw` 保留未滤波数据，`/kl6e/wrench` 输出低通后的数据供后续补偿使用。

当前启动配置的总线交换与 DC SYNC0 周期为 **20 ms（`--cycle-us 20000`）**，
ROS 六轴输出目标为 50 Hz。周期在采集启动时设置，更改后需重启采集；实机同步稳定性仍需验证。
已有安装版本也支持显式传入该参数，无需为调整周期启用下面的恢复预览。

第二阶段运行期故障处理已放入[独立预览版本](RUNTIME_RECOVERY.md)，当前运行进程未切换。
它增加故障记录、可选有限重试及恢复后的人工放行；运行期间只使用该说明中的独立构建目录，
不要用下文常规构建命令覆盖正在使用的安装产物。

现在采用两个独立进程，目标先按 50 Hz 验证：

```text
传感器 → kl6e_pdo_acquirer（无 ROS / DDS）
       → 非阻塞 Unix 数据报 → kl6e_pdo_publisher（普通用户）
       ├→ /kl6e/wrench_raw（未滤波对照）
       └→ 一阶低通 → /kl6e/wrench → 原重力补偿 → 原软件置零 → 监视器
```

采集进程只链接 IgH，ROS 转发进程不链接 EtherCAT，也不申请主站。
采集线程只执行周期交换并写有界队列；同进程转发循环取最新帧，使用
`sendto(MSG_DONTWAIT)`。接收端缺席、退出或缓冲区满时丢帧计数，不等待 ROS。
ROS 端排空积压、只取最新帧，使用 best_effort / keep_last(1)，不补发历史帧。
DDS 即使阻塞 ROS 转发进程，也不会直接阻塞另一个进程的 PDO 周期线程。

这次隔离的是 ROS 与采集之间的等待。此前纯 PDO CSV 也出现过一次测量值和
原始 systemTime 停滞，因此不能把进程拆分视为已修复设备数据停滞；仍需实机验证。
启用厂家 ESI 的 DC 同步后曾连续试读正常；2026-11-06 再次出现 0x001A 同步错误和 SAFEOP 断流。
当前版本增加周期线程实时调度选项、连续 DC 时间基准和时序诊断，实机稳定性仍需验证。
低通仅在 ROS 转发进程中计算，不增加 EtherCAT 读取，不改变 PDO 周期或 DC 配置。

## 构建

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select kl6e_force_sensor_pdo
source install/setup.bash
```

需要已安装 IgH 头文件 `ecrt.h` 和 `libethercat`，本机位于 `/usr/local`。
构建测试不访问真实主站。

## 启动

先停止原 SDO 发布、旧 PDO 发布、原生 PDO CSV 程序以及其他同主站周期应用。
确认主站已经运行，`Link: UP`，能发现传感器。
不要同时运行两个 `/kl6e/wrench` 发布者。仅查看 PDO 原始读数不需要启动机器人、
重力补偿或软件置零；需要补偿时，再按原方式启动机器人关节状态和 TF。

**终端 1，普通用户：先启动 ROS 转发。**

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 run kl6e_force_sensor_pdo kl6e_pdo_publisher --ros-args \
  -p lowpass_enabled:=true \
  -p lowpass_cutoff_hz:=1.0 \
  -p lowpass_reset_gap_sec:=0.5
```

**终端 2，启动独立 PDO 采集：**

```bash
sudo /home/ymzz/YMbot_ROS2/install/kl6e_force_sensor_pdo/lib/kl6e_force_sensor_pdo/kl6e_pdo_acquirer \
  --master 0 --position 0 --cycle-us 20000 --rate 50 --dc-assign 0x300 \
  --rt-priority 50 --lock-memory 1
```

这个终端不需要 ROS 环境或 DDS 设置。它会每秒显示总线周期、OP、WKC、
原始 systemTime、IPC 发送和丢弃计数。`--dc-assign 0x300` 沿用本次验证的厂家 DC 模式。
新增状态行显示实际优先级、内存锁定、唤醒迟到、主机发送调用间隔和 DC 偏差。
反过来启动也支持：转发未就绪时采集继续，
期间数据直接丢弃。ROS 转发程序用普通用户运行，创建仅该用户和 root 可访问的本地套接字。

**终端 3，启动监视器查看 PDO 原始读数：**

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 run kl6e_force_sensor kl6e_force_monitor --raw-topic /kl6e/wrench_raw
```

在界面选择“原始读数”，话题应显示 `/kl6e/wrench_raw`，对应真正未滤波的六轴数据。
要观察低通后的补偿输入，将监视器参数改为 `--raw-topic /kl6e/wrench` 再启动。
终端 1 和终端 3 的 `ROS_DOMAIN_ID` 必须相同，未指定时默认为 0。
仅看原始值时，其他补偿数据源显示无数据是正常的。

**终端 4，可选：验证读数与频率：**

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 topic info /kl6e/wrench
ros2 topic info /kl6e/wrench_raw
ros2 topic hz /kl6e/wrench
# 上一条按 Ctrl+C 后观察未滤波读数，施力应能变化：
ros2 topic echo /kl6e/wrench_raw --qos-reliability best_effort
```

`Publisher count` 应为 1。所有 ROS 终端使用相同 ROS_DOMAIN_ID。
先确认原始数据随外力变化，再启动原补偿、软件置零、监视器，检查完整链路。
软件置零仍需在停稳无接触状态初始化。建议连续运行并切换几个姿态验证。
20 ms 总线周期允许的输出目标最高为 50 Hz，不能单独将 `--rate` 提高到 100。
后续提高目标频率时，需要同时缩短总线/DC 周期并重新验证设备同步。
频率是目标值，实际以订阅端和诊断计数为准。

旧的 `sudo ... ros2 run ... kl6e_pdo_publisher --ros-args -p master:=0 ...`
单进程命令已不再适用；ROS 程序会提示将硬件参数移至独立采集程序。
停止时在两个终端分别 Ctrl+C；**只有停止采集进程才会释放 EtherCAT 主站**。
只停止 ROS 转发不会停止采集；转发重新启动后恢复接收最新帧。

## 话题、时间和诊断

| 话题 | 含义 |
| --- | --- |
| `/kl6e/wrench` | 默认一阶低通后的六轴，WrenchStamped，N / N·m，sensor_frame，best_effort / keep_last(1) |
| `/kl6e/wrench_raw` | 同一次 PDO 读取的未滤波六轴，时间戳和 frame 与主话题相同 |
| `/kl6e_pdo_publisher/diagnostics` | DiagnosticArray，约 1 Hz |

每个 IPC 数据包带进程会话 ID、采集序号、主机实时和单调时间戳、六轴、
原始 systemTime / systemStatus，以及总线状态。ROS 原样使用采集时的主机时间戳，
不使用转发时间伪装新采样。时间源仍为 `host_pdo_receive`，硬件 ADC 时间未知。
总线交换、IPC 或 ROS 发布频率不等于硬件独立样本更新率。

```bash
ros2 topic echo /kl6e_pdo_publisher/diagnostics
```

| 诊断字段 | 用途 |
| --- | --- |
| `acquisition_session` / `sample_sequence` | 区分采集进程重启，观察采集帧推进 |
| `ipc_sent` / `ipc_drops` | 采集进程成功发送、丢弃次数；含状态心跳 |
| `ipc_received` / `ipc_invalid` / `sequence_gaps` | 转发端接收、协议异常、采集序号缺口 |
| `ipc_age_sec` / `last_sample_age_sec` | 判断采集进程失联、有效样本断流；-1 表示尚无数据 |
| `publish_hz` / `publication_skips` / `stale_samples` | ROS 端实际输出、积压跳过和过期丢弃 |
| `bus_cycles` / `missed_bus_slots` / `max_cycle_lateness_us` | 总线循环进度与抖动 |
| `queue_drops` / `invalid_bus_cycles` / `WC_state` | 总线队列、无效交换和 WKC 完整性 |
| `six_axes_unchanged_sec` / `device_time_unchanged_sec` | 数值和原始设备时间最近变化距今多久 |
| `systemStatus_raw` / `systemTime_raw` | 原始设备字段，不解释未确认的厂家位定义 |
| `lowpass_enabled` / `lowpass_cutoff_hz` | 低通开关和截止频率 |
| `lowpass_alpha` / `lowpass_gap_resets` | 最近滤波系数、长数据间隔触发的重置次数 |
| `timing_available` / `timing_age_sec` | 采集端是否提供时序指标，以及快照距今时间 |
| `scheduler_policy` / `rt_priority` / `pinned_cpu` | 周期线程实际调度策略、优先级和指定 CPU；FIFO 的策略值为 1，CPU=-1 表示未绑定 |
| `memory_locked` / `bus_cycle_us` | 是否成功申请进程内存锁定、总线目标周期 |
| `last_cycle_lateness_us` / `max_cycle_lateness_us` / `late_over_period` | 最近、累计最大唤醒迟到及迟到超过一个周期的次数 |
| `last_send_interval_us` / `max_send_interval_us` / `long_send_intervals` | 主机发送调用间隔及超过 1.5 个目标周期的次数，不是网线抓包时间 |
| `last_cycle_work_us` / `max_cycle_work_us` | 唤醒后到发送调用结束的周期处理耗时 |
| `wake_0_50us` ～ `wake_over_5000us` | 八档唤醒迟到直方图，各档为本会话累计计数；相邻诊断的增量可观察近期分布 |
| `dc_sync_difference_ns` / `max_dc_sync_difference_ns` | IgH DC 监测返回的时钟同步偏差上界；-1 表示尚无有效结果或最近读取失败 |
| `dc_monitor_samples` / `dc_monitor_errors` / `dc_monitor_age_sec` | DC 监测成功数、失败数、最后成功结果距今时间 |
| `host_clock_offset_change_ns` | 系统墙钟相对固定单调时间基准的偏移变化，不是从站 DC 相差 |

超过 0.5 秒没有 IPC 或没有有效发布数据会警告；超过 0.2 秒的样本默认不发布。
在心跳、OP、WKC 和有效样本均正常时，若六轴与原始 systemTime 连续 3 秒完全不变，
报告“疑似设备数据停滞”。非 OP、WKC 不完整和无新样本优先显示，避免旧缓存覆盖总线故障。
这个条件只告警，不自动归零、重启设备或修改主站：静止读数可以重复，
systemTime 的厂家含义未完全确认，不能把这个启发式检测作为硬件新鲜度保证。
OP / 完整 WKC 也不能证明传感器内部测量在更新。

采集通信错误会结束采集进程；转发保持运行并报告异常，方便单独重启采集。
无有效新帧时停止输出，不重复旧值、不发布假零值。

## 参数

采集程序使用普通命令行参数（不是 ROS 参数）：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `--master` / `--position` | 0 / 0 | 主站与从站位置 |
| `--cycle-us` | 20000 | 总线目标周期 µs；启用 DC 时同时作为 SYNC0 周期 |
| `--rate` | 50 | 取样并传递最新数据的目标 Hz，不超过总线频率 |
| `--socket` | /tmp/kl6e_pdo.sock | 本地接收地址，须与转发程序一致 |
| `--startup-timeout` | 10 | 首次有效数据等待秒数 |
| `--dc-assign` | 0 | 默认不配置 DC，非零必须是厂家确认值 |
| `--rt-priority` | 0 | 0 保留原策略；1～99 为周期线程申请 SCHED_FIFO，现场建议从 50 开始 |
| `--cpu` | -1 | -1 不绑定；非负值仅绑定周期线程到指定且允许使用的逻辑 CPU |
| `--lock-memory` | 0 | 1 为独立采集进程申请 MCL_CURRENT/MCL_FUTURE 内存锁定 |

## 同步稳定性改进与启用

2026-11-06 版本将 DC application_time 改为“一次墙钟锚点 + 单调时间实际增量”，
在每轮唤醒后的固定位置更新，避免每周期读取墙钟后直接把校时跳变传入 DC。
ROS 消息仍使用采集时的系统时间，保持与机器人 TF 时间轴一致；两者用途不同。
第一阶段验证时使用 DC AssignActivate=0x300、1 ms 周期、相位 0 和 50 Hz 输出目标。
当前按需求将总线和 DC SYNC0 周期调整为 20 ms；AssignActivate、相位与 50 Hz 输出目标沿用原设置。

`--rt-priority 50` 只提高总线周期线程；IPC、状态打印和 ROS 线程不提高优先级。
`--lock-memory 1` 锁定独立采集进程内存，周期开始前预触碰栈页。
请求调度、CPU 绑定或内存锁定失败会明确报错退出，不会静默退回普通调度继续运行。
这两项需要主机权限/资源额度；现场采集原本通过 sudo 启动。
保持默认不绑定 CPU；若后续测试 CPU 绑定，先检查允许的 CPU 和其他任务布局，再加 `--cpu N`。

DC 监测使用 IgH 的同步监测接口，约每 100 ms 增加一次监测数据报，不读取 SDO。
时序快照约每 20 ms 更新，周期线程用 try_lock 发布，不等待诊断线程。
这些指标用来验证抖动和同步改善，不能将 DC 监测的单个数值当作无故障保证。

第一阶段 IPC 增加时序字段，版本升级到 2。**更新后同时重启采集和 ROS 转发**；
旧转发不能解析新采集数据。新转发可以读旧版采集，但 `timing_available=0`，不代表改进已启用。
停止并重启前先按现有控制流程停止导纳/力控并确认机器人停稳，数据恢复不应自动恢复运动。
启动顺序仍为转发 → 采集 → 监视器 → 补偿 → 软件置零；无需重启主站服务。
第一阶段不加入错误清除、主站重置或自动重试 OP；第二阶段预览见 [运行期故障处理](RUNTIME_RECOVERY.md)。

使用相同机器负载持续验证：检查两条力话题约 50 Hz、施力响应正常，
`rt_priority=50`、`memory_locked=1`、DC 监测有有效结果，再观察同步错误和迟到分布。
源码构建与模拟测试不代表实机 0x001A 已消除。

接口依据：[IgH DC 应用时间与同步监测](https://docs.etherlab.org/ethercat/1.6/doxygen/group__ApplicationInterface.html)、
[Linux 线程调度](https://man7.org/linux/man-pages/man3/pthread_setschedparam.3.html)、
[Linux 内存锁定](https://man7.org/linux/man-pages/man2/mlock.2.html)。

ROS 转发参数仅启动时设置：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `socket_path` | /tmp/kl6e_pdo.sock | 本地接收地址 |
| `wrench_topic` / `frame_id` | /kl6e/wrench / sensor_frame | 输出话题和坐标系 |
| `raw_topic` | /kl6e/wrench_raw | 未滤波对照话题，解析重映射后必须与主话题不同 |
| `lowpass_enabled` | true | 启用六轴一阶低通 |
| `lowpass_cutoff_hz` | 1.0 | 截止频率 Hz，正有限值 |
| `lowpass_reset_gap_sec` | 0.5 | 有效数据间隔超过此值时，从当前测量重新初始化 |
| `max_data_age_sec` | 0.2 | 最大样本年龄 |

## 低通行为

六轴分别执行 `y = (1-alpha)*previous + alpha*input`，
`alpha = 1-exp(-2*pi*cutoff_hz*dt)`。`dt` 使用采集进程传来的主机单调时间间隔，
不使用 ROS 回调到达间隔，也不假设始终达到 50 Hz。
首次样本、超过 0.5 秒的数据间隔或采集进程会话变更时，从当前读数初始化。
无效、过期、重复样本不会更新滤波历史；无新样本时两个话题均不重复发布。
未滤波值和滤波值保留同一采集时间戳及坐标系；滤波有历史滞后，不代表新的硬件采样时刻。
持续外力会保留，不会被自动置零。停滞检测仍使用未滤波的采集值和设备时间。

关闭滤波对照时，重启转发并指定 `-p lowpass_enabled:=false`，两个话题将输出相同六轴值。
更低截止频率更平滑、响应更慢。默认 1 Hz 下，换姿态后等待约 1～2 秒再评价静态残差。
转发重启或滤波参数改变后，重启下游软件置零节点，在停稳无接触状态重新初始化。
仅更新转发端滤波时，已正常运行的 PDO + DC 采集可保持运行；不需要重新申请主站。
滤波不会提高采样率，也不能修复设备测量冻结。

同一个 socket_path 只允许一个转发程序。锁文件由普通用户持有，正常退出移除
套接字，锁文件保留供重启复用；不会覆盖普通文件或其他用户的套接字。
若此前误用 root 启动转发导致地址权限冲突，可以为两端指定新的相同 socket 路径。

PDO 映射仍沿用原生 CSV 工具：Vendor 0x00000666、Product 0x26483052、
Revision 0x00020111；0x1601 / 0x1a00，SM2 LED 输出写 0，未新增硬件置零。
普通 Ubuntu / USB 网卡仍需实测周期抖动，不提供硬实时保证。

## 接入采集及回退

后续静止采集的时间源填写：

```bash
ros2 run ft_sensor_calibration collect_static_samples --ros-args \
  -p wrench_topic:=/kl6e/wrench \
  -p wrench_stamp_source:=host_pdo_receive \
  -p window_sec:=4.0 \
  -p output_dir:=/home/ymzz/YMbot_ROS2/ft_calibration_data_pdo
```

保持原重力补偿参数与话题连接即可，补偿与静态采集默认读取滤波后的 `/kl6e/wrench`。
需要回到原 SDO 时，先停止采集和转发两个程序，再按
[原 SDO 启动步骤](../kl6e_force_sensor/README.STRAT.md)运行。
