# PDO 运行期故障处理：预览版本

本次对应第二项改进：记录运行期故障、有限次数请求重新配置从站，并在恢复后人工放行力话题。
当前正常运行的采集、ROS 转发及控制进程继续使用第一阶段版本；本次只修改源码并在独立目录构建、模拟测试，未切换现场程序。
**当前运行期间不用执行下面的切换命令，也不要执行主 README 中覆盖常规安装目录的构建命令。**

## 故障处理行为

当前总线与 DC SYNC0 周期为 20 ms、六轴输出目标为 50 Hz，使用原 PDO 映射、DC=0x300、低通参数和补偿链。
运行期检测在首次有效样本之后生效，首次启动失败仍由 `--startup-timeout` 控制。

- 短暂失去 OP 或 WKC 不完整：停止无效样本输出，记录 degraded；未超过阈值时不请求重新配置。
- 持续故障或连续没有有效六轴样本达到 `--runtime-timeout`：增加故障编号 `runtime_fault_epoch`，ROS 转发锁定两条力话题。调度长暂停后到达的新样本也不能掩盖中间断流。
- 自动重新配置默认关闭（`--recovery-attempts 0`）。显式设为 1～10 后，每次等待指定间隔，再调用当前已持有主站的 `ecrt_master_reset()` 请求从站重新配置/进入 OP。不会申请第二个主站。
- 重试次数按**本次采集进程整个生命周期**累计，恢复成功后也不补充额度。耗尽后停止重试并报告 ERROR；诊断心跳继续。
- OP、完整 WKC 和有效样本恢复后，需连续满足稳定窗口；两条力话题仍保持锁定，直到人工调用放行服务。重启采集进程或发生 IPC 持续断流同样需要人工放行。
- 接口调用本身失败等致命错误仍明确退出采集进程，不进行无限进程重启。OP/WKC 正常但测量值疑似冻结仍只告警：不能仅凭静止时数值相同就重置设备。

锁定期间不重复发布旧值，也不发布假零值。人工放行后，低通从新测量初始化。
这些操作不执行传感器置零、不修改补偿参数、不调用机器人控制或运动恢复服务。
传感器输出恢复后，控制系统的复位和运动恢复仍需按原流程单独处理。

## 新增采集参数

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `--runtime-timeout` | 0.5 | 运行期持续故障/无有效样本阈值，单位秒；范围 0.05～60，且须大于两个目标采样周期 |
| `--recovery-attempts` | 0 | 重新配置请求总预算；0 禁止自动请求，最大 10 |
| `--recovery-retry-sec` | 5 | 故障确认后首次尝试、相邻尝试之间的等待秒数；最小 1 |
| `--recovery-stable-sec` | 1 | 恢复后连续健康窗口，单位秒；范围 0.05～60 |
| `--event-log` | 不写文件 | 可选的新 JSONL 文件；已存在的文件拒绝覆盖。目录在启动时创建，日志在普通线程写入 |

状态转换通过固定容量队列传给普通线程，周期线程不写文件、不打印、不等待日志。
日志包含单调时间、记录时的系统时间、故障编号、状态、原因、重试次数和返回值；每秒另写状态快照。
磁盘写入失败时停用文件日志，终端和诊断继续；事件队列满时计入 `recovery_event_drops`。

故障期间普通线程每秒调用一次 `ecrt_master_get_slave()`，取得 IgH **缓存**的 AL 错误位和内部 error_flag。
`last_fault_al_error` / `last_fault_master_error` 为最近一次故障期间读取的值，-1 表示未知；
结合 `fault_flags_age_sec` 判断读取时间。这些值不是 AL 错误码 0x0134，也不等于直接读取寄存器或 SDO 的结果。

## 独立构建与测试

预览目录不会替换常规 `build/kl6e_force_sensor_pdo` 和 `install/kl6e_force_sensor_pdo`。
编译使用单任务和较低调度优先级；模拟测试使用临时 socket 和 ROS_DOMAIN_ID=93，不连接 EtherCAT。

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 nice -n 15 colcon --log-base log/pdo_recovery_preview build \
  --base-paths src/kl6e_force_sensor_pdo \
  --build-base build/pdo_recovery_preview \
  --install-base install/pdo_recovery_preview \
  --packages-select kl6e_force_sensor_pdo --executor sequential \
  --cmake-args -DBUILD_TESTING=ON

nice -n 15 colcon --log-base log/pdo_recovery_preview test \
  --build-base build/pdo_recovery_preview \
  --install-base install/pdo_recovery_preview \
  --packages-select kl6e_force_sensor_pdo --executor sequential
```

## 后续选择停机窗口再切换

先按现有控制流程停止导纳/力控、确认机器人停稳，再停止旧采集和旧转发。
无需重启 IgH 服务；不要在旧采集仍占用主站时启动预览采集。
本次 IPC 增加故障字段，版本为 3，必须配套使用预览采集与预览转发。
新转发兼容 v1/v2 数据，但 `recovery_available=0`，不能据此认为新恢复保护已生效；旧转发不能解析 v3。

终端 1，启动预览 ROS 转发：

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source install/pdo_recovery_preview/setup.bash
export ROS_DOMAIN_ID=7
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 run kl6e_force_sensor_pdo kl6e_pdo_publisher --ros-args \
  -p lowpass_enabled:=true -p lowpass_cutoff_hz:=1.0 -p lowpass_reset_gap_sec:=0.5
```

终端 2，启动预览采集。下面先启用故障记录和人工放行，自动重新配置仍关闭：

```bash
sudo /home/ymzz/YMbot_ROS2/install/pdo_recovery_preview/kl6e_force_sensor_pdo/lib/kl6e_force_sensor_pdo/kl6e_pdo_acquirer \
  --master 0 --position 0 --cycle-us 20000 --rate 50 \
  --dc-assign 0x300 --rt-priority 50 --lock-memory 1 \
  --runtime-timeout 0.5 --recovery-attempts 0 \
  --recovery-retry-sec 5 --recovery-stable-sec 1 \
  --event-log /home/ymzz/YMbot_ROS2/ft_diagnostics/pdo_recovery_session_01.jsonl
```

每次使用新的日志文件名。需要验证有限重新配置时，下一次启动把 `--recovery-attempts 0` 改为 `2`；
采集进程最多请求两次，间隔至少 5 秒。稳定性和恢复效果仍需实机验证。

监视器、补偿与软件置零沿用原命令。检查新诊断：

```bash
ros2 topic echo /kl6e_pdo_publisher/diagnostics
```

关注 `recovery_available=1`、`recovery_phase_name`、`runtime_fault_epoch`、`recovery_attempts`、
`last_reset_result`、`healthy_for_sec`、`recovery_output_latched`、`recovery_withheld_samples`。
`recovery_phase_name=recovered` 仅表示采集已稳定恢复，是否放行以 `recovery_output_latched` 为准。

发生故障并稳定恢复后，在已加载相同 ROS 环境、域号的终端人工放行：

```bash
ros2 service call /kl6e_pdo_publisher/resume_after_recovery std_srvs/srv/Trigger '{}'
```

未恢复 OP、WKC 不完整、新样本过期或稳定时间不足时，该服务返回 `success=False`。
成功只释放力话题并重置滤波历史；不会自动重做软件置零或恢复机器人运动。
正常首次启动无需调用此服务。
