# PDO 统一启动与管理

包含机器人、主站、柔顺程序及逐阶段验收的完整流程见
[当前进度、整机启动顺序与测试方案](../../docs/FORCE_CONTROL_TEST_GUIDE.md)。本文负责传感器链路。

本入口使用 README.STRAT.md 下方已确认的 PDO 路径：20 ms 总线/DC 周期、目标 50 Hz，
1 Hz 一阶低通、指定的 document_fit 重力模型、3 秒预热 + 4 秒均值软件置零，以及监视器。
采集和 ROS 转发仍为两个进程，统一入口固定调用当前常规安装的稳定 C++ 可执行文件；不切入恢复预览。
机器人、关节/TF 与 IgH 主站继续由原入口启动。

## 1. 构建新入口，不重编译现用 PDO

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 nice -n 15 colcon --log-base log/force_pipeline_integration build \
  --base-paths src/ft_sensor_calibration src/kl6e_force_sensor src/basic_control \
  --build-base build/force_pipeline_integration \
  --install-base install/force_pipeline_integration \
  --packages-select ft_sensor_calibration kl6e_force_sensor basic_control \
  --executor sequential --symlink-install
source install/force_pipeline_integration/setup.bash
```

仅构建三个 Python 包，现用 `kl6e_force_sensor_pdo` 二进制不替换。脚本会自动加载这份 overlay。
其他终端调用新增服务或父 launch 前，也先加载上述三个 setup 文件。

## 2. 首次配置普通用户采集权限

以前只有采集程序使用 sudo；统一入口让采集、处理和监视器都以普通用户运行。
需要一次性配置 `/dev/EtherCAT0` 的设备组、udev 规则，以及当前用户的实时调度和锁内存额度：

```bash
sudo bash /home/ymzz/YMbot_ROS2/src/kl6e_force_sensor/scripts/configure_pdo_access.sh ymzz 0
```

脚本创建 `kl6e-ethercat` 组，用户额度为 rtprio=50、memlock=unlimited，已有同名配置先备份。
脚本不会启动、停止或重启主站，也不操作机器人。**需要在合适时机退出桌面会话并重新登录**，
再启动新的终端，组成员和 PAM 额度才能生效。不能只用 source setup 代替重新登录。
只有这次配置使用 sudo，日常启动脚本用普通用户运行。
配置文件为 `/etc/udev/rules.d/99-kl6e-master-0.rules` 和 `/etc/security/limits.d/95-kl6e-ymzz.conf`。
需要撤销时恢复对应备份；若是首次新增则删除这两个配置文件并重新登录，组成员按实际需求另行移除。

## 3. 日常启动

机器人已启动后，按原方式手动启动 IgH 主站。首次切换统一入口前，通过原终端停止旧的独立
采集、转发、补偿和软件置零，确认导纳/力控已停止、机器人停稳。统一入口不会接管旧进程。

只需一个终端：

```bash
# 本轮同机柔顺试验：机器人、传感器和命令终端均先加载此环境
source /home/ymzz/YMbot_ROS2/scripts/force_control_env.bash

# 启动主站
sudo ip link set enx6c1ff757fe6d up
sudo /usr/local/sbin/ethercatctl start
sudo udevadm trigger
sudo udevadm settle

#启动脚本
bash /home/ymzz/YMbot_ROS2/src/kl6e_force_sensor/scripts/start_force_stack.sh
```

脚本加载 ROS、常规工作区及整合 overlay；未设置 ROS_DOMAIN_ID 时沿用本项目 PDO 流程的 7。
机器人必须使用相同域号。若已设置其他域号，脚本保留该值。DDS 统一使用 UDPv4。
本轮同机柔顺试验的公共环境还会固定回环接口 `127.0.0.1`，其 XML 配置由所有子进程继承。
若已发生网络地址变化、echo 收不到消息，按完整指南结束旧流程并统一环境后重启；仅在新终端 source 不会更新旧进程。

也可在已加载环境的普通终端直接调用：

```bash
ros2 launch kl6e_force_sensor force_pipeline.launch.py
# 无界面模式：
ros2 launch kl6e_force_sensor force_pipeline.launch.py enable_monitor:=false
```

直接调用 launch 时继承当前 ROS_DOMAIN_ID，不默认改成 7。
启动顺序为：检查已有实例 → 打开监视器 → 等待手动主站及权限 → 启动转发并等待 IPC →
启动补偿、软件置零和采集。采集不需要先处于 OP；主站能发现从站后由原采集程序配置并进入 OP。
补偿等待有效 TF，置零从连续有效补偿数据开始计时，停稳无接触时通常约 7 秒完成。
主站或权限未就绪时界面显示等待原因。原始数值来自 `/kl6e/wrench_raw`。
当前配置加载 2026-11-12 的新标定，安装检查使用更新后 URDF 的固定旋转，而非旧单位旋转。
界面原始读数保持传感器测量轴原值；aligned、补偿后、置零和对比保持当前 TF `sensor_frame`
轴向，不再在界面追加标定旋转。CSV 保留话题原值及原轴向，比较只使用同时间戳、同帧数据。
新增“补偿前（低通滤波）”独立查看模式，顶部显示所选标定及拟合误差/待验证状态。
重启加载步骤见 [新标定可视化](../../docs/FT_LATEST_CALIBRATION_MONITOR.md)。

## 4. 监视器控制与其他程序接口

界面提供“启用/关闭软件置零”和“重新置零”，服务调用异步执行。
关闭软件置零后停止最终置零话题，上游原始、滤波和补偿数据继续运行；界面若正在查看置零结果，
自动转到补偿结果。重新置零会启用该功能，清除旧均值和采样窗口，只采集触发后的新数据。
完成前不发布假零值；稳定后保存新的均值，持续外力仍被保留。

```bash
# 关闭：
ros2 service call /ft_wrench_software_zero/set_enabled std_srvs/srv/SetBool '{data: false}'
# 启用（已启用时保持当前均值，重复请求不会触发重新学习）：
ros2 service call /ft_wrench_software_zero/set_enabled std_srvs/srv/SetBool '{data: true}'
# 启用并重新学习：
ros2 service call /ft_wrench_software_zero/restart std_srvs/srv/Trigger '{}'
# 当前阶段、均值、样本数、输入年龄和审计文件：
ros2 service call /ft_wrench_software_zero/status std_srvs/srv/Trigger '{}'
# 整体状态：
ros2 service call /ft_force_pipeline/status std_srvs/srv/Trigger '{}'
```

启停/重新置零服务的 `success=True` 表示请求已接受。就绪须看 `phase=ready`、`input_fresh=true` 和实际新消息。
状态话题为 `/ft_wrench_software_zero/zero_info`、`/ft_force_pipeline/state`，均提供 JSON，支持晚加入订阅。
软件置零状态含 `instance_id`、`generation`、`activation_timestamp_ns`；界面在零偏更换时清除该分支旧曲线，
其他分支和已经写出的 CSV 保留。CSV 跨越多次置零时，可按审计文件的时间和代次区分。
单独手工运行软件置零、补偿、监视器的旧入口仍可使用。只要加载整合 overlay，新增接口同样可用。
这些接口不执行硬件置零、不更改重力模型，也不恢复机器人运动。

## 5. 嵌入机器人启动

`two_arm_chajie.launch.py` 增加可选参数，默认不启用传感器：

```bash
export ROS_DOMAIN_ID=7
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 launch basic_control two_arm_chajie.launch.py enable_force_sensor:=true
# 同时关闭传感器界面：
ros2 launch basic_control two_arm_chajie.launch.py enable_force_sensor:=true force_sensor_monitor:=false
```

机器人 launch 启动后可再手动启动主站，传感器管理器会等待。机器人初始化/夹爪动作完成且停稳后，
再通过界面重新置零；首次自动均值不能替代操作人员对“停稳、无接触”的确认。
其他父 launch 用 `IncludeLaunchDescription` 包含 `force_pipeline.launch.py`，可传入
`config_file` 和 `enable_monitor`。同一主站只保留一个入口，避免同时独立启动和父 launch 重复包含。

## 配置、文件与退出

统一参数在 `config/force_pipeline.yaml`。标定路径明确指定，程序不自动选择“最新文件”。
更换稳定 C++ 程序时先审查版本，再显式更新 `acquirer_sha256` / `publisher_sha256`；
不匹配时拒绝启动，防止构建操作无意切入恢复预览。

每次运行生成 `ft_pipeline_runs/session_时间_PID/`：

- `manifest.json`：完整配置、命令、域号、C++ 程序路径及哈希。
- `acquirer.log`、`publisher.log`、`gravity.log`、`zero.log`、`monitor.log`：分进程日志。
- `events.jsonl`、`status.json`：状态变化和最近进程状态。

软件置零均值保存在原 `ft_software_zero_data/`；按需记录的界面 CSV 保存在 `ft_monitor_data/`。
补偿节点的可选零偏更新记录仍保存到原 `ft_bias_updates/`。
管理器运行锁在用户运行目录，IPC 沿用 `/tmp/kl6e_pdo.sock`。不删除他人的 socket 或运行锁；
锁文件可以保留，文件存在本身不代表进程仍在运行。

关闭监视器只退出界面。终端 Ctrl+C 或父 launch 退出时，管理器向自己创建的进程组发送正常退出信号，
给 CSV 收尾时间，再对未退出子进程逐步升级信号；释放自己的运行锁，不调用全局 pkill、不停止 IgH 服务。
核心子进程意外退出时停止本次其他核心进程并保留故障状态及界面；不无限重启采集，也不退出整个机器人父 launch。
`ready` 需各路数据新鲜且软件置零完成；`running_zero_disabled` 表示上游正常、最终置零话题关闭。

## 实施状态

本次只构建整合 overlay，不替换稳定 PDO 二进制，不自动执行系统权限配置、不重启实机进程。
先完成一次性权限配置并重新登录，再选择合适时机切换。源码修改前备份和反向补丁保存在
工作区 `ft_pipeline_backups/`，不包含标定/采集数据或整个构建目录。
备份目录另有 `stable_binaries/`，保存当前两份稳定 C++ 程序的独立副本，供以后误覆盖安装程序时核对恢复。
