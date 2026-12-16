# 左臂 TCP 六轴柔顺保护（x_axis_admittance）

整机启动顺序、当前未完成项和逐阶段验收见
[当前进度、整机启动顺序与测试方案](../../docs/FORCE_CONTROL_TEST_GUIDE.md)。

由工作区根目录的 `class+CartesianForceSafetyController_.py` 参考代码适配。
该文件现在可直接启动 ROS 2 节点；可复用控制器位于
`basic_control/cartesian_force_safety_core.py`，ROS 接口位于 `basic_control/cartesian_force_safety.py`。
现有 `x_axis_admittance` 入口已改为六轴柔顺保护，节点名和 start/stop/reset 服务名沿用原接口。

2026-11-07 本轮按压故障、抖动修复、IK 坐标转换、参数解释和未完成验收项，见
[稳定性与参数复核](../../docs/FORCE_CONTROL_STABILITY_REVIEW.md)。

本节点对**名义 TCP 目标**叠加六维柔顺修正，超过软阈值后产生修正；刚度大于零时，卸力后弹簧将修正量拉回零。
默认名义目标是 start 时的当前左 TCP，也可接收连续的 `PoseStamped` 名义目标。
当前实机 YAML 的两项刚度均为零，卸力后速度由阻尼衰减，保留已累积修正。停止、复位和启动本身均不发送归位目标。

## cartesian_force_safety_demo.py 实机入口

工作区根目录的 `cartesian_force_safety_demo.py` 和 Downloads 中的同名文件现在默认进入实机模式。
入口自动定位 `YMbot_ROS2` 源码，加载 `cfg/x_axis_admittance_real_test.yaml`，复用本节点、
TF 换算、IK 和轨迹停止流程。实机模式不使用离线示例中的固定 TCP、模拟力或 FTS300 映射。
无外部目标时，名义目标取本轮 start 时的实际左 TCP。

在已激活机器人 Python 环境并 source ROS / 工作区的终端运行：

```bash
conda activate lerobot
source /opt/ros/jazzy/setup.bash
source /home/ymzz/YMbot_ROS2/install/setup.bash
export ROS_DOMAIN_ID=7
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
python /home/ymzz/Downloads/cartesian_force_safety_demo.py --preview
```

`--preview` 读取真实输入、计算虚拟目标，并始终覆盖为 `enable_motion=false`。
结束预览进程后，用同一份参数准备实机执行：

```bash
python /home/ymzz/Downloads/cartesian_force_safety_demo.py
```

当前安装了 Pinocchio / CasADi 的环境是 `lerobot`。若从 Conda `base` 启动后出现
`No module named 'pinocchio'`，先退出旧进程，再按上述步骤切换环境并重启。
也可在 source 后明确指定解释器，避免终端仍使用 `base` 的 Python：

```bash
/home/ymzz/anaconda3/envs/lerobot/bin/python /home/ymzz/Downloads/cartesian_force_safety_demo.py
```

启用运动时，程序在创建机械臂 action 客户端和 start 服务前检查实际 IK 模块的依赖，
缺少依赖会立即报出当前 Python 路径及切换环境提示；此检查不构建 IK 模型或发送机器人命令。
只读预览跳过该检查。启动日志和 status 的 `instance.python_executable` 可用于核对运行环境。

柔顺控制的 IK 使用 `rotation_cost=chordal`：以旋转矩阵差的半平方和代替优化目标中的
`log3` 平方，避免姿态几乎重合时 `log3` 自动微分出现 NaN。小角度下两者均近似角度平方，
力控规划器的旋转权重为 500；记录中的约 3.5 mm 平移目标在旧权重 50 下会产生约 0.00172 rad
姿态残差，超过当时的 0.001 rad 验收门槛。增加旋转权重后通过该历史案例；当前实机容差见下文参数说明。
此选择由柔顺控制规划器设置，其他 waypoint IK 调用默认沿用 `log3`。
IK 包在本工作区使用普通安装副本；修改后需更新安装并退出旧柔顺进程再重启：

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
colcon build --packages-select ik_solver_pkg
source install/setup.bash
```

默认真机 YAML 的运动接口已启用，但仍需单独调用 `/x_axis_admittance/start` 才进入初始化和控制；
入口不会自动调用服务、置零、发送轨迹或重启驱动。不要同时保留其他同名导纳进程。
该参数文件使用 `enforce_timing_limits=false`、50 N / 50 N·m 硬阈值；力输出和导纳名义计算配置为 50 Hz，轨迹时长为 0.15 s，统一传感器入口的低通截止频率为 5 Hz。
平移限幅为每轴 25 mm、25 mm/s；旋转限幅为每轴 2.5°、5°/s，总活动范围为 50 mm / 5°。
目标/反馈分离保护为 25 mm / 约 2.86°，单关节步长为 0.12 rad、关节段速度为 1.0 rad/s。
FK/TF 与 IK 目标容差保持为 1 mm / 0.01 rad（约 0.573°）；运动保持门槛独立为 0.2 mm / 0.1°。
关节轨迹路径及终点位置容差显式设为 `joint_action_tolerance_rad=0.03`（约 1.72°）。
这些值在实机 YAML 中显式覆盖默认值；历史故障记录保留当时参数，修改后需停止并重启导纳程序。
最新试验配置按“顺着外力退让”设置响应符号 +1，并将平移触发门槛降为每轴 0.8 N（0.5 N 阈值加 0.3 N 死区）。
先预览核对空载波动和物理方向；首次实机加载和停止检查见后文。

可用 `--workspace /path/to/YMbot_ROS2` 指定工作区、`--config /path/to/params.yaml` 更换参数文件，
标准参数覆盖接在 `--ros-args` 后。例如 `--ros-args -p use_target_topic:=true`。
未设置 ROS 环境时，入口补充 `ROS_DOMAIN_ID=7`、`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`；
已设置的环境变量保持原值。

原离线演示仍可运行，不连接 ROS 或机器人：

```bash
python cartesian_force_safety_demo.py --mode demo
python cartesian_force_safety_demo.py --mode constant --force-torque 8 0 0 0 0 0
```

## 接口和坐标

| 项目 | 接口/含义 |
| --- | --- |
| 力输入 | `/kl6e/wrench_compensated_zeroed`，`geometry_msgs/msg/WrenchStamped` |
| 输入坐标 | 补偿、置零后的 `sensor_frame`，力矩原点为传感器原点 |
| TCP / 基座 | `left_gripper_link` / `base_link` |
| 关节反馈 | `/joint_states`，按名称收齐现有 20 轴 |
| 可选名义目标 | `/x_axis_admittance/input_tcp`，`geometry_msgs/msg/PoseStamped`，必须带新鲜时间戳、使用 `base_link` |
| 观察输出 | `/x_axis_admittance/target_tcp`，修正后位姿，仅供诊断 |
| 状态输出 | `/x_axis_admittance/status`，`std_msgs/msg/String`，JSON |
| 服务 | `/x_axis_admittance/start`、`stop`、`reset`，均为 `std_srvs/srv/Trigger` |
| 真机执行 | `/left_arm_controller/follow_joint_trajectory`，仅左臂 7 轴 |

补偿输出已经按 TF 传感器轴表达，**不重复应用 FTS300 轴映射、X/Z 翻转或标定 Q**。
按力采集时刻查询基座到传感器、基座到 TCP 的 TF，将力矩换算到 TCP：

```text
F_B     = R_BS F_S
tau_B,T = R_BS tau_S + (p_BS - p_BT) × F_B
```

修正量和软阈值均沿基座轴表达，计算如下：

```text
active_i = abs(wrench_i) > threshold_i + deadband_i
excess_i = sign(wrench_i) * (abs(wrench_i) - threshold_i)  # 非 active 轴为 0
accel_i  = response_sign * inv_mass_i * excess_i - damping_i * velocity_i - stiffness_i * offset_i
p_out    = p_nominal + offset_xyz
R_out    = Exp(offset_rotation) R_nominal
```

工程补偿力的正负方向与参考采集程序未必相同。`force_response_sign`、`torque_response_sign`
控制核的缺省值为 `-1.0`，当前实机 YAML 覆盖为 `+1.0`，按用户要求顺着测得外力/力矩退让；
它们决定运动响应方向，不能用于代替传感器坐标标定。
先通过预览和现场低速试验核对施力、卸载方向，才能确定真机参数。
使用隐式积分处理阻尼、弹簧；达到位移修正上限时清除向外速度，避免积分饱和。

## 只读预览

沿用已经启动的机器人、力传感器、重力补偿和软件置零链。工作区根目录运行：

```bash
conda activate lerobot
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=7
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

python 'class+CartesianForceSafetyController_.py' --ros-args \
  --params-file src/basic_control/cfg/x_axis_admittance_preview.yaml \
  -p enable_motion:=false
```

原启动命令 `python src/basic_control/basic_control/x_axis_admittance.py` 也会运行六轴保护，参数相同。
默认 `enable_motion=false`，不加载 IK、不创建机械臂 action 客户端或夹爪命令发布器。
更新源码不会改变已运行的 Python 进程。先在原终端退出旧版，再启动新版，同时只保留一个实例；
新版完整 status 的 `instance.status_schema_version=3`，并包含六维 `correction_m_rad`。
保持传感器无外力，在另一个相同 ROS 环境的终端启动本轮预览：

```bash
ros2 service call /x_axis_admittance/start std_srvs/srv/Trigger '{}'
```

再单独在一个终端观察：

```bash
ros2 topic echo /x_axis_admittance/status --field data --full-length
```

先确认 `mode=read_only_preview`、`motion_goal_count=0`。`correction_m_rad` 为六维修正量，
`velocity_m_s_rad_s` 为六维虚拟速度；前三项为米或米/秒，后三项为弧度或弧度/秒。
`wrench_N_Nm` 保留传感器原点输入，`tcp_wrench_base_N_Nm` 才是换算后的 TCP 基座轴力/力矩。
修正后的姿态也会发布到 `target_tcp`。预览使用虚拟 TCP 反馈，不能代表真实跟踪能力。
力矩换点始终采用真实机器人在采集时刻的 TF，避免用虚拟预览位姿改变真实测量的力臂。

停止、故障复位分别执行：

```bash
ros2 service call /x_axis_admittance/stop std_srvs/srv/Trigger '{}'
```

```bash
ros2 service call /x_axis_admittance/reset std_srvs/srv/Trigger '{}'
```

reset 后再显式 start，新一轮从当前 TCP 建立参考。每次 start 要求力合量不超过
`force_deadband_n`、力矩合量不超过 `torque_deadband_nm`，以及反馈、TF、时间戳全部有效。
实机模式在 IK 预热完成后还会复查一次无外力条件。首次服务检查拒绝时仍处于 `observing`；
预热后复查失败则进入锁存 `fault`，即使后来力值降低也需在停止确认后 reset，再 start。
reset 保留已经预热好的规划器，重试时可复用。加载后若躯干/颈部位置改变，仍会重新初始化模型。
新版错误提示同时给出检查阶段、当时的合力/合力矩模长及门限；当前 status 中的力是实时值，
可能已不同于触发故障时的值。
服务入口的检查标注 `start request`，预热结束后的检查标注 `IK initialization readiness`。
例如 `|F|=0.31 N (limit 0.3 N)` 表示触发检查时合力超限；卸载后实时读数降低，故障原因仍保留
原触发数值。`fault` 恢复时先确认 `stop_confirmed=true`，再分别执行：

```bash
ros2 service call /x_axis_admittance/reset std_srvs/srv/Trigger '{}'
```

保持无外力，复位成功后再执行：

```bash
ros2 service call /x_axis_admittance/start std_srvs/srv/Trigger '{}'
```

首次服务检查拒绝后仍为 `observing`，满足无外力条件后可直接重试 start。

预览需要放宽时序时，仍可在主参数文件后叠加
`cfg/x_axis_admittance_preview_relaxed.yaml`：它仅将数据年龄放宽到 300 ms、
时间戳跨度到 120 ms、积分间隔到 250 ms，并显式关闭运动。这些值仅用于虚拟观察。

## 参数与执行

完整初值在 `cfg/x_axis_admittance_preview.yaml` 和 `CartesianSafetyConfig` 中。
这些是观察用初值，尚未经过当前机器人的执行验证。

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `force_threshold_n` / `torque_threshold_nm` | 三轴 2 N / 0.2 N·m | TCP 基座轴软阈值 |
| `force_deadband_n` / `torque_deadband_nm` | 0.3 N / 0.03 N·m | 软阈值附加死区及 start 的无外力条件 |
| `force_inv_mass` / `torque_inv_inertia` | 0.1 / 1.0 | 超阈值力/力矩到加速度的系数 |
| `force_damping` / `torque_damping` | 5 / 5 | 归一化阻尼系数，单位 1/s |
| `force_stiffness` / `torque_stiffness` | 10 / 10 | 归一化弹簧系数，单位 1/s²，可设 0 |
| `max_speed_m_s` / `max_angular_speed_rad_s` | 0.001 / 0.01 | 每轴修正速度上限 |
| `max_correction_m` / `max_correction_rad` | 0.01 / 0.05 | 每轴修正量上限 |
| `max_displacement_m` / `max_orientation_displacement_rad` | 0.02 / 0.15 | 反馈、目标和路径相对启动 TCP 的平移范数/旋转角范围 |
| `max_command_lead_m` / `max_command_angle_rad` | 0.002 / 0.03 | 修正后目标相对当前反馈的最大位置/姿态误差 |
| `force_limits_n` / `torque_limits_nm` | `[0,0,0]` / `[0,0,0]` | 未配置硬阈值，仅预览允许 |
| `enforce_timing_limits` | `true` | 是否执行本节点的时间预算检查；真机测试文件按用户要求设为 `false` |

两组硬阈值都必须是三个有限正数，并且每项大于对应软阈值加死区，才允许 `enable_motion=true`。
同一组硬阈值同时检查**传感器轴原始输入**和**TCP 基座轴换算结果**，任何分量绝对值达到
阈值即锁存故障、清零柔顺状态、取消在途轨迹。故障后的修正结果严格保持当前 TCP，
不会像参考片段一样在硬停止后继续叠加之前的修正量。
这是进程内的轨迹停止请求；不等同于硬件急停，也不控制夹爪的停止。

需要连续跟随外部名义目标时，启动参数增加 `-p use_target_topic:=true`。
外部程序必须在 start 前发布有效目标；限时模式要求运行期间持续发布，目标过期或断流会停止，
默认目标年龄上限为 150 ms。关闭时间限制后不检查目标年龄；时间戳倒退、错误坐标和无效位姿仍会停止。
外部目标也受启动点范围、目标相对反馈的误差限制和 IK 关节速度限制约束；
名义目标跳变不会由本节点自动规划成长距离轨迹。

运动执行复用现有单轴导纳的左臂 IK、关节短段 action、取消确认和输入看门狗；
路径检查改为六轴笛卡尔活动范围，允许修正姿态，继续检查模型 FK、关节限位、自碰撞和奇异性。
右臂、躯干、颈部只参与反馈及漂移检查，不发送新目标。真机运行时需独占左臂控制器，
不能同时运行单轴导纳或仍在发左臂轨迹的遥操作、抓取程序。
默认采集/控制核目标频率 50 Hz；实际轨迹更新频率由现有 IK 耗时决定。
运动模式在 IK 线程忙或轨迹等待接收时暂停柔顺积分，状态为 `waiting_for_ik=true`；
继续检查传感器/TCP 硬阈值、工作范围和目标/反馈分离，等待期间不累加尚不能执行的新修正。
受力时进入保持容差，让已验证的短轨迹正常完成；明确 stop/fault 仍取消在途目标。
当前实机文件另启用 `hold_on_release`，确认六轴低载后才执行取消/反馈保持，
详见[卸载后保持当前位置](../../docs/ADMITTANCE_RELEASE_HOLD.md)。
取消等待也暂停积分/下发，并在有效观测上继续执行上述保护。
`action_execution` 报告取消等待和耗时，`fault_wrench_input` 锁存输入故障的原始触发数值，避免被后续输入覆盖。
管线恢复后从下一批新输入继续，关闭时间限制时仍只推进一个名义积分步，不补算积压时间。
默认限时模式的数据年龄为 150 ms、时间戳跨度 60 ms、IK 预算 80 ms，轨迹短段为 60 ms；
预览沿用单轴节点的分组时间检查，运动执行要求所有源同步。
上游滤波、通讯、IK 和执行均会影响卸载及停止响应，模型碰撞检查不包含现场物体。

运动模式从有限关节缓存中选取双臂 TF 均已覆盖的最新样本，再按该关节样本的时间查询
左右 TCP，用于控制、IK 和 FK/TF 校验。这样不会把新关节值与延迟一帧的“最新 TF”混用。
尚无可配对样本时等待后续 TF；限时模式原有的数据年龄、跨度和初始化看门狗继续生效。
力旋转及 TCP 力矩换点仍使用力采集时间，与关节反馈的时间对齐分别处理。
status 的 `sample_timing.joint_tf_alignment_lag_sec` 表示所选样本相对最新关节数据的延迟；
重复选中同一批关节数据时，关闭时间限制的模式仍会等待新输入，不会反复积分。
若报 `URDF FK and feedback TF disagree`，新版同时显示左右臂标识、位置/角度误差、
门限及关节/TF 时间戳；当前实机配置门限为 0.5 mm / 0.005 rad。

`IK joint step too large` 现在包含超限关节、候选步长和上限。六轴规划器先尝试完整柔顺目标；
若求解后超过关节步长或段速度限制，就从当前反馈位姿向原目标取 1/2、1/4 等中间位姿重新解 IK，
含完整目标在内最多六次。位置线性插值、姿态沿旋转最短路径插值，关节角不做直接截断。
每个候选仍执行模型一致性、关节/速度、路径碰撞、工作空间、IK 残差和奇异性检查；
这些其他检查失败时仍停止，不通过缩小目标绕开错误。原始目标越出活动范围也仍被拒绝。
找不到高于保持容差的有效中间目标时仍故障，避免无限尝试或反复发送不动的目标。
`ik_diagnostics.requested_target_base_pose` 保留完整目标，`target_base_pose` 是本次实际检查的中间目标，
`target_subdivision.fraction` 和 `attempts` 记录缩短比例与求解结果。`target_tcp` 话题仍表示完整柔顺目标。
下发前还会按最新反馈复查关节步长；超限则丢弃过时结果，保留原目标等待新数据重算。
这项修改需要退出并重新运行导纳 Python 进程，reset 不重新加载代码。

`Cartesian command/feedback separation exceeded` 表示候选目标与反馈的三维距离超过
`max_command_lead_m`，当前实机测试文件为 **25 mm**；角度分离门限为 **2°（约 0.03490659 rad）**。
距离门限使用三轴合量，与每轴修正上限不同。多轴修正、反馈滞后或外力推动 TCP 都可能触发。
报错包含当时的距离/角度与门限，status 的 `tracking_snapshot` 保留触发计算帧的
候选目标、反馈位置、三轴差值、柔顺修正、TCP 力/力矩以及是否正在等待 IK。
故障会清零核心的修正和速度；`tracking_snapshot.correction_m_rad` 保留清零前的值，
成功 reset 或新一轮 start 才清除旧快照。`last_ik_duration_sec` 仍表示最近一次已提交规划的耗时。

安装入口和 launch（不需要重新构建其他包）：

```bash
colcon build --packages-select basic_control
source install/setup.bash
ros2 launch basic_control x_axis_admittance.launch.py
```

launch 默认预览。真机配置使用自己核定的 YAML，再显式传入
`params_file:=/absolute/path/to/config.yaml enable_motion:=true`；仍需显式调用 start。

### 关闭时间限制

按用户要求，`cfg/x_axis_admittance_real_test.yaml` 已设为 `enforce_timing_limits: false`。
其他参数文件仍默认启用时间检查。也可在启动命令末尾显式覆盖：

```bash
-p enforce_timing_limits:=false
```

关闭后，本节点不再因以下预算超限锁存故障：

- 力、关节、TF、外部名义目标的数据年龄和未来时间偏差。
- 关节间及力/关节/TF 间的时间戳跨度。
- 导纳计算间隔、IK 初始化及规划耗时。
- 轨迹 action 受理、取消确认超时；发送目标时也不额外附加原来的 200 ms 到位宽限。

导纳按 `1/rate_hz` 的固定步长计算。每次推进都要求力和完整 20 轴关节反馈的采集时间戳
相对上一次推进全部更新；没有更新时 `waiting_for_new_samples=true`，不重复积分或规划。
IK 返回时也要求输入相对规划起点有更新，否则丢弃结果。停稳确认仍要求新的左臂关节反馈，
不会仅凭缓存位置相同就确认停止。

`status.enforce_timing_limits=false`、`sample_timing.limits_enforced=false` 明示该模式。
年龄、跨度以及 `motion_timing_ok` 继续按原阈值报告，但超出不再阻止执行。
已经变旧但时间戳持续递增的数据也会被接受，暂停不再自动升级为超时故障。
零时间戳、时间戳倒退、无效数值、力/力矩超限、空间范围和控制权冲突检查继续生效；
力仍使用采集时刻的 TF，没有改为最新 TF 回退。

控制频率、轨迹短段时长、停稳观察时长和退出时取消回调的等待窗口继续保留。
上游 PDO、补偿/置零节点、TF 历史缓存和底层轨迹控制器各自的时间规则没有改变。
这次只修改了本节点的超时行为，没有执行任何真机运动或更改其他正在运行的节点。

### 左臂控制权冲突

`remove other left trajectory publishers/action goals` 与时间限制无关。
新报错会附带 `/left_arm_controller/joint_trajectory` 的发布节点，或外部活动 action 的 UUID/状态。
即使发布节点暂时没有发消息，只要其轨迹发布端点仍在，也会拒绝 start。

在实际 ROS 终端执行以下只读命令，查看 `Publisher count` 和各发布者的 `Node name`：

```bash
ros2 topic info /left_arm_controller/joint_trajectory --verbose
```

在其原启动终端停止对应的上游指令节点，保留机器人驱动、控制器、TF 和力输入链。
若冲突来自 action，先让发起它的客户端正常结束或取消自己的目标；本节点不取消其他客户端的目标。
控制权释放后再 start。该互斥检查不会因关闭时间限制而跳过。

## 首次真机测试

专用文件为 [`cfg/x_axis_admittance_real_test.yaml`](cfg/x_axis_admittance_real_test.yaml)。
按用户提供的数值，三轴硬阈值分别设为 **50 N、50 N·m**。它们是程序比较用的阈值，
本次未独立验证其是否符合传感器、工具和机械臂规格，不能当作首次试验要达到的载荷。
当前实机文件每平移轴修正速度为 25 mm/s、总修正幅度为 25 mm，10 Hz 下每个有效积分步最多修正 2.5 mm；
相对启动 TCP 的平移范数上限为 50 mm。单关节步长为 0.12 rad，关节段速度为 1.0 rad/s；
轨迹时长为 0.3 s，关节路径及终点容差均为 0.02 rad。更长的轨迹时长不保证消除跟踪超限或达到修正速度上限。
扩大后的实机效果待连续记录验证，参数修改不会清除控制器遗留的 CANCELING 目标。
旋转为每轴 5°/s、累计 2.5°，三轴合转角最大约 4.33°，总转角保护为 5°。
目标/反馈分离保护为 25 mm / 2°，与上述活动幅度分别检查。
IK 位置/姿态容差为 0.5 mm / 0.005 rad，也用于 FK/TF 一致性及保持判断。
路径采样保留九点，单关节采样间隔最多 0.015 rad；需结合检查耗时及实际轨迹进一步验证。

1. 沿用已运行的机器人和 PDO → 重力补偿 → 软件置零链。退出旧预览及仍在向左臂发送轨迹的
   遥操作、抓取程序。选择周围有足够余量的当前姿态，保证底层急停可用，末端无外部加载。
   实际 TCP 和工具必须对应本文件的 `left_gripper_link` 及当前模型。
2. 先用下面的真机参数做只读预览，核对每个加载方向的 `tcp_wrench_base_N_Nm` 与
   `correction_m_rad`。当前实机文件使用 +1 响应；须确认测得的力/力矩方向符合真实加载方向。
   预览检查结束后调用 stop，再退出进程。

   ```bash
   conda activate lerobot
   cd /home/ymzz/YMbot_ROS2
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   export ROS_DOMAIN_ID=7
   export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

   python src/basic_control/basic_control/x_axis_admittance.py --ros-args \
     --params-file src/basic_control/cfg/x_axis_admittance_real_test.yaml \
     -p enable_motion:=false
   ```

   预览也需在另一终端调用前面的 start 服务。检查 `last_observation_error`，并观察真实数据年龄和跨度。
   当前真机文件关闭了时间限制，`sample_timing.motion_timing_ok=false` 仅作诊断；
   如需恢复严格检查，用 `-p enforce_timing_limits:=true`，此时必须先解决时序错误。
   该开关与 `enable_motion` 分别控制时间检查和运动，不能用预览时序覆盖文件替代。
3. 使用同一个能加载 Pinocchio/CasADi 的 Python 环境，改为以下命令。
   源码方式无需构建新入口，也避免已安装 `ros2 run` 脚本的系统 Python 缺少 IK 依赖。

   ```bash
   python src/basic_control/basic_control/x_axis_admittance.py --ros-args \
     --params-file src/basic_control/cfg/x_axis_admittance_real_test.yaml \
     -p enable_motion:=true
   ```

   此时只建立运动接口，尚未开始跟随。在另一个相同 ROS 环境的终端持续看状态：

   ```bash
   ros2 topic echo /x_axis_admittance/status --field data --full-length
   ```

4. 保持无外力，在第三个终端单独调用 start：

   ```bash
   ros2 service call /x_axis_admittance/start std_srvs/srv/Trigger '{}'
   ```

   响应 `success=true` 只表示开始初始化。先等 `arming` 变为 `running`；首次 IK 初始化
   可能需要数十秒，当前配置不限制初始化耗时，此时保持机器人静止且无外力。
   进入 running 后，无加载时修正应接近零、实物无明显持续运动；理想静止反馈下为 `core_state=holding`。
   真实反馈偏离参考时可能产生维持位姿的纠偏目标，不能只用 `motion_goal_count` 判断是否运动。
   如果初始化或时序检查失败，按 `reason` 处理，保持停止，不绕过检查重试施力。
5. 使用可控、柔顺的小载荷，先沿一个平移方向短暂加载，再卸载；逐轴验证后再做力矩加载。
   当前实机文件的平移响应门槛为对应分量绝对值 **大于 0.8 N**，旋转为 **大于 0.23 N·m**。
   这是采集时刻换算后的 **TCP 基座轴分量**，不能直接用 sensor_frame 的单个读数代替。
   首次只略过软门槛，不追求最大修正，不做接近 50 的实物过载测试。
   由现场操作者控制加载并观察力是否减小，避免用身体限制末端的运动；若运动增加接触力，
   立即停止，必要时使用底层急停。停稳后再重新确定响应符号。

   观察 `motion_goal_count`、`actual_displacement_m`、`actual_orientation_displacement_rad`
   和 `command_*_error`。目标计数增加仅说明发出请求，实际 TF 的位移/姿态变化才是运动反馈。
   当前零刚度实机配置启用卸载保持：确认卸载后清零速度、取消旧目标并等待终态/反馈停稳，
   再按反馈建立保持点。查看 `release_hold.phase`，保持时不再反复发送小纠偏目标。
   若关闭 `hold_on_release` 则沿用速度衰减和累计修正跟踪；正刚度弹簧回位需要关闭此功能。

每轮都验证软件 stop，单独执行：

```bash
ros2 service call /x_axis_admittance/stop std_srvs/srv/Trigger '{}'
```

`success=true` 只表示发出停止请求；还需在状态中等 `stop_confirmed=true`，并核对真实反馈和实物。
本程序的停止条件是所持 action 目标终止、有效左臂关节反馈在给定容差内持续稳定，不能替代硬件急停。
ROS 2 的轨迹取消也是控制器层面的动作，具体保持/减速行为取决于所安装版本和配置，见
[JointTrajectoryController 官方说明](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)。
若进入 fault，先卸载并查明 reason，停止确认后 reset，再在无外力时 start；不会自动恢复。
硬阈值故障和输入断流逻辑先通过离线测试或隔离输入验证，本轮不靠真实超载触发。

## IK 初始化后的 TF 同步

`Lookup would require extrapolation into the future` 表示力采集时间戳超过了本进程 TF 缓存的最新时刻。
旧版同进程的耗时模型加载、IK 和数值求解器预热可能使回调暂时积压。初始化线程以前在预热完成后立即
查询 TF，一次尚未追上的变换就会锁存 `IK initialization` 故障。

现在初始化线程只提交预热好的规划器，由控制循环继续获取力采集时刻的 TF。
TF 尚不可用时保持 `state=arming`，状态中的 `ik_initialization=waiting_for_feedback`、
`waiting_for_new_samples=true` 表示正在等待输入同步。第一个完整快照之后，还要求力和完整
20 轴关节反馈全部更新，再复查初始化期间机器人是否移动、是否仍无外力，然后进入 `running`。
预热完成的规划器会保留，以便输入故障恢复后复用。停止和故障都会清除待完成的初始化，
迟到的工作线程不能把节点重新切回运行。

运行期间若 IK 结果提交前的 TF 暂不可用，该次规划结果被丢弃，由后续有效观测重新规划。
两种情况都继续使用采集时刻的变换，没有改用最新 TF。启用时间限制时，原有数据年龄和
观测看门狗继续生效；关闭时间限制时，缺少完整输入会等待，不会凭空补齐变换。

旧 Python 进程不会自动加载源码修改。遇到上述旧版初始化故障后，退出旧进程，再按前面的
Downloads 脚本或源码命令重启；无需为这两种直接运行方式重新构建。随后保持无外力，手动 start。
本次修改没有替用户调用 start、reset、置零或发送机械臂目标。

## TF 接收、规划进程与路径检查

TF 使用独立节点和单线程执行器接收，不占用控制执行器的回调槽位。控制看门狗使用独立的互斥回调组，
避免多个看门狗回调同时等待同一把锁。采集时刻 TF 查询、完整新输入要求和提交前的反馈复核继续保留。

`planner_process_enabled=true` 是默认值：IK 和九点路径检查在持久的 `spawn` 子进程中执行；
碰撞模型仅在 `collision_check_enabled=true` 时加载。
子进程不初始化 ROS，不创建 action 客户端；父进程仍独占运动发送，并复核停止代次、最新反馈、
关节步长及速度。子进程失败会触发故障，不会自动退回未验证的轨迹。停止/复位时保留可复用的模型，
退出节点会回收子进程和 TF 接收线程。预览模式不启动规划进程。

开启碰撞检查时保留相同几何、465 对配置和九个路径采样点，使用 AABB broad phase。
一条规划的第一个样本仍检查全部有效碰撞对；后续样本仅复用两物体均不受 20 个受控关节影响、
且世界位姿/启用状态/安全间距没有变化的固定碰撞对结果。每条新规划重新检查固定碰撞对，
运动相关的碰撞对仍逐点检查，异常后也会恢复全部原始启用标记。底盘与从动轮的重复检测因此减少。

重新启动导纳后，状态中可核对：

- `planner_execution.backend=spawn_process`，`pid` 与 `instance.pid` 不同，`alive=true`。
- `tf_receive.executor=dedicated_single_thread`、`thread_alive=true`，消息年龄没有持续积累到秒级。
- 开启碰撞检查时，`ik_diagnostics.collision_check` 显示后端、固定碰撞对和复用次数；关闭时 `planner_execution.collision_check.enabled=false`。

当前实际整机入口 `two_arm_chajie.launch.py -> demo_moveit_backend.launch.py -> rsp.launch.py`
的动态 TF 发布上限默认为 50 Hz，可通过 `publish_frequency` 启动参数覆盖。
这项启动设置需要重新启动对应整机入口才生效；单独重启导纳不会改变已运行的 TF 发布器。
`publish_frequency` 是上限，实际频率还受关节反馈和时间戳间隔影响。运行值可查询：

```bash
ros2 param get /robot_state_publisher publish_frequency
```

根目录 Python 入口优先加载工作区源码，本次 Python 修改无需编译；旧进程需退出后重新运行。
离线性能结果和实际运动采样保存在 `ft_diagnostics/`，不能替代重启后的现场轨迹衔接验证。

### 响应时间调整（2026-11-08）

实机 YAML 新增 `holding_position_tolerance_m=0.0002` 和
`holding_orientation_tolerance_rad=0.0017453292519943296`；两者只决定何时请求运动，以及目标细分的停止门槛，
不收紧原来的 `ik_position_tolerance_m=0.001` 与 `ik_orientation_tolerance_rad=0.01`。

`feedback_relative_targets=true` 在通过原有 FK/TF 一致性检查后，将请求的位姿增量对齐到当前测量反馈，
再转换到锁定躯干的 IK 模型。它用于避免允许范围内的模型偏差吞掉或反转小修正；FK/TF 门限保持不变。
关节限位及路径检查继续执行，模型路径与反馈对齐后的路径均检查工作空间；碰撞检查由独立开关控制。
状态中的 `goal_left_base_pose` 仍是模型 FK；`goal_left_feedback_aligned_pose` 是用于比较最新目标方向的对齐估计。

`integrate_while_planning=true` 让每个新鲜、TF 对齐的输入批次继续推进一个 20 ms 导纳步，
同时检查实际/候选目标的载荷与空间范围。IK 忙或等待 Action 接受时只更新最新目标，不排队积累指令；
取消排空期间仍冻结积分。数据断流、重复时间戳或长时间调度停顿不会用墙上时间补积分。

`reuse_completed_plans=true` 最多保留一份已验证结果，等待新的完整力/关节/TF 输入后再提交。
结果保存超过 `ready_plan_max_age_sec=0.15` 即丢弃，停止、故障或参考代次改变也会清除。
提交前继续校验反馈移动、当前关节步长/段速度，以及已验证目标相对最新目标的方向；
反向施力后不发送旧方向结果，细分目标使用实际 FK 目标位姿检查回拉，无关节进展的结果不发送。

`async_diagnostics=true` 将目标诊断发布放到独立回调组，只发送最新一份目标；状态 JSON 编码和发布在控制锁外完成。
两个诊断话题使用 depth=1、best effort；它们不承担机器人命令。Action 可靠通信和停止取消逻辑保持原样。
每周期所有权计数查询仍执行，但位于控制锁外。新增 `callback_timing` 的 count/last_sec/max_sec，
分别记录 ownership_query、control_lock_wait、snapshot、admittance、plan_handoff、target_publish、status_snapshot/encode/publish。
此前捕获的秒级停顿尚未确定根因；这些字段用于重启后判断具体阶段，不能把本次修改视为已验证消除了停顿。

状态新增 `integration_steps`、`integration_paused`、`completed_plan` 和 `target_sequence`，
以及 `ik_execution.completed_waiting_for_input/submitted_completed/expired_completed/discarded_superseded_target`。
看名义频率之外，还需比较 integration_steps、实际 Action 间隔和控制器反馈。

根目录入口无需编译；力管线配置和导纳参数均在启动时读取，需要分别退出原入口并重启才生效。
先通过既有 stop 流程确认导纳停止，再退出旧导纳与传感器入口；保持机器人驱动原有启动方式。
使用 `ros2 run basic_control ...` 时加载的是独立安装副本，该方式需要先构建 basic_control；
本次验证与日常示例使用根目录 `python cartesian_force_safety_demo.py` 加载源码。

## 离线检查

测试使用虚拟输入和替代 ROS/action 对象，不初始化 ROS context，不连接 DDS 或机器人：

```bash
/usr/bin/python3 -m pytest -q \
  src/basic_control/test/test_cartesian_force_safety_entry.py \
  src/basic_control/test/test_cartesian_force_safety_core.py \
  src/basic_control/test/test_cartesian_force_safety.py \
  src/basic_control/test/test_cartesian_target_subdivision.py \
  src/basic_control/test/test_cartesian_response_scheduling.py \
  src/basic_control/test/test_admittance_planner_process.py \
  src/basic_control/test/test_x_admittance_core.py \
  src/basic_control/test/test_x_axis_admittance.py
```

控制核也可单独导入 `CartesianSafetyConfig`、`CartesianForceSafetyController`：
构造后调用 `correct_target(current_tcp, target_tcp, wrench_sensor, T_base_sensor, dt)`，
返回 `(corrected_target, hard_stop, correction, wrench_base_at_tcp)`。
位姿支持 4×4 矩阵或 `[x,y,z,rx,ry,rz,...]` 旋转向量；附加目标字段原样保留。
`current_tcp` 与传感器 TF 应对应力采集时刻；如果反馈位姿更新更快，可用 `wrench_tcp=`
单独提供采集时刻的 TCP 位姿。纯控制核本身不执行运动，ROS 节点负责故障处理与轨迹取消。

### IK 后端与运行统计（2026-11-08）

当前实机配置已恢复 `ik_backend: casadi`，保留 `collision_check_enabled: false`，暂不执行自碰撞检查。
关节限位、路径工作范围、TCP 残差、奇异性、载荷、步长和速度检查继续执行。
当前调用原 `YmbotArmIKWaypointGripper.solve_ik`，PyBullet 保留为备用后端。输出仍通过原异步 Action 下发。
逐次 IK、导纳、重力补偿日志和实际关节指令频率，见
[导纳 IK 与运行耗时日志](../../docs/PYBULLET_FORCE_CONTROL_TIMING.md)。
