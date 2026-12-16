# 六维力传感器静止姿态采集与离线拟合

用于重力补偿标定的第 2 步，默认采集 15 个不同静止姿态，最低 10 组、最多
20 组。节点只订阅力、关节和 TF，不控制机器人、不置零、不修改原始力话题。
已提供离线参数拟合、轴向诊断及独立话题的在线重力补偿。

**当前重新采集使用 `base_link → sensor_frame`，`sensor_frame` 已按传感器本体轴向建模。**
当前 PDO 原始话题配置、重新加载 TF 和逐姿态操作见
[base_link 重新采集指南](../../docs/FT_BASE_LINK_COLLECTION.md)。本次仅调整采集，
后文历史离线计算和在线补偿接口未修改。

另有独立节点 `ros2 run ft_sensor_calibration wrench_software_zero`：订阅
`/kl6e/wrench_compensated`，启动后先等待 3 秒、再用约 4 秒稳定数据计算六轴均值，
将固定扣除均值后的数据发布到 `/kl6e/wrench_compensated_zeroed`。
它不修改原补偿话题、标定参数或硬件零点，不随姿态和接触力重新归零。
启动阶段需保持停稳、无接触；每次传感器或上游补偿重启后需重启该节点。
完整命令、监视器和记录方式见 [启动软件置零](../kl6e_force_sensor/README.md#补偿后的启动软件置零独立数据源)。

## 不接传感器和机器人，先演练整个流程

`demo_static_collection` 同时启动模拟数据源与正式采集节点。数据源以 50 Hz
发布六维力、关节状态和 TF；话题都在 `/ft_demo/` 下，坐标系使用
`ft_demo_base`、`ft_demo_sensor`。无需 EtherCAT、真实传感器、机器人启动程序或
`robot_state_publisher`。本演练验证采集与保存流程，不验证真实机器人的 URDF/安装方向。

终端 1，在工作区根目录构建并启动：

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ft_sensor_calibration
source install/setup.bash
ros2 run ft_sensor_calibration demo_static_collection
```

保持终端 1 运行。终端 2 加载同一环境，等待至少 3 秒后采第一组：

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 service call /ft_demo/ft_gravity_collector/capture std_srvs/srv/Trigger '{}'
```

返回 `success: true` 和“已保存 1/15 组”即成功；低于最低 10 组的提示不影响
本次数据保存。要模拟改变手腕姿态，在终端 2 执行：

```bash
ros2 service call /ft_demo/sensor_simulator/next_pose std_srvs/srv/Trigger '{}'
sleep 3
ros2 service call /ft_demo/ft_gravity_collector/capture std_srvs/srv/Trigger '{}'
```

每次切换增加 20°，共有 15 个演练姿态。只测试流程采 1～2 组即可；要演练完整
会话则重复到 15 组。直接重复采集同一姿态会被拒收；切换后过早采集也可能因
窗口内运动而被拒收。状态服务是 `/ft_demo/ft_gravity_collector/status`。

演练输出单独保存在 `ft_calibration_demo_data/gravity_samples_时间/capture_XX/`，
仍包含 NPZ、CSV、JSON，JSON 的负载/符号说明明确标记 SIMULATED。
目录相对于启动命令所在位置；默认从工作区根目录运行，避开原 `logs/` 的权限限制。
如需指定其他可写目录，运行
`ros2 run ft_sensor_calibration demo_static_collection --output-dir /你的可写目录`。
模拟质量为 1.2 kg，质心为 `[0.01,0.02,-0.08] m`，叠加固定零偏和少量随机噪声；
第一姿态的力均值约为 `[0.2,-0.1,-11.468] N`。这些是流程演练数据，不能用于
真实传感器标定。结束时在终端 1 按 Ctrl+C，已成功保存的文件保留。
如果终端 2 一直等待服务，检查两个终端的 `ROS_DOMAIN_ID` 是否一致。

## 先确认数据源

`kl6e_force_sensor` 原有 SDO/PDO 记录工具只写 CSV；新增的
`ros2 run kl6e_force_sensor kl6e_force_publisher` 可将真实 SDO 读数发布为
`/kl6e/wrench`（WrenchStamped）。启动与设备权限说明见
[KL6E README](../kl6e_force_sensor/README.md)。该节点默认声明 `sensor_frame`，
时间戳为主机轮询中点，接入采集时必须设置 `wrench_stamp_source:=host_poll_midpoint`。
当前实机链路使用 PDO，采集默认订阅未滤波、未补偿的 `/kl6e/wrench_raw`，
时间源为 `host_pdo_receive`。SDO 仍可使用，但必须显式覆盖时间源为
`host_poll_midpoint`。`wrench_topic` 设为空会拒绝启动。先启动实际传感器 ROS 驱动并检查：

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list -t
ros2 topic info -v /kl6e/wrench_raw
ros2 topic echo /kl6e/wrench_raw --qos-reliability best_effort --once
```

核实单位为 N/Nm，轴顺序和正负号与物理传感器一致。`sensor_frame` 的方向
已经按传感器本体测量轴建模，不能再假设与 `Left_Arm_Link8` 同向。
当前 `sensor_frame_joint` 平移为 `(0, 0, -0.0385) m`，
RPY 为 `(3.135262933087, -0.071171096627, 3.082034060401) rad`；
运行时 TF 必须来自更新后的 URDF。采集不额外旋转原始六维力。
底盘水平时使用 `gravity_base=[0,0,-9.80665]`；倾斜底盘须另行确定重力参考。

支持如下消息，按实际类型选择：

| `wrench_type` | 数据要求 |
| --- | --- |
| `geometry_msgs/msg/WrenchStamped` | 默认；非零、连续的 ROS 时钟时间戳；`header.frame_id` 严格等于 `sensor_frame` 参数 |
| `geometry_msgs/msg/Wrench` | 参数指定帧，按 ROS 接收时刻查询 TF |
| `std_msgs/msg/Float32MultiArray` | 恰好 6 项，顺序 `Fx,Fy,Fz,Mx,My,Mz` |
| `std_msgs/msg/Float64MultiArray` | 同上 |

无 header 输入的传感器真实采样时间未知：存为 `-1`，并在 JSON 明确记录。
接收时间只是同步近似，无法据此验证设备内部延迟。带 header 输入不会因时间戳
错误或帧不匹配而自动退回接收时间。所有输入使用 sensor-data / best-effort QoS，
可接收 reliable 或 best-effort 发布端。

当前默认 `wrench_stamp_source=host_pdo_receive`：硬件采样时间记为 `-1`，
保留消息头中的主机 PDO 接收时间为 `sample_timestamp_ns` 查询 TF。
SDO 改为 `host_poll_midpoint`；只有确实包含硬件采样时间的驱动才使用
`sensor_header`。JSON 记录时间源，不将主机时间冒充硬件采样时间。

## 构建和运行

在工作区根目录执行，使用系统 Python 对应的 ROS 环境，避免 Conda 混用：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ft_sensor_calibration ymbot_d_description
source install/setup.bash
```

让运行中的 `robot_state_publisher` 重新加载更新后的 URDF，然后检查：

```bash
ros2 run tf2_ros tf2_echo Left_Arm_Link8 sensor_frame
ros2 run tf2_ros tf2_echo base_link sensor_frame
```

第一项应对应上述安装平移和 RPY（不是单位旋转），第二项应随左臂运动更新。
不要再把同名传感器坐标系固定发布到 `base_link`。

当前 PDO 重新采集直接加载配置：

```bash
ros2 run ft_sensor_calibration collect_static_samples --ros-args \
  --params-file /home/ymzz/YMbot_ROS2/src/ft_sensor_calibration/config/collector.yaml
```

KL6E SDO 发布节点可直接使用下面的采集配置（4 秒窗口、独立可写输出目录）：

```bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 run ft_sensor_calibration collect_static_samples --ros-args \
  -p wrench_topic:=/kl6e/wrench \
  -p wrench_stamp_source:=host_poll_midpoint \
  -p base_frame:=base_link \
  -p window_sec:=4.0 \
  -p output_dir:=ft_calibration_data
```

也可编辑 `src/ft_sensor_calibration/config/collector.yaml` 后通过
`--params-file src/ft_sensor_calibration/config/collector.yaml` 加载。
参数在会话开始时固定，修改后需重启节点。默认检查 `/joint_states` 中全部关节；
如只需记录左臂，可指定 `joint_names` 为七个 `Left_Arm_Joint1` 到
`Left_Arm_Joint7`。关节名可乱序到达，会按固定名称列表重排；缺失所需关节会拒收。
该程序要求合并的、带当前非零时间戳的 JointState 消息。

## 每个姿态的操作

1. 保持下游负载、夹爪开合状态与实际使用一致。
2. 低速移动到新姿态，停止并等待至少 `window_sec + capture_delay_sec`，默认 4.1 秒，建议等 5 秒。
3. 人工确认**整个最近窗口内没有接触人、桌面或其他物体**。
4. 在另一终端调用采集服务，调用本身即是无接触确认：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 service call /ft_gravity_collector/capture std_srvs/srv/Trigger '{}'
```

检查返回的 `success` 和错误原因。稳定的恒定外力也能通过软件检查，因此不能
自动定时调用该服务代替人工确认。旋转手腕并覆盖多个重力方向，重复到目标组数。
每个新姿态与所有已接受姿态的旋转差至少 10 度，且传感器坐标系中的重力方向
夹角至少 10 度。只平移、或仅绕参考系重力方向转动，都不会增加新的重力方向。

```bash
ros2 service call /ft_gravity_collector/status std_srvs/srv/Trigger '{}'
```

默认窗口阈值：力每轴标准差 0.5 N，力矩 0.05 Nm，关节位置范围 0.01 rad，
关节速度 0.02 rad/s，任意两帧姿态差 1 度；最少 20 个力样本，最大数据间隔
0.2 秒，最大数据年龄/传感器与接收时钟差 0.2 秒，关节同步容差 0.05 秒。
若选中棱柱关节，其位置/速度阈值相应使用 m、m/s。空速度数组或速度中的 NaN
表示未提供反馈，原样保存为 NaN，并使用位置差分检查速度；有限的驱动报告速度
也会同时参与检查。当前 YMbot 共享内存硬件接口只导出位置，实测速度中有 NaN，
属于这个兼容场景。速度为 Inf、数组长度错误仍会拒收。
完整关节窗口参与检查，避免
仅检查与力样本匹配的少数关节帧而漏掉运动。

TF 查询严格使用每条力数据的时间，不回退到最新 TF。按消息采样时间选择窗口，
默认窗口结束于调用前 0.1 秒，为 TF/关节发布留出余量；服务回调不阻塞等待 TF。
力流停止超过 0.2 秒仍会拒收，不用延迟窗口掩盖断流。静止检查包含整个窗口内的
关节反馈，包含最后一帧力之后的关节运动。发布滞后仍超过余量时应检查时钟和发布状态。
重复/倒序时间戳、数据断流、非有限数值、错误帧、缺失历史 TF 都会拒收。
ROS 时钟倒退会清空力、关节和 TF 缓存，等待完整窗口后重新采集。

## 保存格式

默认输出到 `ft_calibration_data_base_link/gravity_samples_时间/`。配置文件中使用工作区绝对路径。
每成功一组，原子提交一个
`capture_01`、`capture_02` 等目录。每个目录内包含相同会话文件名前缀的
NPZ、CSV、JSON，**该目录包含截至本次的全部有效姿态**。使用编号最大的完整目录
即可得到最新数据。旧目录保留；失败不会增加计数，也不会覆盖此前有效快照。
每次启动新建独立会话，不自动续接旧数据。

NPZ 不需要 pickle，可直接用于后续拟合：

```python
from pathlib import Path
import numpy as np

snapshot = Path('ft_calibration_data_base_link/你的会话/capture_15')
with np.load(next(snapshot.glob('*.npz')), allow_pickle=False) as data:
    f = data['force_mean']                  # [N_pose, 3]
    tau = data['torque_mean']               # [N_pose, 3]
    R_bs = data['rotation_base_sensor']     # [N_pose, 3, 3], v_base=R_bs@v_sensor
    n = int(data['sample_count'][0])
    raw_first = data['force_raw'][0, :n]
```

同时保存 `force_std`、`torque_std`、`quaternion_base_sensor`（xyzw）、
`joint_names`、`joint_positions`（窗口均值）、`capture_timestamp_ns`、
`operator_no_contact`，以及逐帧原始数据：

- 力窗口：`force_raw`、`torque_raw`、`quaternion_raw`、
  `receive_timestamp_ns`、`sensor_timestamp_ns`、`sample_timestamp_ns`、`tf_timestamp_ns`。
- 关节窗口：`joint_timestamp_ns`、`joint_receive_timestamp_ns`、
  `joint_positions_raw`、`joint_velocities_raw`。
- 每条力数据最近邻对应关节：`joint_positions_aligned`、`joint_sync_error_sec`。

新增 `window_start_timestamp_ns`、`window_end_timestamp_ns`，明确实际采样窗口；
`gravity_sensor_raw` 保存每帧由 TF 换算的重力向量（m/s²），
`gravity_sensor_mean` 保存它们的均值。CSV 同时记录窗口时间和三轴重力均值，
`gravity_direction_separation_deg` 记录与已有姿态的最小重力方向夹角，第一组为 180 度占位。
已有字段保留，不修改历史采集文件。

不同窗口样本数可变，数组补齐为 float `NaN`、时间戳 `-1`；分别用
`sample_count`、`joint_sample_count` 截取。力、力矩、位置和四元数中的 NaN 会拒收，
缺失的关节速度（空数组或逐关节 NaN）以 NaN 明确表示，绝不补为零。
`joint_velocity_missing_fraction` 记录每个窗口速度反馈缺失比例，位置差分检查始终执行。
CSV 汇总均值、标准差、样本数和稳定性指标；JSON
记录全部参数、话题、消息类型、帧、单位、重力、符号说明、负载及会话时间。
未核实的 `axis_sign_convention`、`load_description` 原样保留 UNVERIFIED/UNRECORDED，
不会伪装为已确认的事实。

## 采集完成后的离线拟合

`fit_gravity_compensation` 默认采用文档方法：**独立求质心 → 仿射/SVD 初始化 →
连续安装旋转和正质量精化 → 恢复力矩零偏**。计算不需要启动 ROS 节点或机器人。
输入可以是会话目录、`capture_XX` 目录或 NPZ 文件；会话目录自动选择最新完整累计
快照，原始采集数据保持不动。

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run ft_sensor_calibration fit_gravity_compensation \
  ft_calibration_data_3/gravity_samples_20261104_102817_375133 \
  --method document
```

仅在确认整批数据负载、夹爪状态、零点设置保持一致时，追加
`--load-and-zero-unchanged`。未确认时仍可离线分析，但报告保留未确认检查项。
`--no-plot` 可跳过绘图。

计算过程为：

```text
1. tau_i = r cross F_i + k
   k = b_tau - r cross b_F
   由原始力、力矩均值等权最小二乘求 r 和 k，检查矩阵秩为 6。

2. u_i = R_BE_i.T * g_B
   F_i = C_linear * u_i + b_F，C_linear = m*Q.T
   仿射最小二乘要求矩阵秩为 4；SVD 投影到 SO(3)，得到安装旋转初值。

3. 用三维旋转向量和 log(m) 精化 F_i = m*Q.T*u_i+b_F。
   仅优化三轴力残差，保持第一步独立求得的 r 不变；不删除或降权样本。
   最后 b_tau = k + r cross b_F。
```

**坐标约定：** E 是现有数据中 `rotation_base_sensor` 对应的 TF `sensor_frame`，
作为与腕部刚性连接的参考坐标系；S 是厂家测量轴。两者轴向可以不同。
`rotation_sensor_to_reference=Q` 表示 S → E，`gravity_axis_rotation=C=Q.T`
表示 E → S。这里代码中的纯旋转 C 与第二步包含质量的 `C_linear` 不同。
历史 `sensor_frame_joint rpy="0 0 0"` 数据中，E 与 `Left_Arm_Link8` 方向相同；
当前重新采集的 E 已按传感器本体方向建模，两批数据不能混为同一轴向。
程序不会把已有数据重新标记成未记录的腕部姿态，也不修改 URDF。

质心 `com_sensor_m` 按厂家测量轴 S 表达，原点为传感器测量原点。
不需要提前精确知道传感器相对腕部的 XYZ；移动力矩参考点到 TCP 时才需要准确平移。
重力方向由采集配置 `gravity_base` 给定，程序不自动估计未知的基座倾斜。

会话目录下新建 `gravity_document_fit_日期时间/`，包含：

- `gravity_calibration.yaml`：在线节点可直接加载的参数，含 m、r、Q、六轴零偏、
  参考坐标系、源文件 SHA-256、负载/零点确认状态。
- `gravity_fit_report.json`：完整 schema 2 报告，包括独立质心拟合、SVD 初值、
  优化状态、全模型残差及留一姿态交叉验证。
- `pose_residuals.csv`：独立质心关系残差、完整重力模型残差、留一验证残差。
- `residuals.png`：上述残差对比图。

留一验证每一折都重新求质心、安装旋转、质量及零偏，避免固定全数据质心造成泄漏。
它仍不等同于新增独立姿态验证。数值估计的 Q 不代表厂家轴向已经得到实物核实，
报告中 `axes_confirmed`、`online_use_ready` 保持 false。0.5 N/0.05 N·m 是诊断参考，
不是任务验收标准；独立质心拟合的力矩残差也不是完整在线模型的残差。

本机已安装所需 SciPy 和 PyYAML，依赖已声明在 `package.xml`。

### 旧方法（兼容历史结果）

指定 `--method legacy` 可复现固定轴向/24 种右手轴排列诊断。输入可以是会话目录、
`capture_XX` 目录或 NPZ 文件。会话目录自动选择最新完整累计快照，避免把 15 个
累计快照拼成重复数据。原始 NPZ/CSV/JSON 保留不动。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run ft_sensor_calibration fit_gravity_compensation \
  ft_calibration_data/gravity_samples_20261103_171847_557099 \
  --method legacy \
  --load-and-zero-unchanged
```

`--load-and-zero-unchanged` 表示操作者确认整个会话负载、夹爪状态和零点设置一致。
程序按每个姿态均值等权拟合：

```text
g_s = C * R_bs.T * g_base
f_s = m * g_s + b_F
tau_s = (m*r) cross g_s + b_M
```

输出质量、力零偏、质心、力矩零偏、逐姿态残差、重力方向覆盖情况及留一姿态
交叉验证。质心相对传感器原点，以测量坐标轴表达。质量非正时相关参数仅有诊断意义。
留一交叉验证不等同于在新增的独立姿态上验证。

会话目录下新建 `gravity_fit_日期时间/`，包含：

- `gravity_fit_report.json`：参数、质量检查、输入 SHA-256、操作确认、轴向假设和警告。
- `pose_residuals.csv`：每组力/力矩的拟合残差与交叉验证残差。
- `residuals.png`：当前坐标约定与诊断轴向假设的残差对比。

默认 C 为单位矩阵。程序还枚举 24 个右手轴排列，检查轴序/正负号问题，报告中
最佳候选始终标为未确认，不自动修改 URDF、不启用在线补偿，也不删除异常姿态。
0.5 N 和 0.05 Nm 仅是报告使用的诊断参考值，不能代替实际任务的验收标准。
绘图可用 `--no-plot` 跳过。

当厂家轴定义和安装关系已经确认后，可用 `--gravity-axis-rpy-deg R P Y` 明确指定
历史数据的重力向量轴转换 C（角度单位为度，C=Rz*Ry*Rx）。对应关系为
`R_actual=R_recorded*C.T`。该选项只重算离线模型；更新真实 TF 后，应避免重复应用轴转换。

本次 15 组实机数据的诊断结果：当前同向假设得到质量约 -0.164 kg、力向量 RMSE
4.61 N；`C=diag(-1,+1,-1)`（X/Z 反向，相当于绕 Y 轴 180°）得到候选质量约
0.711 kg、力向量 RMSE 0.651 N、力矩向量 RMSE 0.0185 Nm。后者明显改善，但
仍需核实实际安装轴向，并在新增的无接触姿态验证；它不是已完成的在线补偿参数。

## 在线重力补偿与新姿态验证

节点 `gravity_compensator` 可以读取新方法 YAML/schema 2 JSON，或历史 schema 1 JSON。
保持机器人关节状态、
TF 和 `/kl6e/wrench` 发布程序运行，在普通用户的新终端启动：

```bash
cd /home/ymzz/YMbot_ROS2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

ros2 run ft_sensor_calibration gravity_compensator --ros-args \
  -p calibration_file:=/home/ymzz/YMbot_ROS2/ft_calibration_data_3/gravity_samples_20261104_102817_375133/gravity_document_fit_20261104_135355_535130/gravity_calibration.yaml \
  -p fit_variant:=document_fit
```

该命令加载本次 14 姿态计算的新参数；使用其他会话时替换为对应输出文件。
默认 `fit_variant=auto`：schema 2 选择 `document_fit`，schema 1 选择原 `current_fit`。
历史报告的离散轴向候选仍需显式指定 `fit_variant:=axis_candidate`，不自动切换。
新报告不接受旧的 `axis_candidate` 参数；选择非正质量会拒绝启动。
物理轴向仍未确认时节点提示做独立姿态验证，不改变报告里的确认状态。

内部计算在传感器测量轴 M 下进行：

```text
g_M = C * R_base_sensor.T * g_base
f_model_M = mass*g_M + force_bias
tau_model_M = center_of_mass_M cross (mass*g_M) + torque_bias
f_compensated_S = C.T * (f_raw_M - f_model_M)
tau_compensated_S = C.T * (tau_raw_M - tau_model_M)
```

输出 S 是当前 TF `sensor_frame` 的坐标轴，原点仍在传感器，不移到夹爪 TCP。
新方法使用标定得到的连续旋转 `C=Q.T`；旧模型可能是 `diag(-1,+1,-1)`。
旋转均在节点内部处理；当前 URDF 的 `sensor_frame_joint` 保持 `rpy="0 0 0"`。
不要把拟合 Q 再直接写入 URDF 旋转，否则会重复应用。默认检查
`Left_Arm_Link8 -> sensor_frame` 的安装旋转为单位旋转，发生变化时停止发布，
避免重复转换。若以后调整该旋转，需要同步整理模型约定，不能直接沿用这个命令。

| 话题 | 内容与轴向 |
| --- | --- |
| `/kl6e/wrench` | 原始发布话题，保留原始测量分量 |
| `/kl6e/wrench_compensated` | 扣除重力、重力矩和零偏后的结果，按 TF sensor_frame 轴向表达 |
| `/kl6e/wrench_model` | 本姿态预测的重力/零偏总和，同一 TF 轴向 |
| `/kl6e/wrench_aligned` | 原始测量分量乘 C.T 后的结果，同一 TF 轴向 |

后三者均为 `geometry_msgs/msg/WrenchStamped`，保留输入时间戳和传感器原点。
`wrench_aligned = wrench_model + wrench_compensated`。由于做了轴向转换，X/Z
分量正负号与原始 `/kl6e/wrench` 可能相反，比较分量时用 `wrench_aligned`。

另一终端加载环境并设置 UDP 后观察：

```bash
ros2 topic echo /kl6e/wrench_compensated --qos-reliability best_effort
```

选择 3～5 个未用于拟合的新手腕朝向，每次低速移动、停稳至少 4 秒且无外部接触，
观察六个补偿分量是否接近零，尤其检查误差是否随姿态系统性变化。
拟合内 RMSE 不等于新姿态精度保证，也不是实时误差上限。
不要把真实外部接触力当作零偏扣除；算法会保留模型之外的外力和外力矩。
这个静态模型不扣除运动产生的惯性力和惯性矩。

状态及所用模型信息：

```bash
ros2 service call /ft_gravity_compensator/status std_srvs/srv/Trigger '{}'
ros2 topic echo /ft_gravity_compensator/model_info --qos-durability transient_local --once
```

节点按输入时间戳等待历史 TF，默认最多等待 0.2 秒，数据年龄上限 0.5 秒。
缺失 TF、错误帧、时间戳异常、NaN/Inf、安装旋转变化时丢弃，不回退到最新 TF。
节点仅发布测量话题，不控制机器人、不执行传感器硬件置零。标定后保持同一工具、
负载、夹爪状态和零点设置；更换负载后需要重新标定。默认重力仍假设底盘水平。

### 重新上电后手动更新软件零偏

重新上电可能改变传感器零偏。如果同一无接触静止姿态出现近似固定残差，可以先更新
软件零偏，再换姿态检查重力模型。此操作保持质量、质心、轴向映射不变，不修改原始
采集数据、拟合报告或 URDF，也不向传感器写入置零命令。

机器人关节状态、TF、传感器和补偿节点均运行后，保持工具与标定时一致，确认最近
**整个 4 秒窗口都已停稳且无外部接触**，再手动调用一次：

```bash
ros2 service call /ft_gravity_compensator/recalibrate_bias std_srvs/srv/Trigger '{}'
```

该调用就是操作者对窗口无接触的确认；软件无法识别恒定接触力。程序至少需要 20 条
力数据，使用采集器相同的稳定性检查：关节速度/位置范围、姿态变化、六轴标准差、
时间戳、数据连续性和关节同步。缺失/NaN 关节速度仍由位置差分检查运动；Inf 或数组
格式错误拒收。没有 `/joint_states` 时不能更新，但正常补偿仍可通过 TF 运行。
检查或保存失败时保留原零偏，返回 `success=False`。

更新计算为测量轴下的窗口均值：

```text
new_force_bias = mean(f_raw - mass*g_M)
new_torque_bias = mean(tau_raw - center_of_mass_M cross (mass*g_M))
```

成功后立即使用新零偏，`status` 和 `model_info` 会显示更新版本号及记录路径。
默认记录保存在启动节点时工作目录下的
`ft_bias_updates/bias_update_YYYYMMDD_HHMMSS_microseconds.json`，包含更新前后零偏、
模型来源、窗口统计和稳定性指标。例如在工作区根目录启动时是
`/home/ymzz/YMbot_ROS2/ft_bias_updates/`。参数 `bias_output_dir` 可指定其他可写目录；
`bias_window_sec` 默认 4.0、`bias_min_samples` 默认 20、`joint_state_topic` 默认
`/joint_states`。参数在启动时固定。

随后在同一姿态观察输出，再选 3～5 个不同新姿态停稳验证，**不要每换姿态就更新零偏**。
一个姿态归零无法证明重力模型、轴向或质量正确；若换姿态仍有系统误差，应继续检查
模型及安装轴向。更新记录用于追溯，当前不自动加载：重启补偿节点会恢复拟合报告的
零偏，需要重新确认无接触后调用服务。负载变化不能用这个单姿态服务代替完整标定。

## 验证

```bash
source /opt/ros/jazzy/setup.bash
PYTHONPATH="$PWD/src/ft_sensor_calibration:$PYTHONPATH" /usr/bin/python3 -m pytest -q src/ft_sensor_calibration/test
```

包含拒收规则、变长数据恢复、失败保存不计数和 ROS 合成输入测试；ROS 测试需要
本机 DDS socket 权限，测试使用独立 ROS_DOMAIN_ID=93，避免混入真机 TF。
真实传感器单位、轴定义、TF 随臂更新及正式 10～20 组数据
仍需在实际机器人和负载上验收。
