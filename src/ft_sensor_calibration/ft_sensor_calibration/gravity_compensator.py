#!/usr/bin/env python3
"""Remove a fitted static gravity wrench and bias; publish to separate topics."""

from collections import deque
from datetime import datetime
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .gravity_model import load_model
from .samples import DEFAULTS, rotation, validate_window
from .runtime_metrics import RuntimeMetrics


class GravityCompensator(Node):
    def __init__(self, **kwargs):
        super().__init__('ft_gravity_compensator', **kwargs)
        readonly = ParameterDescriptor(read_only=True)
        self.declare_parameter('calibration_file', '', readonly)
        self.declare_parameter('fit_variant', 'auto', readonly)
        path = self.get_parameter('calibration_file').value
        if not path:
            raise ValueError('calibration_file must point to a gravity fit JSON or calibration YAML')
        self.model = load_model(path, self.get_parameter('fit_variant').value)
        defaults = {
            'input_topic': self.model.raw_topic,
            'output_topic': '/kl6e/wrench_compensated',
            'base_output_topic': '/kl6e/wrench_compensated_base',
            'require_bias_capture': False,
            'prediction_topic': '/kl6e/wrench_model',
            'aligned_raw_topic': '/kl6e/wrench_aligned',
            'tf_wait_sec': 0.2, 'max_data_age_sec': 0.5,
            # Legacy standalone default. The unified profile pins the actual
            # URDF mount rotation for its selected calibration, separately from Q.
            'mount_frame': 'Left_Arm_Link8',
            'expected_mount_quaternion_xyzw': [0., 0., 0., 1.],
            'mount_rotation_tolerance_deg': 0.5,
            'joint_state_topic': '/joint_states',
            'bias_window_sec': 4.0,
            'bias_capture_delay_sec': 0.1,
            'bias_min_samples': 20,
            'bias_output_dir': 'ft_bias_updates',
            'performance_log_enabled': False,
            'performance_log_each_sample': True,
            'performance_log_period_sec': 1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value, readonly)
        self.p = {name: self.get_parameter(name).value for name in defaults}
        for name in ('tf_wait_sec', 'max_data_age_sec', 'mount_rotation_tolerance_deg'):
            if not math.isfinite(self.p[name]) or self.p[name] <= 0:
                raise ValueError(f'{name} must be positive and finite')
        if (not math.isfinite(self.p['performance_log_period_sec'])
                or self.p['performance_log_period_sec'] <= 0):
            raise ValueError('performance_log_period_sec must be positive and finite')
        self.performance = RuntimeMetrics(
            enabled=self.p['performance_log_enabled'],
            each_sample=self.p['performance_log_each_sample'],
            period_sec=self.p['performance_log_period_sec'])
        self.performance.register('gravity_compensation', 'gravity_output')
        if not math.isfinite(self.p['bias_window_sec']) or self.p['bias_window_sec'] <= 0.2:
            raise ValueError('bias_window_sec must be finite and greater than 0.2')
        if (not math.isfinite(self.p['bias_capture_delay_sec'])
                or not 0 <= self.p['bias_capture_delay_sec'] <= DEFAULTS['max_data_age_sec']):
            raise ValueError('bias_capture_delay_sec must fit inside the capture freshness limit')
        if self.p['bias_min_samples'] < 3:
            raise ValueError('bias_min_samples must be at least 3')
        if not self.p['joint_state_topic'].strip() or not self.p['bias_output_dir'].strip():
            raise ValueError('joint_state_topic and bias_output_dir must be nonempty')
        if type(self.p['require_bias_capture']) is not bool:
            raise ValueError('require_bias_capture must be boolean')
        topics = [self.resolve_topic_name(self.p[name]) for name in (
            'input_topic', 'output_topic', 'base_output_topic', 'prediction_topic', 'aligned_raw_topic')]
        if len(set(topics)) != 5:
            raise ValueError('input and four output topics must be distinct')
        self.expected_mount = rotation(self.p['expected_mount_quaternion_xyzw'])
        self.pending = deque()
        self.bias_wrenches = deque(maxlen=20000)
        self.bias_joints = deque(maxlen=20000)
        self.bias_revision = 0
        self.instance_id = str(time.time_ns())
        self.reference_ready = not self.p['require_bias_capture']
        self.reference_activation_ns = 0
        self.reference_quaternion = None
        self.last_bias_update_file = ''
        self.received_count = self.published_count = self.dropped_count = 0
        self.last_error = ''
        self.last_clock = None
        self.tf_buffer = Buffer(cache_time=Duration(seconds=max(10., self.p['bias_window_sec']+2)))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.output = self.create_publisher(WrenchStamped, self.p['output_topic'], qos_profile_sensor_data)
        self.base_output = self.create_publisher(WrenchStamped, self.p['base_output_topic'], qos_profile_sensor_data)
        self.prediction = self.create_publisher(WrenchStamped, self.p['prediction_topic'], qos_profile_sensor_data)
        self.aligned = self.create_publisher(WrenchStamped, self.p['aligned_raw_topic'], qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            WrenchStamped, self.p['input_topic'], self.on_wrench, qos_profile_sensor_data)
        self.joint_subscription = self.create_subscription(
            JointState, self.p['joint_state_topic'], self.on_joint, qos_profile_sensor_data)
        self.timer = self.create_timer(0.01, self.process_pending)
        if self.p['performance_log_enabled']:
            self.performance_timer = self.create_timer(0.1, self.log_performance)
        self.status_service = self.create_service(Trigger, '~/status', self.status)
        self.bias_service = self.create_service(Trigger, '~/recalibrate_bias', self.recalibrate_bias)
        self.info_pub = self.create_publisher(
            String, '~/model_info', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.publish_model_info()
        self.get_logger().info(
            f'质量 {self.model.mass:.6f} kg，模型 {self.model.variant}；'
            f'{self.p["input_topic"]} -> {self.p["output_topic"]}，'
            f'输出按 TF {self.model.sensor_frame} 轴向表达。')
        self.get_logger().warning(
            '调用 ~/recalibrate_bias 表示确认最近整个窗口无外部接触；'
            '只更新软件零偏，恒定接触力无法由稳定性检查识别。')
        if not self.model.axes_confirmed:
            self.get_logger().warning(
                '所选模型的物理轴向尚未确认；先在新增的无接触静止姿态验证残差。'
                '本节点只发布测量结果，不发送机器人控制指令。')

    def publish_model_info(self):
        self.info_pub.publish(String(data=json.dumps({
            'calibration_file': self.model.report_path, 'fit_variant': self.model.variant,
            'mass_kg': self.model.mass, 'force_bias_N': self.model.force_bias.tolist(),
            'center_of_mass_measurement_m': self.model.center.tolist(),
            'torque_bias_Nm': self.model.torque_bias.tolist(),
            'gravity_axis_rotation': self.model.axis_rotation.tolist(),
            'rotation_sensor_to_reference': self.model.axis_rotation.T.tolist(),
            'reference_frame': self.model.sensor_frame,
            'axes_confirmed': self.model.axes_confirmed,
            'base_frame': self.model.base_frame, 'output_frame': self.model.sensor_frame,
            'output_axes': 'TF sensor axes; C.T applied after subtraction in measurement axes',
            'validation_required': True,
            'bias_revision': self.bias_revision,
            'last_bias_update_file': self.last_bias_update_file,
            **self.reference_status(),
        }, ensure_ascii=False)))

    def reference_status(self):
        return dict(instance_id=self.instance_id, require_bias_capture=self.p['require_bias_capture'],
                    reference_ready=self.reference_ready,
                    reference_activation_ns=self.reference_activation_ns,
                    reference_quaternion_base_sensor=self.reference_quaternion,
                    sensor_frame=self.model.sensor_frame, base_frame=self.model.base_frame,
                    wrench_origin=self.model.sensor_frame,
                    base_output_topic=self.p['base_output_topic'])

    def drop(self, message):
        self.dropped_count += 1
        self.last_error = str(message)
        self.get_logger().warning('本组不补偿：'+self.last_error, throttle_duration_sec=2.)

    def clock_ns(self):
        now = self.get_clock().now().nanoseconds
        if self.last_clock is not None and now < self.last_clock:
            self.dropped_count += len(self.pending)
            self.pending.clear()
            self.bias_wrenches.clear()
            self.bias_joints.clear()
            if self.p['require_bias_capture']:
                self.reference_ready = False
                self.reference_activation_ns = 0
                self.reference_quaternion = None
                self.publish_model_info()
            self.last_error = 'ROS clock moved backwards; pending messages cleared'
        self.last_clock = now
        return now

    def remember(self, queue, now, msg):
        queue.append((now, msg))
        cutoff = now-int((self.p['bias_window_sec']+1)*1e9)
        while queue and queue[0][0] < cutoff:
            queue.popleft()

    def on_joint(self, msg):
        self.remember(self.bias_joints, self.clock_ns(), msg)

    def on_wrench(self, msg):
        self.received_count += 1
        now = self.clock_ns()
        # Keep rejected messages too: a bad input must not disappear from a
        # window subsequently used to estimate a new bias.
        self.remember(self.bias_wrenches, now, msg)
        stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        if msg.header.frame_id != self.model.sensor_frame:
            self.drop(f'输入 frame_id={msg.header.frame_id!r}，预期 {self.model.sensor_frame!r}')
            return
        values = (msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z,
                  msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z)
        if not all(math.isfinite(v) for v in values):
            self.drop('输入六维力含 NaN/Inf')
            return
        if stamp <= 0 or (now-stamp)/1e9 > self.p['max_data_age_sec'] or stamp-now > 50_000_000:
            self.drop('输入时间戳为零、过期或超前；检查时钟和发布节点')
            return
        if len(self.pending) >= 100:
            self.pending.popleft()
            self.drop('TF 等待队列已满，丢弃最旧消息')
        self.pending.append((stamp, time.monotonic(), msg))

    def transform_at(self, stamp):
        time_point = Time(nanoseconds=stamp, clock_type=self.get_clock().clock_type)
        tf = self.tf_buffer.lookup_transform(self.model.base_frame, self.model.sensor_frame, time_point)
        q = tf.transform.rotation
        sensor_q = [q.x, q.y, q.z, q.w]
        result = rotation(sensor_q)
        if self.p['mount_frame']:
            mount = self.tf_buffer.lookup_transform(self.p['mount_frame'], self.model.sensor_frame, time_point)
            q = mount.transform.rotation
            R = rotation([q.x, q.y, q.z, q.w])
            angle = np.degrees(np.arccos(np.clip((np.trace(R@self.expected_mount.T)-1)/2, -1, 1)))
            if angle > self.p['mount_rotation_tolerance_deg']:
                raise ValueError('sensor_frame 安装旋转与本次标定配置不同；检查运行中的 URDF 和安装旋转参数')
        return result, sensor_q

    def message(self, original, force, torque, frame=None):
        result = WrenchStamped()
        result.header.stamp = original.header.stamp
        result.header.frame_id = self.model.sensor_frame if frame is None else frame
        result.wrench.force.x, result.wrench.force.y, result.wrench.force.z = map(float, force)
        result.wrench.torque.x, result.wrench.torque.y, result.wrench.torque.z = map(float, torque)
        return result

    def process_pending(self):
        now = self.clock_ns()
        while self.pending:
            stamp, received_mono, msg = self.pending[0]
            if not self.reference_ready or stamp <= self.reference_activation_ns:
                self.pending.popleft()
                continue
            if (now-stamp)/1e9 > self.p['max_data_age_sec']:
                self.pending.popleft()
                self.drop('等待 TF 期间数据已过期')
                continue
            processing_started = time.monotonic()
            try:
                R, _ = self.transform_at(stamp)  # No fallback to latest TF.
            except TransformException as exc:
                if time.monotonic()-received_mono < self.p['tf_wait_sec']:
                    break
                self.pending.popleft()
                self.drop(f'该时间点 TF 不可用：{exc}')
                continue
            except ValueError as exc:
                self.pending.popleft()
                self.drop(exc)
                continue
            self.pending.popleft()
            tf_finished = time.monotonic()
            f, t = msg.wrench.force, msg.wrench.torque
            compute_started = time.monotonic()
            try:
                compensated, prediction, aligned = self.model.compensate([f.x, f.y, f.z], [t.x, t.y, t.z], R)
            finally:
                compute_duration = time.monotonic()-compute_started
                self.performance.record('gravity_compensation', compute_duration,
                                        source_stamp_ns=stamp)
            self.output.publish(self.message(msg, *compensated))
            # Rotate force AND moment axes at the acquisition-time TF. The
            # moment stays at the sensor origin; there is deliberately no p x F.
            self.base_output.publish(self.message(
                msg, R @ compensated[0], R @ compensated[1], self.model.base_frame))
            self.prediction.publish(self.message(msg, *prediction))
            self.aligned.publish(self.message(msg, *aligned))
            self.published_count += 1
            self.performance.record('gravity_output', time.monotonic()-processing_started,
                                    tf_lookup_ms=(tf_finished-processing_started)*1000,
                                    queue_wait_ms=(processing_started-received_mono)*1000,
                                    source_stamp_ns=stamp)

    def log_performance(self):
        for line in self.performance.log_lines():
            self.get_logger().info(line)

    def bias_window(self, now):
        # Dynamic TF normally arrives slightly after the wrench. Select an
        # already acquired window instead of demanding TF for the newest sample
        # inside this synchronous service callback. Still use exact-time TF;
        # never substitute the latest transform or require end-effector motion.
        end = now-int(self.p['bias_capture_delay_sec']*1e9)
        start = end-int(self.p['bias_window_sec']*1e9)
        window = []
        for received, msg in self.bias_wrenches:
            if not start <= received <= now:
                continue
            stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
            if msg.header.frame_id != self.model.sensor_frame or stamp <= 0:
                raise ValueError('力数据 frame_id 不符或时间戳为零')
            if start <= stamp <= end:
                window.append((received, msg))
        if not window:
            raise ValueError('没有最近的力数据，请等待完整窗口')
        data = {key: [] for key in ('force_raw', 'torque_raw', 'quaternion_raw',
                                    'sample_timestamp_ns', 'receive_timestamp_ns')}
        for received, msg in window:
            stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
            if msg.header.frame_id != self.model.sensor_frame or stamp <= 0:
                raise ValueError('力数据 frame_id 不符或时间戳为零')
            _, quaternion = self.transform_at(stamp)
            f, t = msg.wrench.force, msg.wrench.torque
            for key, value in (
                ('force_raw', [f.x, f.y, f.z]), ('torque_raw', [t.x, t.y, t.z]),
                ('quaternion_raw', quaternion), ('sample_timestamp_ns', stamp),
                ('receive_timestamp_ns', received),
            ):
                data[key].append(value)
        tolerance = int(DEFAULTS['joint_sync_tolerance_sec']*1e9)
        lo, hi = min(data['sample_timestamp_ns']), max(data['sample_timestamp_ns'])
        # Check all joints received through the service call, including motion
        # after the latest (slower) wrench sample. Extra preceding joints may
        # cover a host-poll timestamp slightly earlier than its reception.
        joints = [(received, msg) for received, msg in self.bias_joints
                  if start <= received <= now or (
                      start-200_000_000-tolerance <= received < start
                      and lo-tolerance <= msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec <= hi+tolerance)]
        if len(joints) < 3:
            raise ValueError('缺少覆盖力数据窗口的 /joint_states，无法检查是否停稳')
        names = sorted(joints[0][1].name)
        if not names:
            raise ValueError('JointState 没有关节名称')
        data.update({key: [] for key in ('joint_timestamp_ns', 'joint_positions_raw', 'joint_velocities_raw')})
        for received, msg in joints:
            stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
            if stamp <= 0 or abs(received-stamp) > DEFAULTS['max_data_age_sec']*1e9:
                raise ValueError('JointState 时间戳为零或过期')
            if (len(set(msg.name)) != len(msg.name) or set(msg.name) != set(names)
                    or len(msg.position) != len(msg.name)
                    or (msg.velocity and len(msg.velocity) != len(msg.name))):
                raise ValueError('JointState 名称、位置或速度数组不匹配')
            lookup = {name: i for i, name in enumerate(msg.name)}
            data['joint_timestamp_ns'].append(stamp)
            data['joint_positions_raw'].append([msg.position[lookup[n]] for n in names])
            data['joint_velocities_raw'].append([msg.velocity[lookup[n]] if msg.velocity else np.nan for n in names])
        data = {key: np.asarray(values) for key, values in data.items()}
        data['capture_timestamp_ns'] = now
        data['window_end_timestamp_ns'] = end
        config = dict(DEFAULTS, window_sec=self.p['bias_window_sec'], min_samples=self.p['bias_min_samples'])
        return validate_window(data, config, []), names

    def recalibrate_bias(self, request, response):
        del request
        if self.p['require_bias_capture']:
            # The operator may have just changed the hardware zero. A failed
            # recapture must not silently keep publishing with the old bias.
            self.reference_ready = False
            self.pending.clear()
            self.publish_model_info()
        try:
            pose, names = self.bias_window(self.clock_ns())
            a = pose.arrays
            gravity = np.array([self.model.mass*(self.model.axis_rotation @ rotation(q).T @ self.model.gravity_base)
                                for q in a['quaternion_raw']])
            new_force = np.mean(a['force_raw']-gravity, axis=0)
            new_torque = np.mean(a['torque_raw']-np.cross(self.model.center, gravity), axis=0)
            audit = dict(
                schema_version=1, created_at=datetime.now().astimezone().isoformat(),
                calibration_file=self.model.report_path, fit_variant=self.model.variant,
                bias_revision=self.bias_revision+1, operator_no_contact=True,
                confirmation='operator called ~/recalibrate_bias for the entire recent window',
                bias_axes='measurement axes; before C.T transformation',
                old_force_bias_N=self.model.force_bias.tolist(), force_bias_N=new_force.tolist(),
                old_torque_bias_Nm=self.model.torque_bias.tolist(), torque_bias_Nm=new_torque.tolist(),
                mass_kg=self.model.mass, center_of_mass_measurement_m=self.model.center.tolist(),
                gravity_axis_rotation=self.model.axis_rotation.tolist(),
                gravity_base_m_s2=self.model.gravity_base.tolist(),
                base_frame=self.model.base_frame, sensor_frame=self.model.sensor_frame,
                input_topic=self.p['input_topic'], joint_state_topic=self.p['joint_state_topic'],
                window_sec=self.p['bias_window_sec'], sample_count=a['sample_count'],
                joint_names=names, joint_sample_count=a['joint_sample_count'],
                capture_timestamp_ns=a['capture_timestamp_ns'],
                window_end_timestamp_ns=a['window_end_timestamp_ns'],
                capture_delay_sec=self.p['bias_capture_delay_sec'],
                force_mean_N=a['force_mean'].tolist(), torque_mean_Nm=a['torque_mean'].tolist(),
                force_std_N=a['force_std'].tolist(), torque_std_Nm=a['torque_std'].tolist(),
                stability_metrics=pose.metrics,
            )
            content = json.dumps(audit, ensure_ascii=False, indent=2, allow_nan=False)
            root = Path(self.p['bias_output_dir']).expanduser().resolve()
            root.mkdir(parents=True, exist_ok=True)
            path = root / ('bias_update_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
            with path.open('x', encoding='utf-8') as stream:
                stream.write(content+'\n')
            # Apply only after validation and audit storage succeeded. No SDO
            # writes, mass/COM changes, or edits to the source fit report.
            self.model.force_bias, self.model.torque_bias = new_force, new_torque
            self.bias_revision += 1
            self.last_bias_update_file = str(path)
            self.reference_ready = True
            self.reference_activation_ns = self.clock_ns()
            self.reference_quaternion = a['quaternion_raw'][-1].tolist()
            self.pending.clear()  # Never apply this reference to pre-capture data.
            self.publish_model_info()
            response.success = True
            response.message = f'已用 {a["sample_count"]} 条静止数据建立参考：{path}。已开始实时重力补偿，无需移动末端；不要逐姿态归零。'
            self.get_logger().info(response.message)
        except (ValueError, OSError, TransformException) as exc:
            response.success = False
            response.message = f'零偏未更新：{exc}'
        return response

    def status(self, request, response):
        del request
        response.success = True
        response.message = json.dumps(dict(
            received=self.received_count, published=self.published_count,
            dropped=self.dropped_count, pending=len(self.pending), last_error=self.last_error,
            mass_kg=self.model.mass, fit_variant=self.model.variant,
            bias_revision=self.bias_revision, last_bias_update_file=self.last_bias_update_file,
            performance=self.performance.snapshot(),
            **self.reference_status(),
        ), ensure_ascii=False)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GravityCompensator()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ValueError, OSError, KeyError) as exc:
        raise SystemExit(f'重力补偿节点启动失败：{exc}') from None
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
