#!/usr/bin/env python3
"""Publish a parallel, startup-zeroed stream of an existing compensated wrench."""

from datetime import datetime
import json
import math
from pathlib import Path
import time
import uuid

import rclpy
from geometry_msgs.msg import WrenchStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .software_zero import StartupZero


class WrenchSoftwareZero(Node):
    def __init__(self, **kwargs):
        super().__init__('ft_wrench_software_zero', **kwargs)
        defaults = dict(
            input_topic='/kl6e/wrench_compensated',
            output_topic='/kl6e/wrench_compensated_zeroed',
            expected_frame='sensor_frame', enabled_on_start=True,
            warmup_sec=3., window_sec=4., min_samples=20,
            max_gap_sec=.5, max_data_age_sec=.5, force_std_max=.5, torque_std_max=.05,
            output_dir='ft_software_zero_data')
        for name, value in defaults.items():
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        self.p = {name: self.get_parameter(name).value for name in defaults}
        if not all(self.p[k].strip() for k in ('input_topic', 'output_topic', 'expected_frame', 'output_dir')):
            raise ValueError('input/output topics, expected_frame and output_dir must be nonempty')
        if self.resolve_topic_name(self.p['input_topic']) == self.resolve_topic_name(self.p['output_topic']):
            raise ValueError('input and output topics must differ')
        if not math.isfinite(self.p['max_data_age_sec']) or self.p['max_data_age_sec'] <= 0:
            raise ValueError('max_data_age_sec must be finite and positive')
        self.zero_settings = {k: self.p[k] for k in (
            'warmup_sec', 'window_sec', 'min_samples', 'max_gap_sec',
            'force_std_max', 'torque_std_max')}
        self.zero = StartupZero(**self.zero_settings)
        self.enabled = self.p['enabled_on_start']
        self.instance_id = uuid.uuid4().hex
        self.generation = 1
        self.activation_stamp_ns = 0
        self.reset_reason = 'startup'
        self.last_input_mono = None
        self.root = Path(self.p['output_dir']).expanduser().resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.audit_path = ''
        self.error = ''
        self.received = self.published = self.dropped = 0
        self.output = self.create_publisher(WrenchStamped, self.p['output_topic'], qos_profile_sensor_data)
        self.info = self.create_publisher(
            String, '~/zero_info', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.subscription = self.create_subscription(
            WrenchStamped, self.p['input_topic'], self.on_wrench, qos_profile_sensor_data)
        self.status_service = self.create_service(Trigger, '~/status', self.status)
        self.enable_service = self.create_service(SetBool, '~/set_enabled', self.set_enabled)
        self.restart_service = self.create_service(Trigger, '~/restart', self.restart)
        self.info_timer = self.create_timer(1., self.publish_info)
        self.publish_info()
        self.get_logger().info(
            f'{self.p["input_topic"]} -> {self.p["output_topic"]}；'
            f'收到连续有效数据后等待 {self.p["warmup_sec"]:g} 秒，'
            f'再用约 {self.p["window_sec"]:g} 秒稳定数据计算固定均值。')
        self.get_logger().warning(
            '启动置零期间请保持机器人停稳、无接触。稳定性检查不能识别恒定外力。'
            '每次启动或调用 ~/restart 时学习一次，之后固定扣除；'
            '传感器重启或上游参数变化后，请停稳并重新置零。')

    def describe(self):
        return dict(
            schema_version=2,
            phase='disabled' if not self.enabled else ('error' if self.error else self.zero.phase),
            enabled=self.enabled, instance_id=self.instance_id, generation=self.generation,
            activation_timestamp_ns=self.activation_stamp_ns, reset_reason=self.reset_reason,
            input_age_sec=None if self.last_input_mono is None else time.monotonic()-self.last_input_mono,
            input_fresh=self.last_input_mono is not None and
                time.monotonic()-self.last_input_mono <= self.p['max_data_age_sec'],
            input_topic=self.p['input_topic'], output_topic=self.p['output_topic'],
            frame_id=self.p['expected_frame'], parameters=self.p,
            offset_N_Nm=None if self.zero.offset is None else self.zero.offset.tolist(),
            window_std_N_Nm=None if self.zero.std is None else self.zero.std.tolist(),
            window_timestamp_ns=self.zero.window_stamps, sample_count=self.zero.sample_count,
            audit_file=self.audit_path, error=self.error,
            received=self.received, published=self.published, dropped=self.dropped,
            convention='output = compensated input - fixed startup mean; same stamp/frame and sensor origin')

    def publish_info(self):
        self.info.publish(String(data=json.dumps(self.describe(), ensure_ascii=False)))

    def status(self, _, response):
        response.success = self.enabled and bool(self.audit_path) and not self.error
        response.message = json.dumps(self.describe(), ensure_ascii=False)
        return response

    def reset_learning(self, reason):
        self.zero = StartupZero(**self.zero_settings)
        self.generation += 1
        self.activation_stamp_ns = self.get_clock().now().nanoseconds
        self.last_input_mono = None
        self.reset_reason = reason
        self.audit_path = self.error = ''

    def set_enabled(self, request, response):
        if self.enabled != request.data:
            self.enabled = request.data
            self.reset_learning('enabled' if self.enabled else 'disabled')
            self.publish_info()
            self.get_logger().info('软件置零已启用，等待新的稳定窗口。' if self.enabled else
                                   '软件置零已关闭，置零话题停止输出；上游数据继续运行。')
        response.success = True
        response.message = json.dumps(self.describe(), ensure_ascii=False)
        return response

    def restart(self, _, response):
        self.enabled = True
        self.reset_learning('restart_service')
        self.publish_info()
        self.get_logger().info('已接受重新置零请求；旧均值已清除，请保持停稳、无接触。')
        response.success = True  # Accepted, not yet ready; inspect phase/status.
        response.message = json.dumps(self.describe(), ensure_ascii=False)
        return response

    def on_wrench(self, msg):
        self.received += 1
        if not self.enabled or self.error:
            self.dropped += 1
            return
        stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        now = self.get_clock().now().nanoseconds
        was_ready, previous_phase = self.zero.offset is not None, self.zero.phase
        try:
            if self.activation_stamp_ns and stamp <= self.activation_stamp_ns:
                # Delayed DDS/TF messages from before the reset cannot enter the new window.
                self.dropped += 1
                return
            if msg.header.frame_id != self.p['expected_frame']:
                raise ValueError('input frame_id does not match expected_frame')
            if stamp <= 0 or now-stamp > self.p['max_data_age_sec']*1e9 or stamp-now > 50_000_000:
                raise ValueError('input timestamp is zero, stale or in the future')
            f, t = msg.wrench.force, msg.wrench.torque
            values = self.zero.add(stamp, msg.header.frame_id, [f.x, f.y, f.z, t.x, t.y, t.z])
            self.last_input_mono = time.monotonic()
        except ValueError as exc:
            self.zero.reject()
            self.dropped += 1
            self.get_logger().warning('本条不输出：'+str(exc), throttle_duration_sec=2.)
            if self.zero.phase != previous_phase:
                self.publish_info()
            return
        if not was_ready and self.zero.offset is not None:
            try:
                path = self.root/('software_zero_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
                record = self.describe()
                record.update(created_at=datetime.now().astimezone().isoformat(), audit_file=str(path))
                with path.open('x', encoding='utf-8') as stream:
                    json.dump(record, stream, ensure_ascii=False, indent=2, allow_nan=False)
                self.audit_path = str(path)
            except OSError as exc:
                self.error = '无法保存启动零偏，请修复输出目录并重启节点：'+str(exc)
                self.get_logger().error(self.error)
                self.publish_info()
                return
            self.get_logger().info(
                f'软件置零完成，使用 {self.zero.sample_count} 条数据；'
                f'固定均值 [Fx,Fy,Fz,Mx,My,Mz] = {self.zero.offset.tolist()}；'
                f'记录：{self.audit_path}。之后固定扣除，不随姿态或外力更新。')
        if values is not None:
            result = WrenchStamped()
            result.header = msg.header
            result.wrench.force.x, result.wrench.force.y, result.wrench.force.z = map(float, values[:3])
            result.wrench.torque.x, result.wrench.torque.y, result.wrench.torque.z = map(float, values[3:])
            self.output.publish(result)
            self.published += 1
        if self.zero.phase != previous_phase:
            self.publish_info()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WrenchSoftwareZero()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
