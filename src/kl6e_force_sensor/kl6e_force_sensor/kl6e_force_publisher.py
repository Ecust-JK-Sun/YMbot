#!/usr/bin/env python3
"""Publish KL6E SDO readings as ROS 2 WrenchStamped; never zero the sensor.

header.stamp is the HOST polling midpoint, not a hardware acquisition timestamp.
Six sequential SDO uploads are suitable for stationary sampling, not fast control.
The main topic is low-pass filtered by default; raw_topic preserves each raw group.
"""

import math
import shutil
import time
from types import SimpleNamespace

import rclpy
from geometry_msgs.msg import WrenchStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Float64

from .kl6e_force_logger import read_sdo
from .lowpass import WrenchLowPass


DEFAULTS = {
    'wrench_topic': '/kl6e/wrench',
    'raw_topic': '/kl6e/wrench_raw',
    'frame_id': 'sensor_frame',
    'rate_hz': 20.0,
    'master': 0,
    'position': 0,
    'timeout_sec': 0.2,
    'max_read_duration_sec': 0.1,
    'ethercat_executable': 'ethercat',
    'lowpass_enabled': True,
    'lowpass_cutoff_hz': 1.0,
    'lowpass_reset_gap_sec': 0.5,
}


def make_wrench(values, frame_id, stamp):
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        raise ValueError('six finite force/torque values are required')
    msg = WrenchStamped()
    msg.header.stamp, msg.header.frame_id = stamp, frame_id
    msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = values[:3]
    msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = values[3:]
    return msg


class KL6EForcePublisher(Node):
    def __init__(self, **kwargs):
        super().__init__('kl6e_force_publisher', **kwargs)
        for name, default in DEFAULTS.items():
            self.declare_parameter(name, default, ParameterDescriptor(read_only=True))
        p = {name: self.get_parameter(name).value for name in DEFAULTS}
        for key in ('rate_hz', 'timeout_sec', 'max_read_duration_sec'):
            if not math.isfinite(p[key]) or p[key] <= 0:
                raise ValueError(f'{key} must be finite and positive')
        if p['master'] < 0 or p['position'] < 0:
            raise ValueError('master and position must be nonnegative')
        if not all(p[k].strip() for k in ('wrench_topic', 'raw_topic', 'frame_id')):
            raise ValueError('wrench_topic, raw_topic and frame_id must be nonempty')
        if self.resolve_topic_name(p['wrench_topic']) == self.resolve_topic_name(p['raw_topic']):
            raise ValueError('wrench_topic and raw_topic must differ')
        self.lowpass = WrenchLowPass(p['lowpass_cutoff_hz'], p['lowpass_reset_gap_sec'])
        if self.get_parameter('use_sim_time').value:
            raise ValueError('hardware polling requires use_sim_time=false')
        executable = shutil.which(p['ethercat_executable'])
        if executable is None:
            raise ValueError('ethercat executable not found; set ethercat_executable')
        self.p = p
        self.sdo_args = SimpleNamespace(
            ethercat=executable, master=p['master'], position=p['position'],
            timeout=p['timeout_sec'])
        self.publisher = self.create_publisher(
            WrenchStamped, p['wrench_topic'], qos_profile_sensor_data)
        self.raw_publisher = self.create_publisher(
            WrenchStamped, p['raw_topic'], qos_profile_sensor_data)
        self.duration_publisher = self.create_publisher(Float64, '~/read_duration_sec', 10)
        self.published_count = 0
        self.dropped_count = 0
        self.period = 1.0 / p['rate_hz']
        self.timer = self.create_timer(self.period, self.poll)
        self.get_logger().info(
            f'SDO master={p["master"]}, position={p["position"]} -> '
            f'{p["wrench_topic"]} [geometry_msgs/msg/WrenchStamped], '
            f'frame={p["frame_id"]}, target={p["rate_hz"]:g}Hz')
        self.get_logger().info(
            f'一阶低通 {"开启" if p["lowpass_enabled"] else "关闭"}，'
            f'cutoff={p["lowpass_cutoff_hz"]:g}Hz；未滤波数据 -> {p["raw_topic"]}。'
            '六轴只读取一次，使用实际采样间隔计算滤波系数。')
        self.get_logger().warning(
            '时间戳为主机六轴读取时间中点，硬件采样时间未知。六轴 SDO 依次读取；'
            '仅适用于静止采样。请核实 N/Nm、物理轴和符号。'
            '连接采集包时设置 wrench_stamp_source:=host_poll_midpoint。')

    def poll(self):
        begin_mono = time.monotonic()
        begin_ros = self.get_clock().now().nanoseconds
        try:
            values = [read_sdo(self.sdo_args, subindex, 'float') for subindex in range(3, 9)]
            end_mono = time.monotonic()
            elapsed = end_mono - begin_mono
            end_ros = self.get_clock().now().nanoseconds
            self.duration_publisher.publish(Float64(data=elapsed))
            if elapsed > self.p['max_read_duration_sec']:
                raise ValueError(
                    f'六轴读取耗时 {elapsed:.3f}s，超过 '
                    f'max_read_duration_sec={self.p["max_read_duration_sec"]:g}s')
            if begin_ros <= 0 or end_ros < begin_ros or abs(
                    (end_ros-begin_ros)/1e9 - elapsed) > 0.05:
                raise ValueError('主机时钟未就绪或读取期间发生跳变')
            stamp = Time(nanoseconds=(begin_ros+end_ros)//2,
                         clock_type=self.get_clock().clock_type).to_msg()
            raw = make_wrench(values, self.p['frame_id'], stamp)
            filtered_values = self.lowpass.update(values, (begin_mono+end_mono)/2) \
                if self.p['lowpass_enabled'] else values
            filtered = make_wrench(filtered_values, self.p['frame_id'], stamp)
            self.raw_publisher.publish(raw)
            self.publisher.publish(filtered)
            self.published_count += 1
        except (RuntimeError, OSError, ValueError) as exc:
            self.dropped_count += 1
            self.get_logger().warning(f'本组不发布：{exc}', throttle_duration_sec=2.0)
        finally:
            # Start a fresh period after overruns; do not catch up missed timer slots.
            if time.monotonic() - begin_mono > self.period:
                self.timer.reset()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = KL6EForcePublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ValueError, OSError) as exc:
        raise SystemExit(f'力传感器发布节点启动失败：{exc}') from None
    finally:
        if node is not None:
            node.get_logger().info(
                f'已发布 {node.published_count} 组，丢弃 {node.dropped_count} 组。')
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
