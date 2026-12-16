#!/usr/bin/env python3
"""Capture recent stationary sensor windows; service call confirms no contact."""

from collections import deque
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Wrench, WrenchStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, Float64MultiArray
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .samples import DEFAULTS, Session, validate_config, validate_window


TYPES = {
    'geometry_msgs/msg/WrenchStamped': WrenchStamped,
    'geometry_msgs/msg/Wrench': Wrench,
    'std_msgs/msg/Float32MultiArray': Float32MultiArray,
    'std_msgs/msg/Float64MultiArray': Float64MultiArray,
}


def stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class StaticCollector(Node):
    def __init__(self, **kwargs):
        super().__init__('ft_gravity_collector', **kwargs)
        for key, default in DEFAULTS.items():
            # Empty YAML arrays need an explicit type in rclpy.
            self.declare_parameter(key, Parameter.Type.STRING_ARRAY if key == 'joint_names' else default)
        self.p = {key: self.get_parameter_or(key).value for key in DEFAULTS}
        self.p['joint_names'] = self.p['joint_names'] or []
        validate_config(self.p)
        if (self.p['wrench_stamp_source'] != 'sensor_header'
                and self.get_parameter('use_sim_time').value):
            raise ValueError('host wrench timestamps require use_sim_time=false')
        if self.p['wrench_type'] not in TYPES:
            raise ValueError('unsupported wrench_type; supported: ' + ', '.join(TYPES))
        self.session = Session(self.p)
        self.wrenches = deque(maxlen=20000)
        self.joints = deque(maxlen=20000)
        self.last_clock = None
        self.warned_missing_joint_velocity = False
        self.tf_buffer = Buffer(cache_time=Duration(
            seconds=max(10.0, self.p['window_sec'] + self.p['capture_delay_sec'] + 2)))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.wrench_sub = self.create_subscription(
            TYPES[self.p['wrench_type']], self.p['wrench_topic'], self.on_wrench,
            qos_profile_sensor_data)
        self.joint_sub = self.create_subscription(
            JointState, self.p['joint_state_topic'], self.on_joint, qos_profile_sensor_data)
        self.capture_service = self.create_service(Trigger, '~/capture', self.capture)
        self.status_service = self.create_service(Trigger, '~/status', self.status)
        self.add_on_set_parameters_callback(self.check_parameter_update)
        self.get_logger().info(
            f'Collecting {self.p["wrench_topic"]} ({self.p["wrench_type"]}), '
            f'TF {self.p["base_frame"]} <- {self.p["sensor_frame"]}; '
            f'window={self.p["window_sec"]:g}s, delay={self.p["capture_delay_sec"]:g}s; '
            f'output: {self.session.path}')
        self.get_logger().info(
            f'Gravity in {self.p["base_frame"]}: {self.p["gravity_base"]} m/s²; '
            'frame axes must match the measurement axes; no extra axis correction is applied.')
        self.get_logger().warning(
            '调用 ~/capture 表示操作者已确认当前窗口内无外部接触。'
            '请核实 N/Nm、物理轴方向及符号；软件稳定性检查不能识别恒定接触力。')
        if self.p['wrench_type'] != 'geometry_msgs/msg/WrenchStamped':
            self.get_logger().warning(
                '输入没有 header：使用 ROS 接收时间查询 TF；sensor_timestamp_ns=-1，'
                '无法验证传感器真实采样延迟。数组顺序必须是 Fx,Fy,Fz,Mx,My,Mz。')

    def check_parameter_update(self, parameters):
        changed = any(p.name in DEFAULTS for p in parameters)
        return SetParametersResult(
            successful=not changed,
            reason='采集会话参数固定；修改参数请重启节点。' if changed else '')

    def now_ns(self):
        now = self.get_clock().now().nanoseconds
        if self.last_clock is not None and now < self.last_clock:
            self.wrenches.clear()
            self.joints.clear()
            self.tf_buffer.clear()
            self.get_logger().warning('ROS 时钟倒退，已清空采样和 TF 缓存，请重新等待完整窗口。')
        self.last_clock = now
        return now

    def trim(self, queue, now):
        keep_ns = int((self.p['window_sec'] + self.p['capture_delay_sec'] + 2*self.p['max_data_age_sec']
                       + 2*self.p['joint_sync_tolerance_sec'] + 1) * 1e9)
        while queue and queue[0][0] < now - keep_ns:
            queue.popleft()

    def on_wrench(self, msg):
        now = self.now_ns()
        self.wrenches.append((now, msg))
        self.trim(self.wrenches, now)

    def on_joint(self, msg):
        now = self.now_ns()
        self.joints.append((now, msg))
        self.trim(self.joints, now)

    def extract_wrench(self, received, msg):
        sensor_time = -1
        if isinstance(msg, WrenchStamped):
            if msg.header.frame_id != self.p['sensor_frame']:
                raise ValueError(
                    f'wrench frame {msg.header.frame_id!r} != sensor_frame '
                    f'{self.p["sensor_frame"]!r}; correct driver/TF configuration')
            header_time = stamp_ns(msg.header.stamp)
            if header_time <= 0:
                raise ValueError('WrenchStamped has missing/zero sensor timestamp')
            wrench = msg.wrench
            sensor_time = header_time if self.p['wrench_stamp_source'] == 'sensor_header' else -1
            return (
                [wrench.force.x, wrench.force.y, wrench.force.z],
                [wrench.torque.x, wrench.torque.y, wrench.torque.z],
                sensor_time, header_time,
            )
        if isinstance(msg, Wrench):
            force = [msg.force.x, msg.force.y, msg.force.z]
            torque = [msg.torque.x, msg.torque.y, msg.torque.z]
        else:
            if len(msg.data) != 6:
                raise ValueError('wrench array must contain exactly Fx,Fy,Fz,Mx,My,Mz')
            force, torque = msg.data[:3], msg.data[3:]
        return force, torque, sensor_time, sensor_time if sensor_time >= 0 else received

    def build_window(self, now):
        p = self.p
        # Leave time for TF and JointState callbacks to catch up. Never block a
        # single-threaded executor waiting for messages inside this service.
        end = now - int(p['capture_delay_sec'] * 1e9)
        start = end - int(p['window_sec'] * 1e9)
        if not self.wrenches or not 0 <= now-self.wrenches[-1][0] <= p['max_data_age_sec']*1e9:
            raise ValueError('no recent wrench data or stream is stale; check topic/type/publisher')
        data = {k: [] for k in (
            'force_raw', 'torque_raw', 'sensor_timestamp_ns', 'sample_timestamp_ns',
            'receive_timestamp_ns', 'tf_timestamp_ns', 'quaternion_raw')}
        for received, msg in self.wrenches:
            if not start - int(p['max_data_age_sec'] * 1e9) <= received <= now:
                continue
            force, torque, sensor_time, effective_time = self.extract_wrench(received, msg)
            if not start <= effective_time <= end:
                continue
            # Historical TF only. Never replace an unavailable transform by latest TF.
            tf = self.tf_buffer.lookup_transform(
                p['base_frame'], p['sensor_frame'],
                Time(nanoseconds=effective_time, clock_type=self.get_clock().clock_type))
            q = tf.transform.rotation
            tf_time = stamp_ns(tf.header.stamp)
            if tf_time not in (0, effective_time):
                raise ValueError('TF lookup returned an unexpected timestamp')
            for key, value in (
                ('force_raw', force), ('torque_raw', torque),
                ('sensor_timestamp_ns', sensor_time), ('sample_timestamp_ns', effective_time),
                ('receive_timestamp_ns', received), ('tf_timestamp_ns', tf_time),
                ('quaternion_raw', [q.x, q.y, q.z, q.w]),
            ):
                data[key].append(value)
        if not data['sample_timestamp_ns']:
            raise ValueError('no wrench samples in the requested time window')
        lo, hi = min(data['sample_timestamp_ns']), max(data['sample_timestamp_ns'])
        tolerance = int(p['joint_sync_tolerance_sec'] * 1e9)
        # Filter by receipt as well so an old/stale header cannot silently contribute.
        joint_window = [(t, msg) for t, msg in self.joints
                        if start - int(p['max_data_age_sec']*1e9) - tolerance <= t <= now
                        and min(start, lo) - tolerance <= stamp_ns(msg.header.stamp)
                        <= max(end, hi) + tolerance]
        if len(joint_window) < 3:
            raise ValueError('need at least three timestamped JointStates covering the window')
        names = (self.session.joint_names or p['joint_names']
                 or sorted(joint_window[0][1].name))
        if not names:
            raise ValueError('JointState has no joint names')
        joint_data = {k: [] for k in (
            'joint_positions_raw', 'joint_velocities_raw', 'joint_timestamp_ns',
            'joint_receive_timestamp_ns')}
        for received, msg in joint_window:
            timestamp = stamp_ns(msg.header.stamp)
            if timestamp <= 0 or abs(received-timestamp)/1e9 > p['max_data_age_sec']:
                raise ValueError('JointState header timestamp is zero or stale; check clocks')
            if len(set(msg.name)) != len(msg.name) or len(msg.position) != len(msg.name):
                raise ValueError('JointState has duplicate names or missing positions')
            if not p['joint_names'] and set(msg.name) != set(names):
                raise ValueError('JointState schema changed; use joint_names to select joints')
            lookup = {name: i for i, name in enumerate(msg.name)}
            if not set(names).issubset(lookup):
                raise ValueError('JointState is missing required joints')
            if msg.velocity and len(msg.velocity) != len(msg.name):
                raise ValueError('JointState velocity length does not match joint names')
            if any(math.isinf(v) for v in msg.velocity):
                raise ValueError('JointState velocity contains infinity')
            # Position-only hardware may publish a full velocity array filled with
            # NaN. Preserve those missing values; the core always checks dq/dt.
            velocities = [msg.velocity[lookup[n]] if msg.velocity else np.nan for n in names]
            if any(math.isnan(v) for v in velocities) and not self.warned_missing_joint_velocity:
                self.get_logger().warning(
                    '部分关节未提供速度（空数组或 NaN），将保留缺失值；'
                    '继续通过位置差分、位置变化及 TF 检查静止性，有效速度仍参与检查。')
                self.warned_missing_joint_velocity = True
            joint_data['joint_positions_raw'].append([msg.position[lookup[n]] for n in names])
            joint_data['joint_velocities_raw'].append(velocities)
            joint_data['joint_timestamp_ns'].append(timestamp)
            joint_data['joint_receive_timestamp_ns'].append(received)
        data.update(joint_data)
        for key, values in data.items():
            data[key] = np.asarray(values, dtype=np.int64 if key.endswith('_ns') else float)
        data['capture_timestamp_ns'] = now
        data['window_start_timestamp_ns'] = start
        data['window_end_timestamp_ns'] = end
        return validate_window(data, p, self.session.poses), names

    def capture(self, request, response):
        del request
        try:
            if len(self.session.poses) >= self.p['max_captures']:
                raise ValueError('maximum 20/configured max poses reached; start a new session')
            pose, names = self.build_window(self.now_ns())
            path = self.session.save(pose, names)
            count = len(self.session.poses)
            message = f'已保存 {count}/{self.p["target_captures"]} 组：{path}。'
            if count < self.p['min_captures']:
                message += f' 尚未达到最低 {self.p["min_captures"]} 组，请继续采集。'
            elif count < self.p['target_captures']:
                message += ' 已达到最低组数，建议继续到目标组数。'
            else:
                message += ' 已达到目标组数。'
            response.success, response.message = True, message
            self.get_logger().info(message)
        except (ValueError, TransformException, OSError) as exc:
            response.success = False
            response.message = f'本次未保存：{exc}'
            self.get_logger().warning(response.message)
        return response

    def status(self, request, response):
        del request
        now = self.now_ns()
        age = (now-self.wrenches[-1][0])/1e9 if self.wrenches else None
        response.success = True
        response.message = (
            f'accepted={len(self.session.poses)}, min={self.p["min_captures"]}, '
            f'target={self.p["target_captures"]}, max={self.p["max_captures"]}; '
            f'buffered_wrenches={len(self.wrenches)}, latest_age_sec={age}; '
            f'output={self.session.path}')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = StaticCollector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            count = len(node.session.poses)
            node.get_logger().info(f'会话结束，已保存 {count} 组：{node.session.path}')
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
