"""ROS supervisor for the existing stable PDO -> low-pass -> gravity -> zero chain."""

import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import WrenchStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .pipeline_config import load_profile
from .pipeline_runtime import PipelineRuntime
from ft_sensor_calibration.gravity_model import load_model


class ForcePipeline(Node):
    def __init__(self, runtime_factory=PipelineRuntime, **kwargs):
        super().__init__('ft_force_pipeline', **kwargs)
        readonly = ParameterDescriptor(read_only=True)
        self.declare_parameter('config_file', '', readonly)
        self.declare_parameter('enable_monitor', 'auto', readonly)
        monitor = self.get_parameter('enable_monitor').value.lower()
        if monitor not in ('auto', 'true', 'false'):
            raise ValueError('enable_monitor must be auto, true or false')
        self.config = load_profile(self.get_parameter('config_file').value,
                                   None if monitor == 'auto' else monitor == 'true')
        if os.geteuid() == 0:
            raise ValueError('请以普通用户启动统一入口；先配置设备访问与实时调度额度')
        model = load_model(self.config['gravity']['calibration_file'], self.config['gravity']['fit_variant'])
        if model.sensor_frame != self.config['frame_id']:
            raise ValueError('profile frame_id does not match calibration reference frame')
        self.runtime = runtime_factory(self.config)
        self.last_data = {}
        self.zero_state = {}
        self.gravity_state = {}
        self.discovery_until = time.monotonic()+1.
        self.begun = False
        self.last_message = ''
        self.state_pub = self.create_publisher(
            String, '~/state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.status_service = self.create_service(Trigger, '~/status', self.status)
        self.subscriptions_ = [self.create_subscription(
            WrenchStamped, self.config['topics'][name], lambda msg, n=name: self.on_wrench(n, msg),
            qos_profile_sensor_data) for name in ('raw', 'filtered', 'compensated', 'zeroed')]
        self.zero_info_sub = self.create_subscription(
            String, '/ft_wrench_software_zero/zero_info', self.on_zero_info,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.gravity_info_sub = self.create_subscription(
            String, '/ft_gravity_compensator/model_info', self.on_gravity_info,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.timer = self.create_timer(.05, self.tick)
        self.info_timer = self.create_timer(1., self.publish_state)
        self.get_logger().info('统一管理器启动；日志目录：'+str(self.runtime.session_dir))
        self.publish_state()

    def on_wrench(self, name, msg):
        stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds-stamp)/1e9
        f, t = msg.wrench.force, msg.wrench.torque
        if (stamp > 0 and -.05 <= age <= self.config['data_timeout_sec'] and
                msg.header.frame_id == self.config['frame_id'] and
                all(math.isfinite(v) for v in (f.x, f.y, f.z, t.x, t.y, t.z))):
            self.last_data[name] = time.monotonic()

    def on_zero_info(self, msg):
        try:
            value = json.loads(msg.data)
            if isinstance(value, dict):
                self.zero_state = value
        except (ValueError, TypeError):
            pass

    def on_gravity_info(self, msg):
        try:
            value = json.loads(msg.data)
            if isinstance(value, dict):
                self.gravity_state = value
        except (ValueError, TypeError):
            pass

    def tick(self):
        try:
            if not self.begun:
                if time.monotonic() < self.discovery_until:
                    return
                conflicts = [topic for topic in self.config['topics'].values()
                             if self.get_publishers_info_by_topic(topic)]
                if conflicts:
                    self.runtime.fault('检测到已有力话题发布者，不接管旧进程：'+', '.join(conflicts))
                    self.begun = True
                else:
                    self.runtime.begin()
                    self.begun = True
            self.runtime.tick()
        except Exception as exc:
            self.runtime.fault(str(exc))
        state = self.describe()
        message = state['phase']+': '+state['message']
        if message != self.last_message:
            self.get_logger().info(message)
            self.last_message = message
            self.publish_state()

    def describe(self):
        state = self.runtime.describe()
        now = time.monotonic()
        ages = {key: None if key not in self.last_data else now-self.last_data[key]
                for key in ('raw', 'filtered', 'compensated', 'zeroed')}
        fresh = {key: age is not None and age <= self.config['data_timeout_sec'] for key, age in ages.items()}
        if state['phase'] == 'running':
            if not fresh['raw'] or not fresh['filtered']:
                state.update(phase='waiting_force', message='等待有效 PDO 原始/滤波数据，查看采集与转发日志')
            elif (self.gravity_state.get('require_bias_capture')
                  and not self.gravity_state.get('reference_ready')):
                state.update(phase='waiting_gravity_reference',
                             message='停稳、无接触至少 5 秒后，在界面点击建立重力参考')
            elif not fresh['compensated']:
                state.update(phase='waiting_compensation', message='等待有效补偿数据，检查机器人 TF 和 gravity.log')
            elif self.zero_state.get('enabled') is False:
                state.update(phase='running_zero_disabled', message='补偿数据正常；软件置零已关闭')
            elif self.zero_state.get('error'):
                state.update(phase='zero_error', message=self.zero_state['error'])
            elif self.zero_state.get('phase') == 'ready' and fresh['zeroed']:
                state.update(phase='ready', message='原始、滤波、补偿及软件置零数据均有效')
            else:
                state.update(phase='waiting_zero', message='软件置零：'+self.zero_state.get('phase', '等待状态'))
        state.update(topic_age_sec=ages, topic_fresh=fresh, software_zero=self.zero_state,
                     gravity_reference=self.gravity_state)
        return state

    def status(self, _, response):
        state = self.describe()
        response.success = state['phase'] == 'ready'
        response.message = json.dumps(state, ensure_ascii=False)
        return response

    def publish_state(self):
        self.state_pub.publish(String(data=json.dumps(self.describe(), ensure_ascii=False)))

    def destroy_node(self):
        if getattr(self, 'runtime', None) is not None:
            self.runtime.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ForcePipeline()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
