"""Queued nonblocking ROS service calls; the GUI reads snapshots under a short lock."""

import copy
import json
from queue import Empty, Full, Queue
import threading
import time

from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


class ZeroControl:
    def __init__(self, node, history, zero_node='/ft_wrench_software_zero', pipeline_node='/ft_force_pipeline'):
        self.node, self.history = node, history
        self.lock = threading.Lock()
        self.queue = Queue(maxsize=4)
        self.pending = None
        self.next_status = 0.
        self.status = dict(available=False, busy=False, state={}, pipeline={}, message='等待软件置零服务')
        self.epoch = None
        self.clients = {
            'enable': node.create_client(SetBool, zero_node+'/set_enabled'),
            'restart': node.create_client(Trigger, zero_node+'/restart'),
            'status': node.create_client(Trigger, zero_node+'/status')}
        self.pipeline_sub = node.create_subscription(
            String, pipeline_node+'/state', self.on_pipeline,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.timer = node.create_timer(.05, self.tick)

    def snapshot(self):
        with self.lock:
            return copy.deepcopy(self.status)

    def request(self, command, enabled=None):
        if command not in ('enable', 'restart'):
            raise ValueError('unknown software-zero command')
        with self.lock:
            if self.status['busy'] or not self.status['available']:
                return False
            try:
                self.queue.put_nowait((command, enabled))
            except Full:
                return False
            self.status.update(busy=True, message='请求已排队，等待软件置零节点响应')
        return True

    def accepts_zero_stamp(self, stamp):
        with self.lock:
            cutoff = self.status['state'].get('activation_timestamp_ns', 0)
            return not cutoff or stamp > cutoff

    def on_pipeline(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                with self.lock:
                    self.status['pipeline'] = data
        except (ValueError, TypeError):
            pass

    def update_state(self, data):
        if not isinstance(data, dict):
            raise ValueError('software-zero status must be an object')
        epoch = (data.get('instance_id'), data.get('generation'))
        if self.epoch is not None and epoch != self.epoch:
            self.history.clear_source('zeroed')
        self.epoch = epoch
        with self.lock:
            self.status['state'] = data

    def tick(self):
        now = time.monotonic()
        available = all(client.service_is_ready() for client in self.clients.values())
        with self.lock:
            self.status['available'] = available
        if self.pending is not None:
            client, future, deadline, command = self.pending
            if future.done() or now >= deadline:
                try:
                    if not future.done():
                        client.remove_pending_request(future)
                        raise TimeoutError('请求结果未确认，请检查节点状态；不会自动重复执行置零')
                    response = future.result()
                    self.update_state(json.loads(response.message))
                    message = ('请求已接受；按当前状态判断是否就绪' if response.success else '节点尚未就绪')
                    if command != 'status' and not response.success:
                        message = '请求未执行：'+response.message
                except Exception as exc:
                    message = str(exc)
                with self.lock:
                    self.status.update(busy=not self.queue.empty(), message=message)
                self.pending = None
            return
        try:
            command, enabled = self.queue.get_nowait()
        except Empty:
            if now < self.next_status:
                return
            command, enabled = 'status', None
            self.next_status = now+1.
        client = self.clients[command]
        if not client.service_is_ready():
            with self.lock:
                self.status.update(busy=False, message='软件置零服务不可用')
            return
        request = SetBool.Request(data=bool(enabled)) if command == 'enable' else Trigger.Request()
        try:
            future = client.call_async(request)
            self.pending = (client, future, now+3., command)
        except Exception as exc:
            with self.lock:
                self.status.update(busy=False, message=str(exc))

    def close(self):
        self.timer.cancel()
        if self.pending is not None:
            client, future, _, _ = self.pending
            client.remove_pending_request(future)
            self.pending = None
