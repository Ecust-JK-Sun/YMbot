"""Nonblocking, explicitly requested gravity-reference capture for the monitor."""

import copy
import json
from queue import Empty, Full, Queue
import threading
import time

from std_srvs.srv import Trigger


class GravityControl:
    def __init__(self, node, history, name='/ft_gravity_compensator'):
        self.node, self.history = node, history
        self.lock = threading.Lock()
        self.queue = Queue(maxsize=1)
        self.pending = None
        self.next_status = 0.
        self.epoch = None
        self.minimum_revision = 1
        self.instance_id = None
        self.info = dict(available=False, busy=False, state={}, message='等待重力参考服务')
        self.clients = {key: node.create_client(Trigger, name+'/'+suffix) for key, suffix in
                        [('capture', 'recalibrate_bias'), ('status', 'status')]}
        self.timer = node.create_timer(.1, self.tick)

    def snapshot(self):
        with self.lock:
            info = copy.deepcopy(self.info)
            state = info['state']
            info['reference_usable'] = bool(state.get('reference_ready')
                                            and state.get('bias_revision', 0) >= self.minimum_revision)
            return info

    def request_reference(self):
        with self.lock:
            if not self.info['available'] or self.info['busy']:
                return False
            try:
                self.queue.put_nowait('capture')
            except Full:
                return False
            self.info.update(busy=True, message='正在建立当前无接触重力参考；请保持静止')
            self.minimum_revision = max(self.minimum_revision, self.info['state'].get('bias_revision', 0)+1)
        return True

    def accepts_stamp(self, stamp):
        info = self.snapshot()
        state = info['state']
        return bool(info['reference_usable']
                    and stamp > state.get('reference_activation_ns', 0))

    def update_state(self, state):
        if not isinstance(state, dict):
            raise ValueError('gravity status must be an object')
        epoch = (state.get('instance_id'), state.get('bias_revision'), state.get('reference_ready'))
        if epoch != self.epoch:
            for source in ('compensated', 'base'):
                self.history.clear_source(source)
            self.epoch = epoch
        with self.lock:
            instance = state.get('instance_id')
            if instance is not None:
                if self.instance_id is not None and instance != self.instance_id:
                    self.minimum_revision = 1
                self.instance_id = instance
            self.info['state'] = state

    def tick(self):
        now = time.monotonic()
        with self.lock:
            self.info['available'] = all(c.service_is_ready() for c in self.clients.values())
        if self.pending is not None:
            client, future, deadline, command = self.pending
            if not future.done() and now < deadline:
                return
            try:
                if not future.done():
                    client.remove_pending_request(future)
                    raise TimeoutError('重力参考请求结果未确认；请查看状态，不会自动重试置零')
                response = future.result()
                if command == 'status':
                    self.update_state(json.loads(response.message))
                else:
                    if response.success:
                        # Reject old cached compensated samples until the new
                        # activation timestamp is obtained from status.
                        self.update_state({})
                    with self.lock:
                        self.info['message'] = response.message
                    self.next_status = 0.
            except Exception as exc:
                with self.lock:
                    self.info['message'] = str(exc)
            with self.lock:
                self.info['busy'] = not self.queue.empty()
            self.pending = None
            return
        try:
            command = self.queue.get_nowait()
        except Empty:
            if now < self.next_status:
                return
            command = 'status'
            self.next_status = now+.5
        client = self.clients[command]
        if not client.service_is_ready():
            with self.lock:
                self.info.update(busy=False, message='重力参考服务不可用')
            return
        try:
            future = client.call_async(Trigger.Request())
            self.pending = (client, future, now+3., command)
        except Exception as exc:
            with self.lock:
                self.info.update(busy=False, message=str(exc))

    def close(self):
        self.timer.cancel()
        if self.pending is not None:
            client, future, _, _ = self.pending
            client.remove_pending_request(future)
            self.pending = None
