"""Loopback-only ROS 2 and TCP integration tests for the chassis."""

import csv
import math
import os
from pathlib import Path
import re
import signal
import socket
import struct
import subprocess
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage


FRAME = re.compile(
    rb'/api/joy_control\?angular_velocity=(-?\d+\.\d{6})&linear_velocity=(-?\d+\.\d{6})'
)
STOP = (0.0, 0.0)


class LoopbackChassis:
    def __init__(self):
        self.listener = socket.create_server(('127.0.0.1', 0))
        self.listener.setblocking(False)
        self.peer = None
        self.buffer = b''
        self.commands = []
        self.connections = 0

    def poll(self):
        if self.peer is None:
            try:
                self.peer, _ = self.listener.accept()
            except BlockingIOError:
                return
            self.peer.setblocking(False)
            self.connections += 1

        try:
            data = self.peer.recv(4096)
        except BlockingIOError:
            return
        if not data:
            self.drop()
            return
        self.buffer += data
        while match := FRAME.match(self.buffer):
            angular, linear = map(float, match.groups())
            self.commands.append((linear, angular))
            self.buffer = self.buffer[match.end():]
        if len(self.buffer) > 100:
            raise AssertionError(f'unexpected chassis protocol bytes: {self.buffer!r}')

    def drop(self):
        if self.peer is not None:
            self.peer.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('ii', 1, 0))
            self.peer.close()
        self.peer = None
        self.buffer = b''

    def close(self):
        self.drop()
        self.listener.close()


class ChassisIntegrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ['ROS_DOMAIN_ID'] = '178'
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        os.environ.pop('ROS_STATIC_PEERS', None)
        rclpy.init()
        cls.addClassCleanup(rclpy.try_shutdown)
        cls.binaries = Path(get_package_prefix('chassis_driver_node')) / 'lib/chassis_driver_node'

    def setUp(self):
        self.temp_dir = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.name = f'chassis_test_{os.getpid()}_{self._testMethodName}'
        self.command_topic = f'/{self.name}/velocity'
        self.status_topic = f'/{self.name}/chassis_driver_node/connected'
        self.odom_topic = f'/{self.name}/odom'
        self.tf_topic = f'/{self.name}/tf'
        self.chassis = LoopbackChassis()
        self.addCleanup(self.chassis.close)
        self.node = rclpy.create_node(f'{self.name}_observer')
        self.addCleanup(self.node.destroy_node)
        self.status = []
        self.node.create_subscription(Bool, self.status_topic, self.on_status, 10)
        self.feedback = None
        self.start_process(
            'chassis_driver_node', '--ros-args', '-r', f'__ns:=/{self.name}',
            '-p', 'server_address:=127.0.0.1',
            '-p', f'server_port:={self.chassis.listener.getsockname()[1]}',
            '-p', f'key_vel_move_base_topic:={self.command_topic}',
        )
        self.wait_for(lambda: self.status and self.status[-1] and self.chassis.commands)
        self.assertEqual(self.chassis.commands, [STOP])

    def start_process(self, executable, *args):
        log_path = self.temp_dir / f'{executable}.log'
        with log_path.open('w') as log:
            process = subprocess.Popen(
                [self.binaries / executable, *args], stdout=log, stderr=subprocess.STDOUT)
        self.addCleanup(self.stop_process, process)
        return process, log_path

    @staticmethod
    def stop_process(process):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2)

    def on_status(self, msg):
        self.status.append(msg.data)

    def step(self):
        self.chassis.poll()
        if self.feedback:
            self.feedback()
        rclpy.spin_once(self.node, timeout_sec=0.02)

    def wait_for(self, condition, *, timeout=6):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.step()
            if condition():
                return
        logs = '\n'.join(path.read_text() for path in self.temp_dir.glob('*.log'))
        self.fail(f'timed out. TCP commands: {self.chassis.commands[-10:]}\n{logs}')

    def run_for(self, duration):
        end = time.monotonic() + duration
        self.wait_for(lambda: time.monotonic() >= end, timeout=duration + 1)

    def runner(self, *args):
        return self.start_process(
            'chassis_motion_test', '--execute', '--cmd-topic', self.command_topic,
            '--status-topic', self.status_topic, *args)

    def test_velocity_zero_timeout_and_reconnect(self):
        publisher = self.node.create_publisher(Twist, self.command_topic, 1)
        self.wait_for(lambda: publisher.get_subscription_count() == 1)

        def publish(linear=0.0, angular=0.0):
            msg = Twist()
            msg.linear.x, msg.angular.z = linear, angular
            publisher.publish(msg)

        publish(linear=0.08)
        self.wait_for(lambda: self.chassis.commands[-1] == (0.08, 0.0))
        publish()
        self.wait_for(lambda: self.chassis.commands[-1] == STOP, timeout=0.25)

        sent_at = time.monotonic()
        publish(linear=-0.08)
        self.wait_for(lambda: self.chassis.commands[-1] == (-0.08, 0.0))
        self.wait_for(lambda: self.chassis.commands[-1] == STOP, timeout=0.6)
        self.assertGreaterEqual(time.monotonic() - sent_at, 0.27)

        publish(angular=0.1)
        self.wait_for(lambda: self.chassis.commands[-1] == (0.0, 0.1))
        self.chassis.drop()
        self.wait_for(lambda: not self.status[-1] and not publisher.get_subscription_count())
        count = len(self.chassis.commands)
        publish(angular=-0.1)
        self.wait_for(lambda: self.chassis.connections == 2 and self.status[-1])
        self.wait_for(lambda: publisher.get_subscription_count() == 1)
        self.run_for(0.15)
        self.assertEqual(self.chassis.commands[count:], [STOP])

        publish(angular=-0.1)
        self.wait_for(lambda: self.chassis.commands[-1] == (0.0, -0.1))
        publish(linear=math.nan)
        self.wait_for(lambda: self.chassis.commands[-1] == STOP, timeout=0.25)

    def test_timed_route(self):
        route = self.temp_dir / 'test.yaml'
        route.write_text(
            'segments:\n'
            '  - {action: drive, target: 1, speed: 0.1, duration: 0.2, timeout: 1}\n'
            '  - {action: turn, target: -90, speed: 0.15, duration: 0.2, timeout: 1}\n'
            '  - {action: drive, target: -1, speed: 0.1, duration: 0.2, timeout: 1}\n')
        command_log = self.temp_dir / 'commands.csv'
        process, log = self.runner('--route', str(route), '--log', str(command_log))
        self.wait_for(lambda: process.poll() is not None, timeout=10)
        self.assertEqual(process.returncode, 0, log.read_text())
        changes = []
        for command in self.chassis.commands:
            if not changes or changes[-1] != command:
                changes.append(command)
        self.assertEqual(changes, [STOP, (0.1, 0.0), STOP, (0.0, -0.15), STOP, (-0.1, 0.0), STOP])
        with command_log.open(newline='') as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual({row['segment'] for row in rows}, {'1', '2', '3'})
        self.assertEqual(rows[-1]['phase'], 'stopping')
        self.assertEqual(float(rows[-1]['linear_x']), 0.0)

    def test_cancel_stops(self):
        process, log = self.runner(
            '--drive', '1', '--speed', '0.1', '--duration', '10', '--timeout', '12',
        )
        self.wait_for(lambda: self.chassis.commands[-1] == (0.1, 0.0))
        process.send_signal(signal.SIGINT)
        self.wait_for(lambda: self.chassis.commands[-1] == STOP, timeout=0.6)
        self.wait_for(lambda: process.poll() is not None)
        self.assertEqual(process.returncode, 1, log.read_text())
        self.assertIn('interrupted', log.read_text())

    def test_odom_five_turns(self):
        publisher = self.node.create_publisher(Odometry, self.odom_topic, 10)
        yaw = 0.0

        def publish_feedback():
            nonlocal yaw
            if self.chassis.commands[-1] == (0.0, 0.2):
                yaw += 0.7
            msg = Odometry()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
            msg.pose.pose.orientation.z = math.sin(yaw / 2)
            msg.pose.pose.orientation.w = math.cos(yaw / 2)
            publisher.publish(msg)

        self.feedback = publish_feedback
        process, log = self.runner(
            '--turn', '1800', '--speed', '0.2', '--timeout', '4',
            '--mode', 'odom', '--odom-topic', self.odom_topic,
        )
        self.wait_for(lambda: process.poll() is not None, timeout=10)
        self.assertEqual(process.returncode, 0, log.read_text())
        self.assertGreaterEqual(yaw, math.tau * 5)
        self.assertLess(yaw, math.tau * 6)
        self.assertEqual(self.chassis.commands[-1], STOP)

    def test_tf_loss_stops(self):
        publisher = self.node.create_publisher(TFMessage, self.tf_topic, 10)

        def publish_feedback():
            transform = TransformStamped()
            transform.header.stamp = self.node.get_clock().now().to_msg()
            transform.header.frame_id, transform.child_frame_id = 'odom', 'base_link'
            transform.transform.rotation.w = 1.0
            publisher.publish(TFMessage(transforms=[transform]))

        self.feedback = publish_feedback
        process, log = self.runner(
            '--drive', '1', '--speed', '0.1', '--timeout', '4', '--mode', 'odom',
            '--tf-child', 'base_link', '--ros-args', '-r', f'/tf:={self.tf_topic}',
        )
        self.wait_for(lambda: self.chassis.commands[-1] == (0.1, 0.0))
        self.feedback = None
        self.wait_for(lambda: self.chassis.commands[-1] == STOP, timeout=1)
        self.wait_for(lambda: process.poll() is not None)
        self.assertEqual(process.returncode, 1, log.read_text())
        self.assertIn('lost fresh odometry feedback', log.read_text())

    def test_runner_rejects_competing_publisher(self):
        self.node.create_publisher(Twist, self.command_topic, 1)
        process, log = self.runner(
            '--drive', '1', '--speed', '0.1', '--duration', '1', '--timeout', '2',
        )
        self.wait_for(lambda: process.poll() is not None)
        self.assertEqual(process.returncode, 1, log.read_text())
        self.assertIn('only velocity publisher', log.read_text())
        self.assertEqual(self.chassis.commands, [STOP])


if __name__ == '__main__':
    unittest.main(verbosity=2)
