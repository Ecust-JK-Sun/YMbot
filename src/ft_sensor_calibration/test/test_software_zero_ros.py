"""Isolated ROS stream: startup gating, fixed subtraction, header and audit."""

import json
from pathlib import Path
import time

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import SetBool, Trigger

from ft_sensor_calibration.wrench_software_zero import WrenchSoftwareZero


@pytest.fixture
def fixture(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '93')
    rclpy.init(args=[])
    settings = dict(input_topic='/zero_test/compensated', output_topic='/zero_test/zeroed',
                    expected_frame='test_sensor', warmup_sec=.04, window_sec=.12,
                    min_samples=4, max_gap_sec=.08, output_dir=str(tmp_path))
    node = WrenchSoftwareZero(parameter_overrides=[Parameter(k, value=v) for k, v in settings.items()])
    helper = Node('software_zero_test_source')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)
    received, originals = [], []
    helper.create_subscription(WrenchStamped, settings['output_topic'], received.append, qos_profile_sensor_data)
    helper.create_subscription(WrenchStamped, settings['input_topic'], originals.append, qos_profile_sensor_data)
    pub = helper.create_publisher(WrenchStamped, settings['input_topic'], qos_profile_sensor_data)

    def until(predicate, timeout=2.):
        end = time.monotonic()+timeout
        while time.monotonic() < end:
            if predicate():
                return True
            executor.spin_once(timeout_sec=.005)
        return predicate()

    assert until(lambda: pub.get_subscription_count() == 2 and node.output.get_subscription_count() == 1)

    def send(values=(1.5, .6, -.2, .02, 0., -.01), **changes):
        msg = WrenchStamped()
        msg.header.stamp = helper.get_clock().now().to_msg()
        msg.header.frame_id = changes.get('frame', 'test_sensor')
        if 'stamp' in changes:
            msg.header.stamp = changes['stamp']
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = map(float, values[:3])
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = map(float, values[3:])
        target = node.received+1
        pub.publish(msg)
        assert until(lambda: node.received >= target)
        return msg

    yield node, helper, executor, received, originals, until, send
    executor.shutdown()
    helper.destroy_node()
    node.destroy_node()
    rclpy.shutdown()


def test_parallel_output_retains_original_and_external_force_and_persists_offset(fixture):
    node, helper, executor, received, originals, until, send = fixture
    send()
    assert not received and node.zero.offset is None
    deadline = time.monotonic()+2.
    while node.zero.offset is None and time.monotonic() < deadline:
        until(lambda: False, timeout=.02)
        send()
    assert until(lambda: bool(received))
    audit = json.loads(Path(node.audit_path).read_text())
    np.testing.assert_allclose(audit['offset_N_Nm'], [1.5, .6, -.2, .02, 0, -.01])
    saved = node.zero.offset.copy()
    step = [3.5, -.4, .3, .12, -.2, .04]
    msg = send(step)
    assert until(lambda: received[-1].header.stamp == msg.header.stamp)
    output = received[-1]
    assert output.header == msg.header
    np.testing.assert_allclose([output.wrench.force.x, output.wrench.force.y, output.wrench.force.z,
                                output.wrench.torque.x, output.wrench.torque.y, output.wrench.torque.z],
                               [2., -1., .5, .1, -.2, .05])
    assert until(lambda: originals[-1].header.stamp == msg.header.stamp)
    assert originals[-1].wrench.force.x == 3.5
    for _ in range(10):
        send(step)
    np.testing.assert_array_equal(node.zero.offset, saved)
    client = helper.create_client(Trigger, '/ft_wrench_software_zero/status')
    assert client.wait_for_service(timeout_sec=1.)
    future = client.call_async(Trigger.Request())
    executor.spin_until_future_complete(future, timeout_sec=1.)
    assert future.result().success and json.loads(future.result().message)['phase'] == 'ready'


def test_wrong_frame_stale_nonfinite_input_and_failed_audit_never_publish(fixture, monkeypatch):
    node, _, _, received, _, until, send = fixture
    send(frame='wrong')
    old = node.get_clock().now().to_msg()
    old.sec -= 5
    send(stamp=old)
    send(values=(float('nan'), 0., 0., 0., 0., 0.))
    assert node.dropped == 3 and not received and node.zero.offset is None

    def fail(*args, **kwargs):
        raise OSError('simulated read-only output directory')

    monkeypatch.setattr(Path, 'open', fail)
    deadline = time.monotonic()+2.
    while not node.error and time.monotonic() < deadline:
        until(lambda: False, timeout=.02)
        send()
    assert node.error and not node.audit_path and not received
    send()
    assert node.published == 0


def test_enable_disable_restart_fences_old_samples_and_learns_only_once_per_generation(fixture):
    node, helper, executor, received, originals, until, send = fixture

    def call(kind, name, **fields):
        client = helper.create_client(kind, '/ft_wrench_software_zero/'+name)
        assert client.wait_for_service(timeout_sec=1.)
        future = client.call_async(kind.Request(**fields))
        executor.spin_until_future_complete(future, timeout_sec=1.)
        assert future.result().success
        return json.loads(future.result().message)

    def learn(values):
        end = time.monotonic()+2.
        while node.zero.offset is None and time.monotonic() < end:
            until(lambda: False, timeout=.02); send(values)
        assert node.zero.offset is not None

    learn([1., 2., 3., .01, .02, .03])
    first_path, generation = node.audit_path, node.generation
    old_stamp = node.get_clock().now().to_msg()
    state = call(SetBool, 'set_enabled', data=False)
    assert state['phase'] == 'disabled' and not state['enabled']
    count = len(received)
    msg = send([5., 6., 7., .1, .2, .3]); until(lambda: False, timeout=.03)
    assert len(received) == count
    assert originals[-1].header.stamp == msg.header.stamp
    state = call(Trigger, 'restart')
    assert state['enabled'] and state['phase'] == 'waiting'
    assert state['generation'] > generation and node.zero.offset is None
    send([999., 999., 999., 9., 9., 9.], stamp=old_stamp)
    assert node.zero.started is None
    learn([5., 6., 7., .1, .2, .3])
    assert node.audit_path != first_path and Path(first_path).exists()
    np.testing.assert_allclose(node.zero.offset, [5., 6., 7., .1, .2, .3])
    saved_generation, saved = node.generation, node.zero.offset.copy()
    call(SetBool, 'set_enabled', data=True)  # Idempotent, not a repeated tare.
    assert node.generation == saved_generation
    msg = send([7., 6., 7., .1, .2, .3])
    assert until(lambda: received[-1].header.stamp == msg.header.stamp)
    assert received[-1].wrench.force.x == pytest.approx(2.)
    np.testing.assert_array_equal(node.zero.offset, saved)
