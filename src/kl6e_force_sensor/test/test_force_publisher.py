"""Exercise real subprocess parsing with a fake ethercat executable, never hardware."""

import json
import time

import pytest
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from kl6e_force_sensor.kl6e_force_publisher import KL6EForcePublisher


@pytest.fixture
def factory(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '93')
    mode = tmp_path / 'mode'
    history = tmp_path / 'calls.jsonl'
    executable = tmp_path / 'ethercat'
    executable.write_text(
        '#!/usr/bin/python3\n'
        'import json, pathlib, sys, time\n'
        f'mode = pathlib.Path({str(mode)!r}).read_text()\n'
        f'with pathlib.Path({str(history)!r}).open("a") as f:\n'
        '    f.write(json.dumps(sys.argv[1:]) + "\\n")\n'
        'index = int(sys.argv[-1])\n'
        'if mode == "timeout": time.sleep(0.5)\n'
        'if mode == "fail" and index == 5:\n'
        '    print("SDO failed", file=sys.stderr)\n'
        '    sys.exit(1)\n'
        'print("nan" if mode == "nan" and index == 6 else '
        'index - 1.75 + (10 if mode == "step" else 0))\n',
        encoding='utf-8',
    )
    executable.chmod(0o755)
    mode.write_text('ok')
    rclpy.init(args=[])
    nodes = []

    def create(**overrides):
        config = dict(ethercat_executable=str(executable), rate_hz=0.5,
                      timeout_sec=0.3, max_read_duration_sec=1.0,
                      wrench_topic='/kl6e_publisher_test/wrench',
                      raw_topic='/kl6e_publisher_test/raw')
        config.update(overrides)
        node = KL6EForcePublisher(parameter_overrides=[
            Parameter(k, value=v) for k, v in config.items()])
        nodes.append(node)
        node.timer.cancel()
        received = []
        raw_received = []
        node.create_subscription(WrenchStamped, config['wrench_topic'], received.append,
                                 qos_profile_sensor_data)
        node.create_subscription(WrenchStamped, config['raw_topic'], raw_received.append,
                                 qos_profile_sensor_data)
        deadline = time.monotonic() + 2
        while (node.count_subscribers(config['wrench_topic']) == 0 or
               node.count_subscribers(config['raw_topic']) == 0) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
        assert node.count_subscribers(config['wrench_topic']) > 0
        assert node.count_subscribers(config['raw_topic']) > 0
        return node, received, raw_received

    yield create, mode, history
    for node in nodes:
        node.destroy_node()
    rclpy.shutdown()


def spin_messages(node):
    deadline = time.monotonic() + 0.2
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)


def test_publishes_all_axes_and_host_timestamp(factory):
    create, _, history = factory
    node, received, raw_received = create()
    before = node.get_clock().now().nanoseconds
    node.poll()
    after = node.get_clock().now().nanoseconds
    spin_messages(node)
    assert len(received) == 1 and node.published_count == 1
    msg = received[0]
    assert msg.header.frame_id == 'sensor_frame'
    stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
    assert before <= stamp <= after
    assert len(raw_received) == 1 and raw_received[0] == msg
    assert [msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z,
            msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z] == [
                1.25, 2.25, 3.25, 4.25, 5.25, 6.25]
    calls = [json.loads(line) for line in history.read_text().splitlines()]
    assert calls == [['upload', '-m', '0', '-p', '0', '-t', 'float', '0x6000', str(i)]
                     for i in range(3, 9)]


@pytest.mark.parametrize('scenario', ['fail', 'nan', 'timeout', 'slow'])
def test_rejects_incomplete_nonfinite_timeout_and_slow_reads(factory, scenario):
    create, mode, _ = factory
    mode.write_text(scenario)
    extra = {'max_read_duration_sec': 0.000001} if scenario == 'slow' else {}
    if scenario == 'timeout':
        extra['timeout_sec'] = 0.05
    node, received, raw_received = create(**extra)
    node.poll()
    spin_messages(node)
    assert not received and node.published_count == 0 and node.dropped_count == 1
    assert not raw_received and node.lowpass.values is None


def wrench_values(msg):
    return [msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z,
            msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z]


def test_raw_and_filtered_share_one_read_and_stamp_and_preserve_external_step(factory):
    create, mode, history = factory
    node, received, raw_received = create(lowpass_cutoff_hz=0.5, lowpass_reset_gap_sec=10.)
    node.poll()
    spin_messages(node)
    mode.write_text('step')
    node.poll()
    spin_messages(node)
    assert len(received) == len(raw_received) == 2
    baseline = wrench_values(received[0])
    assert wrench_values(raw_received[1]) == [v+10 for v in baseline]
    assert all(old < value < raw for old, value, raw in zip(
        baseline, wrench_values(received[1]), wrench_values(raw_received[1])))
    assert received[1].header == raw_received[1].header
    assert len(history.read_text().splitlines()) == 12  # Two groups, not one per output topic.


def test_filter_can_be_disabled_for_direct_comparison(factory):
    create, mode, _ = factory
    node, received, raw_received = create(lowpass_enabled=False)
    node.poll()
    spin_messages(node)
    mode.write_text('step')
    node.poll()
    spin_messages(node)
    assert len(received) == len(raw_received) == 2
    assert received == raw_received
    assert node.lowpass.values is None
