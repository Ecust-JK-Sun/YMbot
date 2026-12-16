"""Actual async GUI-side clients against the software-zero server on domain 93."""

import time

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from ft_sensor_calibration.wrench_software_zero import WrenchSoftwareZero
from kl6e_force_sensor.kl6e_force_monitor import MonitorNode
from kl6e_force_sensor.monitor_data import WrenchHistory


def test_async_control_preserves_input_resets_generation_and_keeps_external_force(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '93')
    rclpy.init(args=[])
    topics = dict(raw='/zc/raw', aligned='/zc/aligned', compensated='/zc/input', zeroed='/zc/output')
    history = WrenchHistory(topics)
    zero = WrenchSoftwareZero(namespace='/zc', parameter_overrides=[Parameter(k, value=v) for k, v in dict(
        input_topic=topics['compensated'], output_topic=topics['zeroed'], enabled_on_start=False,
        warmup_sec=.04, window_sec=.12, max_gap_sec=.08, min_samples=4, output_dir=str(tmp_path)).items()])
    monitor = MonitorNode(history, zero_node='/zc/ft_wrench_software_zero', pipeline_node='/zc/pipeline')
    helper = Node('zero_control_source')
    executor = SingleThreadedExecutor()
    for node in (zero, monitor, helper):
        executor.add_node(node)
    pub = helper.create_publisher(WrenchStamped, topics['compensated'], qos_profile_sensor_data)
    force = [1.5, .6, -.2, .02, 0., -.01]

    def feed():
        msg = WrenchStamped(); msg.header.frame_id = 'sensor_frame'
        msg.header.stamp = helper.get_clock().now().to_msg()
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = force[:3]
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = force[3:]
        pub.publish(msg)

    timer = helper.create_timer(.02, feed)

    def until(predicate, seconds=4.):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            if predicate():
                return True
            executor.spin_once(timeout_sec=.005)
        return predicate()

    try:
        control = monitor.zero_control
        assert until(lambda: control.snapshot()['state'].get('phase') == 'disabled')
        assert control.request('enable', True)
        assert not control.request('restart')  # No repeated button request while busy.
        assert until(lambda: zero.zero.offset is not None and history.latest['zeroed'] is not None)
        np.testing.assert_allclose(zero.zero.offset, force)
        force[0] += 2.
        assert until(lambda: history.latest['zeroed'] is not None and
                     abs(history.latest['zeroed'].values[0]-2.) < 1e-6)
        assert until(lambda: not control.snapshot()['busy'])
        assert control.request('enable', False)
        assert until(lambda: control.snapshot()['state'].get('phase') == 'disabled')
        assert history.latest['zeroed'] is None
        assert history.latest['compensated'] is not None
        force[0] = 10.
        assert control.request('restart')
        assert until(lambda: zero.zero.offset is not None and zero.zero.offset[0] > 9.)
        assert until(lambda: control.snapshot()['state'].get('phase') == 'ready')
        assert control.snapshot()['state']['generation'] >= 4
        assert len(list(tmp_path.glob('software_zero_*.json'))) == 2
    finally:
        timer.cancel(); history.recorder.close(); executor.shutdown()
        for node in (monitor, zero, helper):
            node.destroy_node()
        rclpy.shutdown()
