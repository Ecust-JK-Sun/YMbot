"""Deliver synthetic WrenchStamped messages over an isolated ROS domain."""

import csv
import time

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from kl6e_force_sensor.kl6e_force_monitor import MonitorNode
from kl6e_force_sensor.monitor_data import SOURCES, WrenchHistory, paired


def test_ros_delivery_and_csv_use_only_existing_topics(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '93')
    rclpy.init(args=[])
    topics = {key: '/monitor_test/'+key for key in SOURCES}
    history = WrenchHistory(topics)
    node = MonitorNode(history)
    helper = Node('monitor_synthetic_publisher')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)
    pubs = {key: helper.create_publisher(WrenchStamped, topic, qos_profile_sensor_data)
            for key, topic in topics.items()}
    try:
        deadline = time.monotonic()+3.
        while not all(pub.get_subscription_count() for pub in pubs.values()) and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
        assert all(pub.get_subscription_count() for pub in pubs.values())
        path = history.recorder.start(tmp_path)
        for i in range(60):
            stamp = helper.get_clock().now().to_msg()
            for key, pub in pubs.items():
                msg = WrenchStamped()
                msg.header.stamp, msg.header.frame_id = stamp, 'test_sensor'
                msg.wrench.force.x = float(i)
                msg.wrench.torque.z = .01
                pub.publish(msg)
            for _ in range(len(SOURCES)+2):
                executor.spin_once(timeout_sec=.002)
        deadline = time.monotonic()+1.
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.01)
        assert history.recorder.close()
        rows, _, _, invalid = history.snapshot(time.monotonic(), 10.)
        assert all(len(values) >= 50 for values in rows.values())
        assert all(count == 0 for count in invalid.values())
        assert len(paired(rows['aligned'], rows['compensated'])[0]) >= 50
        with open(path) as stream:
            recorded = list(csv.DictReader(stream))
        assert {row['source'] for row in recorded} == set(topics)
        assert len(recorded) == sum(map(len, rows.values()))
        assert not any('geometry_msgs/msg/WrenchStamped' in types
                       for _, types in node.get_publisher_names_and_types_by_node(
                           node.get_name(), node.get_namespace()))
    finally:
        history.recorder.close()
        executor.shutdown()
        node.destroy_node()
        helper.destroy_node()
        rclpy.shutdown()
