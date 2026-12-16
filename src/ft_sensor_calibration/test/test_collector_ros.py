"""Synthetic ROS service/TF tests; no EtherCAT access or robot commands."""

from pathlib import Path
import time

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped, Wrench, WrenchStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Trigger

from ft_sensor_calibration.collect_static_samples import StaticCollector
from ft_sensor_calibration.demo_static_collection import DemoSensor, demo_parameters


@pytest.fixture(autouse=True)
def isolated_ros_domain(monkeypatch):
    # Real robot TF must never overwrite synthetic transforms in these tests.
    monkeypatch.setenv('ROS_DOMAIN_ID', '93')


@pytest.fixture
def collector(tmp_path):
    rclpy.init(args=[
        '--ros-args', '-r', '__ns:=/ft_calibration_test',
        '-p', 'wrench_topic:=/ft_calibration_test/wrench',
        '-p', 'wrench_stamp_source:=sensor_header',
        '-p', 'window_sec:=2.0',
        '-p', f'output_dir:={tmp_path}',
    ])
    node = StaticCollector()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def fill(node, angle=0):
    node.wrenches.clear()
    node.joints.clear()
    now = node.get_clock().now().nanoseconds
    end = now - int(node.p['capture_delay_sec'] * 1e9)
    times = np.arange(end-int(node.p['window_sec']*1e9), now-20_000_000,
                      20_000_000, dtype=np.int64)
    for i, t in enumerate(times):
        wrench = WrenchStamped()
        wrench.header.stamp.sec, wrench.header.stamp.nanosec = divmod(int(t), 1_000_000_000)
        wrench.header.frame_id = 'sensor_frame'
        wrench.wrench.force.z = -10.0
        node.wrenches.append((int(t), wrench))
        joint = JointState()
        joint.header.stamp = wrench.header.stamp
        # Reordering JointState names should preserve semantic joint identity.
        joint.name = ['b', 'a'] if i % 2 else ['a', 'b']
        joint.position = [0.0, 0.0]
        node.joints.append((int(t), joint))
        tf = TransformStamped()
        tf.header.stamp = wrench.header.stamp
        tf.header.frame_id, tf.child_frame_id = 'base_link', 'sensor_frame'
        tf.transform.rotation.y = float(np.sin(np.radians(angle)/2))
        tf.transform.rotation.w = float(np.cos(np.radians(angle)/2))
        node.tf_buffer.set_transform(tf, 'synthetic_test')


def test_service_accepts_and_rejects_duplicate_pose(collector):
    node = collector
    fill(node)
    helper = Node('capture_test_client')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)
    try:
        client = helper.create_client(Trigger, '/ft_calibration_test/ft_gravity_collector/capture')
        assert client.wait_for_service(timeout_sec=2)
        future = client.call_async(Trigger.Request())
        executor.spin_until_future_complete(future, timeout_sec=3)
        assert future.done()
        result = future.result()
        assert result.success, result.message
        assert len(node.session.poses) == 1
        result = node.capture(Trigger.Request(), Trigger.Response())
        assert not result.success and 'too close' in result.message
        assert len(node.session.poses) == 1
        fill(node, angle=30)
        result = node.capture(Trigger.Request(), Trigger.Response())
        assert result.success, result.message
        assert len(node.session.poses) == 2
    finally:
        executor.remove_node(helper)
        executor.remove_node(node)
        helper.destroy_node()
        executor.shutdown()


def test_missing_tf_and_bad_frame_fail_closed(collector):
    node = collector
    fill(node)
    for _, msg in node.wrenches:
        msg.header.frame_id = 'wrong_frame'
    result = node.capture(Trigger.Request(), Trigger.Response())
    assert not result.success and 'frame' in result.message
    fill(node)
    node.tf_buffer.clear()
    result = node.capture(Trigger.Request(), Trigger.Response())
    assert not result.success and not node.session.poses


def test_delay_does_not_require_tf_for_newest_wrench(collector):
    fill(collector)
    now = collector.get_clock().now().nanoseconds
    end = now-int(collector.p['capture_delay_sec']*1e9)
    collector.tf_buffer.clear()
    for received, msg in collector.wrenches:
        if received > end:
            continue
        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id, tf.child_frame_id = 'base_link', 'sensor_frame'
        tf.transform.rotation.w = 1.
        collector.tf_buffer.set_transform(tf, 'synthetic_test')
    pose, _ = collector.build_window(now)
    assert pose.arrays['sample_timestamp_ns'][-1] <= end
    assert pose.arrays['window_end_timestamp_ns'] == end


def test_sample_window_is_not_shifted_by_transport_delay(collector):
    fill(collector)
    # Message headers/TF precede reception by 60 ms. Window membership must use
    # the headers, not receipt time, without extending beyond its endpoint.
    collector.wrenches = type(collector.wrenches)(
        ((t+60_000_000, msg) for t, msg in collector.wrenches), maxlen=20000)
    now = collector.wrenches[-1][0] + 20_000_000
    pose, _ = collector.build_window(now)
    samples = pose.arrays['sample_timestamp_ns']
    assert samples[0] >= pose.arrays['window_start_timestamp_ns']
    assert samples[-1] <= pose.arrays['window_end_timestamp_ns']
    np.testing.assert_array_equal(pose.arrays['receive_timestamp_ns']-samples, 60_000_000)


def test_motion_after_last_force_frame_is_checked(collector):
    fill(collector)
    now = collector.get_clock().now().nanoseconds
    end = now-int(collector.p['capture_delay_sec']*1e9)
    # The last force sample may be up to max_sample_gap_sec before the endpoint.
    # Joint motion in that remaining part of the window must still reject it.
    while collector.wrenches[-1][0] > end-60_000_000:
        collector.wrenches.pop()
    for t, msg in collector.joints:
        if end-40_000_000 <= t <= end:
            msg.velocity = [0.1, 0.]
    with pytest.raises(ValueError, match='joint speed'):
        collector.build_window(now)


def test_clock_rollback_clears_tf_and_message_buffers(collector):
    fill(collector)
    collector.last_clock = collector.get_clock().now().nanoseconds + 1_000_000_000
    collector.now_ns()
    assert not collector.wrenches and not collector.joints
    assert not collector.tf_buffer.can_transform('base_link', 'sensor_frame', rclpy.time.Time())


def test_stopped_stream_cannot_reuse_delayed_window(collector):
    fill(collector)
    now = collector.wrenches[-1][0]+250_000_000
    with pytest.raises(ValueError, match='stream is stale'):
        collector.build_window(now)


def test_joint_feedback_must_cover_window_end_not_only_force_samples(collector):
    fill(collector)
    now = collector.get_clock().now().nanoseconds
    cutoff = now-int(collector.p['capture_delay_sec']*1e9)-70_000_000
    for queue in (collector.wrenches, collector.joints):
        while queue[-1][0] > cutoff:
            queue.pop()
    with pytest.raises(ValueError, match='full capture window'):
        collector.build_window(now)


def test_headerless_and_missing_stamp(collector):
    node = collector
    received = node.get_clock().now().nanoseconds
    w = Wrench()
    w.force.x = 1.0
    force, torque, stamp, effective = node.extract_wrench(received, w)
    assert force == [1, 0, 0] and stamp == -1 and effective == received
    array = Float32MultiArray(data=[1., 2., 3., 4., 5., 6.])
    np.testing.assert_allclose(node.extract_wrench(received, array)[:2], [[1, 2, 3], [4, 5, 6]])
    with pytest.raises(ValueError, match='exactly'):
        node.extract_wrench(received, Float32MultiArray(data=[1.]))
    stamped = WrenchStamped()
    stamped.header.frame_id = 'sensor_frame'
    with pytest.raises(ValueError, match='timestamp'):
        node.extract_wrench(received, stamped)


def test_missing_joints_rejected(collector):
    fill(collector)
    collector.joints.clear()
    result = collector.capture(Trigger.Request(), Trigger.Response())
    assert not result.success and 'JointStates' in result.message


@pytest.mark.parametrize('stamp_source', ['host_poll_midpoint', 'host_pdo_receive'])
def test_host_poll_stamp_is_not_recorded_as_hardware_time(collector, stamp_source):
    fill(collector)
    collector.p['wrench_stamp_source'] = stamp_source
    pose, _ = collector.build_window(collector.now_ns())
    assert (pose.arrays['sensor_timestamp_ns'] == -1).all()
    np.testing.assert_array_equal(pose.arrays['sample_timestamp_ns'],
                                  pose.arrays['tf_timestamp_ns'])


def test_position_only_hardware_nan_velocity_is_preserved(collector):
    fill(collector)
    for _, msg in collector.joints:
        msg.velocity = [float('nan'), float('nan')]
    pose, names = collector.build_window(collector.now_ns())
    assert np.isnan(pose.arrays['joint_velocities_raw']).all()
    assert pose.metrics['joint_velocity_missing_fraction'] == 1.0
    assert pose.metrics['joint_speed_max'] == 0.0
    folder = collector.session.save(pose, names)
    with np.load(next(folder.glob('*.npz')), allow_pickle=False) as saved:
        assert np.isnan(saved['joint_velocities_raw']).all()


@pytest.mark.parametrize('failure', ['length', 'infinity', 'finite_speed', 'derived_speed', 'position_nan'])
def test_missing_velocity_keeps_motion_and_invalid_data_checks(collector, failure):
    fill(collector)
    joints = list(collector.joints)
    for _, msg in joints:
        msg.velocity = [float('nan'), 0.0]
    msg = joints[len(joints)//2][1]
    if failure == 'length':
        msg.velocity = [0.0]
    elif failure == 'infinity':
        msg.velocity = [float('nan'), float('inf')]
    elif failure == 'finite_speed':
        msg.velocity = [float('nan'), 0.1]
    elif failure == 'derived_speed':
        msg.position[0] = 0.002
    elif failure == 'position_nan':
        msg.position[0] = float('nan')
    with pytest.raises(ValueError):
        collector.build_window(collector.now_ns())


def test_yaml_configuration(tmp_path):
    path = Path(__file__).resolve().parents[1] / 'config' / 'collector.yaml'
    rclpy.init(args=[
        '--ros-args', '--params-file', str(path),
        '-p', 'wrench_topic:=/ft_calibration_test/headerless',
        '-p', 'wrench_type:=geometry_msgs/msg/Wrench',
        '-p', f'output_dir:={tmp_path}',
    ])
    node = None
    try:
        node = StaticCollector()
        assert node.p['joint_names'] == []
        assert node.p['wrench_type'] == 'geometry_msgs/msg/Wrench'
        assert node.p['base_frame'] == 'base_link'
        assert node.p['wrench_stamp_source'] == 'host_pdo_receive'
        assert node.p['window_sec'] == 4.0
        fill(node)
        node.wrenches = type(node.wrenches)(
            ((t, msg.wrench) for t, msg in node.wrenches), maxlen=20000)
        result = node.capture(Trigger.Request(), Trigger.Response())
        assert result.success, result.message
        assert (node.session.poses[0].arrays['sensor_timestamp_ns'] == -1).all()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def test_live_demo_pipeline(tmp_path, monkeypatch):
    """Exercise actual published wrench/joints/TF, pose service and persisted output."""
    monkeypatch.chdir(tmp_path)
    # Regression: the original logs directory can be owned by another user.
    (tmp_path / 'logs').mkdir(mode=0o555)
    rclpy.init(args=[])
    nodes = []
    executor = SingleThreadedExecutor()
    try:
        simulator = DemoSensor()
        nodes.append(simulator)
        collector = StaticCollector(namespace='/ft_demo', parameter_overrides=demo_parameters())
        assert collector.session.path.parent == tmp_path / 'ft_calibration_demo_data'
        nodes.append(collector)
        helper = Node('demo_test_client')
        nodes.append(helper)
        for node in nodes:
            executor.add_node(node)
        capture = helper.create_client(Trigger, '/ft_demo/ft_gravity_collector/capture')
        advance = helper.create_client(Trigger, '/ft_demo/sensor_simulator/next_pose')
        assert capture.wait_for_service(timeout_sec=2)
        assert advance.wait_for_service(timeout_sec=2)

        def settle():
            deadline = time.monotonic() + 2.8
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.02)

        def call(client):
            future = client.call_async(Trigger.Request())
            executor.spin_until_future_complete(future, timeout_sec=3)
            assert future.done()
            return future.result()

        settle()
        result = call(capture)
        assert result.success, result.message
        np.testing.assert_allclose(collector.session.poses[0].arrays['force_mean'],
                                   [0.2, -0.1, -11.46798], atol=0.02)
        result = call(capture)
        assert not result.success and 'too close' in result.message
        assert call(advance).success
        settle()
        result = call(capture)
        assert result.success, result.message
        assert len(collector.session.poses) == 2
        latest = collector.session.path / 'capture_02'
        with np.load(next(latest.glob('*.npz')), allow_pickle=False) as data:
            assert data['force_mean'].shape == (2, 3)
            assert data['sample_count'].min() > 20
        assert 'SIMULATED' in next(latest.glob('*.json')).read_text()
    finally:
        executor.shutdown()
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.shutdown()
