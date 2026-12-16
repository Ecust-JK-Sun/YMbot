"""Supervisor state/launch validation with a fake runtime: no subprocess or EtherCAT."""

import json
import hashlib
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
import yaml
import numpy as np
from geometry_msgs.msg import TransformStamped
from std_srvs.srv import SetBool
from tf2_ros import StaticTransformBroadcaster

from kl6e_force_sensor.force_pipeline import ForcePipeline
from kl6e_force_sensor.pipeline_runtime import PipelineRuntime
from ft_sensor_calibration.gravity_model import load_model


class FakeRuntime:
    def __init__(self, config):
        self.config = config; self.phase = 'checking_existing'; self.message = ''
        self.session_dir = '/fake/session'; self.error = ''; self.closed = False

    def begin(self):
        self.phase = 'running'

    def tick(self):
        pass

    def fault(self, message):
        self.phase = 'error'; self.error = message

    def describe(self):
        return dict(phase=self.phase, message=self.message, error=self.error)

    def close(self):
        self.closed = True


def test_supervisor_waits_for_data_and_zero_and_fault_is_local(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '93')
    original = Path(__file__).parents[1]/'config/force_pipeline.yaml'
    config = yaml.safe_load(original.read_text())
    config['topics'] = {key: '/pipeline_test/'+key for key in config['topics']}
    profile = tmp_path/'profile.yaml'; profile.write_text(yaml.safe_dump(config))
    rclpy.init(args=[])
    node = ForcePipeline(runtime_factory=FakeRuntime, parameter_overrides=[Parameter('config_file', value=str(profile))])
    helper = Node('pipeline_test_source'); executor = SingleThreadedExecutor()
    executor.add_node(node); executor.add_node(helper)
    pubs = {name: helper.create_publisher(WrenchStamped, topic, qos_profile_sensor_data)
            for name, topic in config['topics'].items() if name in ('raw', 'filtered', 'compensated', 'zeroed')}
    zero_info = helper.create_publisher(String, '/ft_wrench_software_zero/zero_info',
                                       QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def until(predicate, seconds=2.):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            if predicate():
                return True
            executor.spin_once(timeout_sec=.005)
        return predicate()

    try:
        # Bypass only the discovery delay in this synthetic graph.
        node.discovery_until = time.monotonic()+100.
        assert until(lambda: all(p.get_subscription_count() for p in pubs.values()))
        node.begun = True; node.runtime.begin()
        assert node.describe()['phase'] == 'waiting_force'

        def feed():
            msg = WrenchStamped(); msg.header.stamp = helper.get_clock().now().to_msg()
            msg.header.frame_id = 'sensor_frame'; msg.wrench.force.x = 1.
            for pub in pubs.values():
                pub.publish(msg)

        timer = helper.create_timer(.02, feed)
        zero_info.publish(String(data=json.dumps(dict(enabled=True, phase='averaging'))))
        assert until(lambda: node.describe()['phase'] == 'waiting_zero')
        node.on_gravity_info(String(data=json.dumps(dict(require_bias_capture=True, reference_ready=False))))
        assert node.describe()['phase'] == 'waiting_gravity_reference'
        node.on_gravity_info(String(data=json.dumps(dict(require_bias_capture=True, reference_ready=True))))
        assert node.describe()['phase'] == 'waiting_zero'
        zero_info.publish(String(data=json.dumps(dict(enabled=True, phase='ready'))))
        assert until(lambda: node.describe()['phase'] == 'ready')
        zero_info.publish(String(data=json.dumps(dict(enabled=False, phase='disabled'))))
        assert until(lambda: node.describe()['phase'] == 'running_zero_disabled')
        node.runtime.fault('synthetic child exit')
        assert node.describe()['phase'] == 'error' and rclpy.ok()
        timer.cancel()
    finally:
        executor.shutdown(); node.destroy_node(); helper.destroy_node(); rclpy.shutdown()
        assert node.runtime.closed


def test_real_bridge_filter_gravity_and_zero_with_synthetic_ipc_and_static_tf(tmp_path, monkeypatch):
    """Only the acquirer is replaced; the confirmed C++ bridge and Python children are real."""
    monkeypatch.setenv('ROS_DOMAIN_ID', '93')
    original = Path(__file__).parents[1]/'config/force_pipeline.yaml'
    config = yaml.safe_load(original.read_text())
    root = Path(config['workspace_root'])
    # Historical automatic-bias mode; explicit hardware-tare reference gating
    # and rotation are exercised by the compensator's dedicated ROS tests.
    config['gravity']['require_bias_capture'] = False
    model = load_model(root/config['gravity']['calibration_file'], 'document_fit')
    predicted_force, predicted_torque = model.predict_measurement_axes(np.eye(3))
    values_file = tmp_path/'values.json'
    values_file.write_text(json.dumps([*predicted_force, *predicted_torque]))
    # Frozen v1 IPC is supported by the stable v2 bridge. This script only uses
    # Unix sockets and file data, never ecrt, ethercat, /dev, or robot commands.
    fake = tmp_path/'synthetic_acquirer'
    fake.write_text('''#!/usr/bin/python3
import argparse,json,socket,struct,time
p=argparse.ArgumentParser(); p.add_argument('--socket'); a,_=p.parse_known_args()
wire=struct.Struct('<IIIIQQQqq6fQII7Q6I256s')
assert wire.size==432
s=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM); s.setblocking(False)
session=time.monotonic_ns(); sequence=0
while True:
    sequence+=1
    with open(VALUES_PATH) as f: values=json.load(f)
    packet=wire.pack(0x4b4c3645,1,432,1,session,sequence,0,
        time.time_ns(),time.monotonic_ns(),*values,sequence,sequence,0,
        sequence,0,sequence,0,0,0,0,1,8,3,2,0,sequence,b'')
    try: s.sendto(packet,a.socket)
    except (FileNotFoundError,ConnectionRefusedError,BlockingIOError): pass
    time.sleep(.02)
'''.replace('VALUES_PATH', repr(str(values_file))))
    fake.chmod(0o700)
    config.update(acquirer_executable=str(fake), acquirer_sha256=hashlib.sha256(fake.read_bytes()).hexdigest(),
                  output_dir=str(tmp_path/'sessions'), runtime_dir=str(tmp_path/'run'),
                  socket_path=str(tmp_path/'data.sock'))
    config['topics'] = {name: '/pipeline_e2e/'+name for name in config['topics']}
    config['monitor'].update(enabled=False, output_dir=str(tmp_path/'csv'))
    config['software_zero'].update(warmup_sec=.04, window_sec=.12, min_samples=4, max_gap_sec=.08,
                                   output_dir=str(tmp_path/'zeros'))
    path = tmp_path/'profile.yaml'; path.write_text(yaml.safe_dump(config))
    rclpy.init(args=[])

    def synthetic_runtime(settings):
        runtime = PipelineRuntime(settings)
        runtime.hardware_ready = lambda: None  # Explicitly bypass all real-device checks.
        return runtime

    node = ForcePipeline(runtime_factory=synthetic_runtime,
                         parameter_overrides=[Parameter('config_file', value=str(path))])
    helper = Node('pipeline_e2e_source'); executor = SingleThreadedExecutor()
    executor.add_node(node); executor.add_node(helper)
    static = StaticTransformBroadcaster(helper)
    transforms = []
    from scipy.spatial.transform import Rotation
    mount = np.array(config['gravity']['expected_mount_quaternion_xyzw'])
    for parent, child, quaternion in [
            ('base_link', 'Left_Arm_Link8', Rotation.from_quat(mount).inv().as_quat()),
            ('Left_Arm_Link8', 'sensor_frame', mount)]:
        tf = TransformStamped(); tf.header.stamp = helper.get_clock().now().to_msg()
        tf.header.frame_id = parent; tf.child_frame_id = child
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = map(float, quaternion)
        transforms.append(tf)
    static.sendTransform(transforms)
    received = []
    helper.create_subscription(WrenchStamped, config['topics']['zeroed'], received.append, qos_profile_sensor_data)

    def until(predicate, seconds=10.):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            if predicate():
                return True
            executor.spin_once(timeout_sec=.01)
        return predicate()

    try:
        assert until(lambda: node.describe()['phase'] == 'ready'), node.describe()
        assert received and abs(received[-1].wrench.force.x) < 1e-4
        stepped = predicted_force+model.axis_rotation@np.array([2., 0., 0.])
        replacement = tmp_path/'values_next.json'
        replacement.write_text(json.dumps([*stepped, *predicted_torque])); replacement.replace(values_file)
        assert until(lambda: received and received[-1].wrench.force.x > 1.)
        assert received[-1].wrench.force.x < 2.01
        client = helper.create_client(SetBool, '/ft_wrench_software_zero/set_enabled')
        assert until(client.service_is_ready)
        future = client.call_async(SetBool.Request(data=False))
        assert until(future.done) and future.result().success
        assert until(lambda: node.describe()['phase'] == 'running_zero_disabled')
        assert node.describe()['topic_fresh']['raw'] and node.describe()['topic_fresh']['compensated']
    finally:
        executor.shutdown(); node.destroy_node()
        assert all(child.poll() is not None for child in node.runtime.children.values())
        assert not Path(config['socket_path']).exists()
        helper.destroy_node(); rclpy.shutdown()
