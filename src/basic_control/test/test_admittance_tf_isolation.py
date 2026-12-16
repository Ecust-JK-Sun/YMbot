"""Explicitly enabled, isolated-domain TF/IPC integration; no robot interfaces."""

from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import sys
import threading
import time

import numpy as np
import pytest

pytestmark = pytest.mark.skipif(
    os.environ.get("YMBOT_RUN_ISOLATED_ROS_TESTS") != "1",
    reason="requires an explicitly isolated ROS domain")

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def test_private_tf_executor_remains_fresh_during_blocked_control_and_native_planning():
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_msgs.msg import TFMessage
    from basic_control.x_admittance_tf import DedicatedTFReceiver
    from basic_control.x_admittance_planner_process import ProcessPlanner
    from test_admittance_planner_process import StubPlanner, wait_for

    assert os.environ.get("ROS_DOMAIN_ID") not in (None, "0", "7")
    context = Context()
    rclpy.init(args=[], context=context)
    parent = Node("isolated_control_parent", context=context)
    publisher = Node("isolated_tf_source", context=context)
    receiver = DedicatedTFReceiver(parent)
    output = publisher.create_publisher(TFMessage, "/tf", 20)
    control_executor = SingleThreadedExecutor(context=context)
    publish_executor = SingleThreadedExecutor(context=context)
    control_executor.add_node(parent)
    publish_executor.add_node(publisher)
    entered, release = threading.Event(), threading.Event()
    once = [False]

    def block_control():
        if not once[0]:
            once[0] = True
            entered.set()
            release.wait(timeout=5.)

    def publish_tf():
        transform = TransformStamped()
        transform.header.frame_id = "isolated_timing_base"
        transform.child_frame_id = "isolated_timing_tcp"
        transform.header.stamp = publisher.get_clock().now().to_msg()
        transform.transform.rotation.w = 1.
        output.publish(TFMessage(transforms=[transform]))

    parent.create_timer(.05, block_control)
    publisher.create_timer(.02, publish_tf)
    threads = [threading.Thread(target=e.spin, daemon=True)
               for e in (control_executor, publish_executor)]
    for thread in threads:
        thread.start()
    planner = None
    try:
        assert entered.wait(timeout=2.)
        wait_for(lambda: receiver.status()["messages"] >= 5)
        planner = ProcessPlanner(StubPlanner.__module__, "StubPlanner", np.zeros(20),
                                 {"hold_gil_sec": .6}, None)
        planner.initialize()
        with ThreadPoolExecutor(max_workers=1) as pool:
            future = pool.submit(planner.plan, {"q": np.zeros(20)}, None, None, None)
            wait_for(lambda: planner.last_diagnostics is not None)
            before = receiver.status()["messages"]
            ages = []
            while not future.done():
                transform = receiver.buffer.lookup_transform(
                    "isolated_timing_base", "isolated_timing_tcp", Time())
                stamp = transform.header.stamp.sec*10**9 + transform.header.stamp.nanosec
                ages.append((parent.get_clock().now().nanoseconds-stamp)/1e9)
                time.sleep(.01)
            np.testing.assert_allclose(future.result(), np.full(7, .005))
        after = receiver.status()["messages"]
        assert not release.is_set()  # The control executor is still blocked.
        assert after-before >= 5
        assert max(ages) < .15
        report = {"domain": os.environ["ROS_DOMAIN_ID"], "hardware_commands_sent": False,
                  "native_gil_hold_sec": .6, "tf_messages_during_planning": after-before,
                  "max_tf_age_sec": max(ages), "tf_receive": receiver.status(),
                  "planner_execution": planner.status()}
        if os.environ.get("YMBOT_ISOLATION_REPORT"):
            Path(os.environ["YMBOT_ISOLATION_REPORT"]).write_text(json.dumps(report, indent=2))
    finally:
        release.set()
        if planner is not None:
            planner.close()
        receiver.close()
        for executor in (control_executor, publish_executor):
            executor.shutdown()
        for thread in threads:
            thread.join(timeout=2.)
            assert not thread.is_alive()
        parent.destroy_node()
        publisher.destroy_node()
        rclpy.shutdown(context=context)


def test_preview_destroys_its_private_receiver_without_starting_a_planner():
    import rclpy
    from rclpy.context import Context
    from rclpy.parameter import Parameter
    from basic_control.cartesian_force_safety import CartesianForceSafety

    context = Context()
    rclpy.init(args=[], context=context)
    node = None
    try:
        node = CartesianForceSafety(context=context, namespace="/isolated_preview",
            parameter_overrides=[Parameter("enable_motion", value=False)])
        receiver = node.tf_receiver
        assert receiver.thread.is_alive() and node._planner_process is None
        node.destroy_node()
        node = None
        assert not receiver.thread.is_alive()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown(context=context)


def test_response_profile_accepts_fresh_50hz_inputs_and_publishes_best_effort_status():
    """Exercise real DDS callbacks using synthetic data in a separate domain."""
    from dataclasses import fields
    from types import SimpleNamespace
    import rclpy
    from geometry_msgs.msg import TransformStamped, WrenchStamped
    from rclpy.context import Context
    from basic_control.x_admittance_executor import ManagedMultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    import yaml
    from basic_control.cartesian_force_safety import CartesianForceSafety
    from basic_control.x_admittance_core import JOINTS

    assert os.environ.get('ROS_DOMAIN_ID') not in (None, '0', '7')
    context = Context()
    rclpy.init(args=[], context=context)
    profile = yaml.safe_load((Path(__file__).resolve().parents[1] /
                             'cfg/x_axis_admittance_real_test.yaml').read_text())['x_axis_admittance']['ros__parameters']
    profile.update(enable_motion=False, wrench_topic='/isolated_response/wrench',
                   joint_state_topic='/isolated_response/joints',
                   base_frame='isolated_response_base', sensor_frame='isolated_response_sensor',
                   tcp_frame='isolated_response_left', right_tcp_frame='isolated_response_right')
    node = CartesianForceSafety(context=context, namespace='/isolated_response',
        parameter_overrides=[Parameter(name, value=value) for name,value in profile.items()])
    source = Node('isolated_response_inputs', context=context)
    tf_pub = source.create_publisher(TFMessage,'/tf',20)
    force_pub = source.create_publisher(WrenchStamped,profile['wrench_topic'],10)
    joint_pub = source.create_publisher(JointState,profile['joint_state_topic'],10)
    samples, load = [], [0.]
    status_sub = source.create_subscription(String,'/isolated_response/x_axis_admittance/status',
        lambda msg: samples.append(json.loads(msg.data)),qos_profile_sensor_data)

    def publish():
        stamp = source.get_clock().now().to_msg()
        transforms = []
        for frame in (profile['sensor_frame'],profile['tcp_frame'],profile['right_tcp_frame']):
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = profile['base_frame'],frame
            t.header.stamp = stamp
            t.transform.rotation.w = 1.
            transforms.append(t)
        tf_pub.publish(TFMessage(transforms=transforms))
        q = JointState()
        q.header.stamp, q.name, q.position = stamp,list(JOINTS),[0.]*20
        joint_pub.publish(q)
        w = WrenchStamped()
        w.header.stamp,w.header.frame_id = stamp,profile['sensor_frame']
        w.wrench.force.x = load[0]
        force_pub.publish(w)

    source.create_timer(.02,publish)
    executor = ManagedMultiThreadedExecutor(num_threads=4,context=context)
    executor.add_node(node)
    executor.add_node(source)
    thread = threading.Thread(target=executor.spin,daemon=True)
    thread.start()
    try:
        deadline = time.monotonic()+4.
        while time.monotonic()<deadline:
            with node.lock:
                response = node.start(None,SimpleNamespace())
            if response.success:
                break
            time.sleep(.02)
        assert response.success,response.message
        load[0] = 1.
        before = node.integration_steps
        started = time.monotonic()
        while time.monotonic()-started<1.2:
            time.sleep(.02)
        integrated = node.integration_steps-before
        assert node.state=='running' and node._planner_process is None
        assert integrated>=35
        assert samples and samples[-1]['callback_timing']['admittance']['count']>=20
        scheduling = samples[-1]['executor_scheduling']
        assert scheduling['backend'] == 'managed_multithreaded'
        assert scheduling['peak_in_flight'] <= scheduling['worker_threads'] == 4
        assert node.core.offset[0]>0.
        report = {'domain':os.environ['ROS_DOMAIN_ID'],'hardware_commands_sent':False,
                  'source_hz':50,'elapsed_sec':time.monotonic()-started,
                  'integration_steps':integrated,'last_status':samples[-1]}
        if os.environ.get('YMBOT_RESPONSE_ISOLATION_REPORT'):
            Path(os.environ['YMBOT_RESPONSE_ISOLATION_REPORT']).write_text(json.dumps(report,indent=2))
    finally:
        executor.shutdown()
        thread.join(timeout=2.)
        node.destroy_node()
        source.destroy_node()
        rclpy.shutdown(context=context)
