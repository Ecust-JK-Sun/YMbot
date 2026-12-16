"""Full release state machine with synthetic TF/joints and isolated real Actions."""

import json
import os
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

pytestmark = pytest.mark.skipif(
    os.environ.get("YMBOT_RUN_ISOLATED_ROS_TESTS") != "1",
    reason="requires an explicitly isolated ROS domain")


def wait_for(predicate, node=None, timeout=5.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if node is not None:
            assert node.state != "fault", node.reason
        if predicate():
            return
        time.sleep(.005)
    assert predicate(), "isolated unload lifecycle condition timed out"


@pytest.mark.parametrize("late_acceptance", [False, True])
def test_release_cancels_drains_holds_then_represses_with_real_ros(late_acceptance, monkeypatch):
    import rclpy
    import yaml
    from control_msgs.action import FollowJointTrajectory
    from geometry_msgs.msg import TransformStamped, WrenchStamped
    from rclpy.action import ActionServer, GoalResponse, CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.context import Context
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from sensor_msgs.msg import JointState
    from tf2_msgs.msg import TFMessage
    from basic_control.cartesian_force_safety import CartesianForceSafety
    from basic_control.x_admittance_core import JOINTS
    from basic_control.x_admittance_executor import ManagedMultiThreadedExecutor
    from basic_control.admittance_node import shutdown_executor

    assert os.environ.get("ROS_DOMAIN_ID") not in (None, "0", "7")
    monkeypatch.setattr("basic_control.x_admittance_ik.check_ik_dependencies", lambda **kw: None)

    class SyntheticPlanner:
        """Deterministic x = 0.1*q0 plant; no URDF, collision or numerical IK."""
        def __init__(self, q):
            self.locked_body_neck = q[14:].copy()
            self.last_diagnostics = None
            self.checker = SimpleNamespace(_perform_collision_check=lambda q: False)

        def verify_model_feedback(self, snapshot):
            pass

        def plan(self, snapshot, target, reference, direction):
            goal = snapshot["q"][:7].copy()
            goal[0] = target[0, 3] / .1
            self.last_diagnostics = {"goal_left_feedback_aligned_pose": target.tolist()}
            return goal

    class SyntheticController(CartesianForceSafety):
        def create_planner(self, q):
            return SyntheticPlanner(q)

    context = Context()
    rclpy.init(args=[], context=context)
    namespace = "/isolated_release_hold"
    profile = yaml.safe_load((Path(__file__).resolve().parents[1] /
                             "cfg/x_axis_admittance_real_test.yaml").read_text())["x_axis_admittance"]["ros__parameters"]
    profile.update(action_name=namespace+"/follow_joint_trajectory", trajectory_topic=namespace+"/joint_trajectory",
                   wrench_topic=namespace+"/wrench", joint_state_topic=namespace+"/joints",
                   planner_process_enabled=False, performance_log_enabled=False)
    node = SyntheticController(context=context, namespace=namespace,
        parameter_overrides=[Parameter(name, value=value) for name,value in profile.items()])
    source = Node("isolated_release_source", context=context)
    tf_pub = source.create_publisher(TFMessage, "/tf", 20)
    q_pub = source.create_publisher(JointState, profile["joint_state_topic"], 10)
    w_pub = source.create_publisher(WrenchStamped, profile["wrench_topic"], 10)
    data_lock = threading.RLock()
    position = np.zeros(7)
    force, latest_goal, goals, states = [0.], [None], [], []
    received, accept, terminal = threading.Event(), threading.Event(), threading.Event()
    if not late_acceptance:
        accept.set()

    def goal_callback(request):
        received.set()
        assert accept.wait(5.)
        return GoalResponse.ACCEPT

    def handle_accepted(handle):
        with data_lock:
            latest_goal[0] = handle
            goals.append(time.monotonic())
        handle.execute()

    def execute(handle):
        target = np.array(handle.request.trajectory.points[-1].positions)
        deadline = time.monotonic() + 5.
        while time.monotonic() < deadline:
            if handle.is_cancel_requested:
                # Keep cancellation nonterminal until the test allows it, so
                # repress cannot bypass cancellation/result confirmation.
                assert terminal.wait(5.)
                handle.canceled()
                return FollowJointTrajectory.Result(error_code=0)
            with data_lock:
                if latest_goal[0] is not handle:
                    handle.abort()
                    return FollowJointTrajectory.Result(error_code=0)
                position[:] += (target - position) * .05
            time.sleep(.005)
        handle.abort()
        return FollowJointTrajectory.Result(error_code=0)

    server = ActionServer(source, FollowJointTrajectory, profile["action_name"], execute,
                          callback_group=ReentrantCallbackGroup(), goal_callback=goal_callback,
                          handle_accepted_callback=handle_accepted,
                          cancel_callback=lambda request: CancelResponse.ACCEPT)

    def publish():
        stamp = source.get_clock().now().to_msg()
        with data_lock:
            q = position.copy()
            f = force[0]
        transforms = []
        for frame in ("sensor_frame", "left_gripper_link", "right_gripper_link"):
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = "base_link", frame
            t.header.stamp = stamp
            t.transform.rotation.w = 1.
            if frame == "left_gripper_link":
                t.transform.translation.x = .1*q[0]
            transforms.append(t)
        tf_pub.publish(TFMessage(transforms=transforms))
        joints = JointState()
        joints.header.stamp, joints.name = stamp, list(JOINTS)
        joints.position = np.r_[q, np.zeros(13)].tolist()
        q_pub.publish(joints)
        wrench = WrenchStamped()
        wrench.header.stamp, wrench.header.frame_id = stamp, "sensor_frame"
        wrench.wrench.force.x = f
        w_pub.publish(wrench)

    timer = source.create_timer(.02, publish)
    source.create_subscription(String, namespace+"/x_axis_admittance/status",
                              lambda msg: states.append(json.loads(msg.data)), qos_profile_sensor_data)
    control = ManagedMultiThreadedExecutor(num_threads=4, context=context)
    publishers = MultiThreadedExecutor(num_threads=4, context=context)
    control.add_node(node)
    publishers.add_node(source)
    threads = [threading.Thread(target=e.spin, daemon=True) for e in (control, publishers)]
    for thread in threads:
        thread.start()
    try:
        response = SimpleNamespace(success=False)
        deadline = time.monotonic()+4.
        while time.monotonic()<deadline:
            response = node.start(None, SimpleNamespace())
            if response.success:
                break
            time.sleep(.02)
        assert response.success, response.message
        wait_for(lambda: node.state == "running", node)
        with data_lock:
            force[0] = 2.
        assert received.wait(3.)
        if not late_acceptance:
            wait_for(lambda: node.transport.sent >= 2, node)
        with data_lock:
            force[0] = 0.
        wait_for(lambda: node.release_phase == "cancelling", node)
        sent_at_release = node.transport.sent
        assert np.array_equal(node.core.velocity, np.zeros(6))
        accept.set()
        # A fresh re-press must not produce another goal before terminal drain.
        with data_lock:
            force[0] = 2.
        time.sleep(.12)
        assert node.release_phase == "cancelling" and node.transport.sent == sent_at_release
        with data_lock:
            force[0] = 0.
        terminal.set()
        wait_for(lambda: node.release_phase == "holding", node)
        with node.lock:
            held = node.latest_target.copy()
        time.sleep(.35)
        with node.lock:
            assert node.transport.sent == sent_at_release and node.transport.quiescent
            np.testing.assert_array_equal(node.latest_target, held)
            assert node.release_count == 1 and node.state == "running"
        with data_lock:
            force[0] = -2.
        wait_for(lambda: node.release_phase == "tracking" and node.transport.sent > sent_at_release, node)
        # The original workspace reference remains the original origin.
        assert node.reference[0, 3] == 0.
        assert node.core.velocity[0] < 0.
        assert states and any(s.get("release_hold", {}).get("phase") == "holding" for s in states)
    finally:
        accept.set()
        terminal.set()
        node.stop(None, SimpleNamespace())
        deadline = time.monotonic()+1.
        while not node.transport.quiescent and time.monotonic()<deadline:
            time.sleep(.01)
        for executor in (control, publishers):
            shutdown_executor(executor)
        for thread in threads:
            thread.join(timeout=2.)
            assert not thread.is_alive()
        timer.cancel()
        server.destroy()
        node.destroy_node()
        source.destroy_node()
        rclpy.shutdown(context=context)
