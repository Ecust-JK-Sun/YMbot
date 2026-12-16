"""Shared lifecycle regressions using the original one-axis test controller."""

from concurrent.futures import Future, ThreadPoolExecutor
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import threading
from unittest.mock import Mock

import numpy as np
import pytest
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, WrenchStamped
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import TransformException

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from basic_control import admittance_node as module  # noqa: E402
from basic_control.x_admittance_action import ActionStream  # noqa: E402
from basic_control.x_admittance_core import AdmittanceConfig  # noqa: E402


@pytest.fixture
def preview(monkeypatch):
    values, publishers = {"use_sim_time": False, "enable_motion": False}, {}
    monkeypatch.setattr(module.Node, "__init__", lambda *a, **k: None)
    monkeypatch.setattr(module.Node, "declare_parameter",
                        lambda self, name, value, *a: values.setdefault(name, value))
    monkeypatch.setattr(module.Node, "get_parameter",
                        lambda self, name: SimpleNamespace(value=values[name]))
    monkeypatch.setattr(module.Node, "get_logger", lambda self: Mock())
    monkeypatch.setattr(module.Node, "get_clock", lambda self: SimpleNamespace(
        now=lambda: Time(nanoseconds=100_000_000_000)))
    monkeypatch.setattr(module.Node, "create_subscription", Mock())
    monkeypatch.setattr(module.Node, "create_service", Mock())
    monkeypatch.setattr(module.Node, "create_timer", Mock())
    monkeypatch.setattr(module.Node, "count_publishers", lambda *a: 0)

    def publisher(self, kind, name, *args):
        publishers[name] = Mock()
        return publishers[name]

    monkeypatch.setattr(module.Node, "create_publisher", publisher)
    receiver = SimpleNamespace(buffer=Mock(), listener=Mock(), close=Mock(),
                               status=lambda: {"executor": "test_receiver"})
    monkeypatch.setattr(module, "DedicatedTFReceiver", lambda parent: receiver)
    now = [100.]
    monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=lambda: now[0]))
    node = module.AdmittanceNode()
    snapshot = {"q": np.zeros(20), "wrench": np.zeros(6), "sensor": np.eye(4),
                "left": np.eye(4), "right": np.eye(4), "quaternion": [0., 0., 0., 1.],
                "force_stamp": 100_000_000_000}
    node.snapshot = Mock(side_effect=lambda: {
        name: value.copy() if hasattr(value, "copy") else value
        for name, value in snapshot.items()
    })
    return node, now, snapshot, publishers


def start(node):
    response = node.start(None, SimpleNamespace())
    assert response.success, response.message


def test_preview_has_no_arm_or_gripper_command_endpoints(preview):
    node, now, snap, publishers = preview
    assert not node.motion and node.transport is None
    assert set(publishers) == {"~/status", "~/target_tcp"}
    start(node)
    snap["wrench"][0] = 2.
    for _ in range(100):
        now[0] += .02
        node.tick()
    assert node.core.displacement > 0.
    assert node.state == "running"
    assert node.transport is None
    snap["wrench"][:] = 0.
    for _ in range(100):
        now[0] += .02
        node.tick()
    assert node.core.speed == 0.
    stopped_at = node.core.displacement
    now[0] += .02
    node.tick()
    assert node.core.displacement == stopped_at > 0.


def test_real_mode_rejects_missing_force_or_torque_limits(preview):
    node, _, _, _ = preview
    node.motion = True
    with pytest.raises(ValueError, match="force_limits_n AND torque_limits_nm"):
        node._validate_parameters()
    node.config = AdmittanceConfig(force_limits_n=(10., 10., 10.))
    with pytest.raises(ValueError, match="force_limits_n AND torque_limits_nm"):
        node._validate_parameters()


def test_preview_stop_is_immediate_and_restart_captures_current_tcp(preview):
    node, now, snap, _ = preview
    start(node)
    node.stop(None, SimpleNamespace())
    assert node.state == "observing" and node.stop_confirmed
    snap["left"][:3, 3] = [.1, .2, .3]
    start(node)
    np.testing.assert_array_equal(node.core.position0, [.1, .2, .3])


def test_repeated_start_is_rejected_without_replacing_the_active_reference(preview):
    node, _, snap, _ = preview
    start(node)
    snap["left"][0, 3] = .1
    response = node.start(None, SimpleNamespace())
    assert not response.success
    assert node.state == "running"
    np.testing.assert_array_equal(node.core.position0, [0., 0., 0.])


def test_force_watchdog_latches_fault_without_another_sensor_callback(preview):
    node, now, _, _ = preview
    start(node)
    node.force = (100_000_000_000, now[0], np.zeros(6))
    now[0] += 1.
    node.watchdog()
    assert node.state == "fault" and node.core.speed == 0.


def test_watchdog_identifies_expired_force_even_when_it_just_arrived(preview):
    node, now, _, _ = preview
    start(node)
    node.force = (99_847_000_000, now[0], np.zeros(6))
    node.watchdog()
    assert node.state == "fault" and node.core.speed == 0.
    assert node.reason.startswith("zeroed wrench (watchdog):")
    assert "age=0.153 s" in node.reason


def test_repeated_missing_tf_can_exceed_integration_deadline_with_regular_timer(preview):
    node, now, _, _ = preview
    start(node)
    snapshot = node.snapshot.side_effect
    node.snapshot.side_effect = TransformException("waiting for force acquisition TF")
    for _ in range(5):
        now[0] += .02
        node.tick()
    assert node.state == "running" and node.last_tick == 100.
    node.snapshot.side_effect = snapshot
    now[0] += .02
    node.tick()
    assert node.state == "fault" and node.core.speed == 0.
    assert "dt=0.120000 s" in node.reason
    assert "allowed=(0, 0.100000] s" in node.reason


@pytest.mark.parametrize("value,age", [(float("nan"), 0.), (1., 1.)])
def test_invalid_or_stale_force_callback_stops_an_active_session(preview, value, age):
    node, _, _, _ = preview
    start(node)
    msg = WrenchStamped()
    msg.header.frame_id = "sensor_frame"
    msg.header.stamp = Time(seconds=100. - age).to_msg()
    msg.wrench.force.x = value
    node.on_force(msg)
    assert node.state == "fault" and node.force is None
    assert node.core.speed == 0.


@pytest.mark.parametrize("seconds", [0., 99., 100.1])
def test_start_retains_rejected_wrench_timestamp_reason(preview, seconds):
    node, now, _, publishers = preview
    msg = WrenchStamped()
    msg.header.frame_id = "sensor_frame"
    msg.header.stamp = Time(seconds=seconds).to_msg()
    node.on_force(msg)
    assert node.force is None
    assert "zeroed wrench" in node.last_force_error
    assert f"age={100. - seconds:.3f} s" in node.last_force_error
    node.snapshot = module.AdmittanceNode.snapshot.__get__(node)
    response = node.start(None, SimpleNamespace())
    assert not response.success and node.last_force_error in response.message
    assert node.state == "observing" and node.transport is None
    now[0] += .02
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    assert status["force_age_sec"] is None  # Rejected input is not used by the control core.
    assert status["wrench_input"]["received"]
    assert status["wrench_input"]["last_message_age_sec"] == pytest.approx(100. - seconds)
    assert status["wrench_input"]["last_arrival_age_sec"] == pytest.approx(.02)
    assert status["wrench_input"]["last_error"] == node.last_force_error
    assert status["instance"]["status_schema_version"] == 2
    msg.header.stamp = Time(seconds=100).to_msg()
    node.on_force(msg)
    assert node.force is not None and node.last_force_error == ""


def test_start_identifies_missing_wrench_before_any_callback(preview):
    node, _, _, publishers = preview
    node.snapshot = module.AdmittanceNode.snapshot.__get__(node)
    response = node.start(None, SimpleNamespace())
    assert not response.success and "no zeroed wrench message received" in response.message
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    assert not status["wrench_input"]["received"]
    assert status["wrench_input"]["last_message_age_sec"] is None
    assert status["wrench_input"]["last_arrival_age_sec"] is None


def test_joint_mapping_uses_names_and_does_not_require_velocity(preview):
    node, _, _, _ = preview
    msg = JointState()
    msg.header.stamp = Time(seconds=100).to_msg()
    msg.name = list(reversed(module.JOINTS))
    msg.position = list(reversed([i * .01 for i in range(20)]))
    node.on_joints(msg)
    q, stamp = node.joint_snapshot()
    np.testing.assert_allclose(q, np.arange(20) * .01)
    assert stamp == 100_000_000_000


def test_force_tf_uses_acquisition_time_and_tcp_tf_is_age_checked(preview):
    node, now, _, _ = preview
    node.force = (100_000_000_000, now[0], np.zeros(6))
    node.joints = {name: (0., 100_000_000_000, now[0]) for name in module.JOINTS}
    transform = TransformStamped()
    transform.header.stamp = Time(seconds=100).to_msg()
    transform.transform.rotation.w = 1.
    node.tf_buffer.lookup_transform.return_value = transform
    result = module.AdmittanceNode.snapshot(node)
    calls = node.tf_buffer.lookup_transform.call_args_list
    assert calls[0].args[2].nanoseconds == 100_000_000_000
    assert calls[1].args[2].nanoseconds == 0  # latest TCP, then checked for age/skew
    np.testing.assert_array_equal(result["sensor"], np.eye(4))
    assert node.sample_timing["skew_sec"] == 0.
    transform.header.stamp = Time(seconds=99).to_msg()
    with pytest.raises(ValueError, match="stale"):
        module.AdmittanceNode.snapshot(node)
    assert node.sample_timing == {}  # Do not retain an earlier successful timing report.


@pytest.mark.parametrize("oldest_source", ["joints", "left_tcp_tf", "right_tcp_tf"])
def test_start_reports_lagging_source_in_response_and_status(preview, oldest_source):
    node, now, _, publishers = preview
    stamps = {name: 100_000_000_000
              for name in ("force", "joints", "left_tcp_tf", "right_tcp_tf")}
    stamps[oldest_source] -= 90_000_000  # Fresh individually, outside the 60 ms skew limit.
    node.force = (stamps["force"], now[0], np.zeros(6))
    node.joints = {name: (0., stamps["joints"], now[0]) for name in module.JOINTS}
    frame_sources = {"sensor_frame": "force", "left_gripper_link": "left_tcp_tf",
                     "right_gripper_link": "right_tcp_tf"}

    def lookup(base, frame, point):
        result = TransformStamped()
        result.header.stamp = Time(nanoseconds=stamps[frame_sources[frame]]).to_msg()
        result.transform.rotation.w = 1.
        return result

    node.tf_buffer.lookup_transform.side_effect = lookup
    node.snapshot = module.AdmittanceNode.snapshot.__get__(node)
    response = node.start(None, SimpleNamespace())
    assert not response.success
    assert "90.0 ms > 60.0 ms" in response.message
    assert f"oldest={oldest_source}" in response.message
    assert node.state == "observing" and node.core.state == "idle"
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    assert status["last_observation_error"] == response.message
    assert status["motion_goal_count"] == 0
    assert status["sample_timing"]["oldest_source"] == oldest_source
    assert status["sample_timing"]["skew_sec"] == pytest.approx(.09)
    assert status["sample_timing"]["age_sec"][oldest_source] == pytest.approx(.09)
    assert status["sample_timing"]["max_sync_error_sec"] == .06


@pytest.mark.parametrize("motion", [False, True])
def test_compensation_delay_is_reported_in_preview_and_rejected_for_motion(preview, motion):
    node, now, _, publishers = preview
    node.motion = motion
    force_stamp = 99_908_300_000  # 91.7 ms behind current joints/TCP, still inside 150 ms.
    node.force = (force_stamp, now[0], np.zeros(6))
    node.joints = {name: (0., 100_000_000_000, now[0]) for name in module.JOINTS}

    def lookup(base, frame, point):
        result = TransformStamped()
        stamp = force_stamp if frame == "sensor_frame" else 100_000_000_000
        result.header.stamp = Time(nanoseconds=stamp).to_msg()
        result.transform.rotation.w = 1.
        return result

    node.tf_buffer.lookup_transform.side_effect = lookup
    node.snapshot = module.AdmittanceNode.snapshot.__get__(node)
    response = node.start(None, SimpleNamespace())
    if motion:
        assert not response.success
        assert "force/joints/TF sample skew too large: 91.7 ms > 60.0 ms" in response.message
        assert node.state == "observing"
    else:
        assert response.success
        node.force[2][0] = 2.
        now[0] += .02
        node.tick()
        assert node.state == "running" and node.core.state == "following"
        assert node.core.displacement > 0.
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    timing = status["sample_timing"]
    assert timing["skew_sec"] == pytest.approx(.0917)
    assert timing["oldest_source"] == "force"
    assert timing["max_sync_error_sec"] == .06
    assert timing["preview_timing_ok"] and not timing["motion_timing_ok"]
    assert timing["policy"] == ("all_sources" if motion else "preview_groups")
    assert timing["groups"]["force_frame"]["skew_sec"] == 0.
    assert timing["groups"]["feedback"]["skew_sec"] == 0.
    assert status["motion_goal_count"] == 0
    assert node.transport is None


def test_preview_still_rejects_force_tf_from_a_different_time(preview):
    node, now, _, _ = preview
    node.force = (99_908_300_000, now[0], np.zeros(6))
    node.joints = {name: (0., 100_000_000_000, now[0]) for name in module.JOINTS}
    transform = TransformStamped()
    transform.header.stamp = Time(seconds=100).to_msg()
    transform.transform.rotation.w = 1.
    node.tf_buffer.lookup_transform.return_value = transform
    with pytest.raises(ValueError, match="force/sensor TF sample skew too large"):
        module.AdmittanceNode.snapshot(node)
    assert not node.sample_timing["preview_timing_ok"]


@pytest.mark.parametrize("motion", [False, True])
def test_delayed_force_beyond_freshness_budget_is_rejected_in_both_modes(preview, motion):
    node, now, _, _ = preview
    node.motion = motion
    node.force = (99_840_000_000, now[0], np.zeros(6))
    with pytest.raises(ValueError, match="zeroed wrench.*stale.*age=0.160 s"):
        module.AdmittanceNode.snapshot(node)


def test_stop_fences_off_an_inflight_ik_result(preview):
    node, _, snap, _ = preview
    start(node)
    node.motion = True
    node.transport = SimpleNamespace(pending=None, cancel=Mock(), submit=Mock())
    entered, proceed = threading.Event(), threading.Event()

    def plan(*args):
        entered.set()
        assert proceed.wait(2.)
        return np.zeros(7)

    node.planner = SimpleNamespace(plan=plan)
    node._plan(snap, np.eye(4), node.generation)
    assert entered.wait(2.)
    node.fault("test stop while solving")
    proceed.set()
    node.worker.join(timeout=2.)
    assert not node.worker.is_alive()
    node.transport.submit.assert_not_called()
    node.transport.cancel.assert_called_once()


def stream():
    result = object.__new__(ActionStream)
    result.metrics, result.name = None, "/left_arm_controller/follow_joint_trajectory"
    result.lock, result.failed = threading.RLock(), Mock()
    result.client = Mock()
    result.client.server_is_ready.return_value = True
    result.horizon, result.tolerance = .06, .02
    result.enforce_timing_limits = True
    result.epoch = result.sequence = result.sent = 0
    result.pending = result.cancelled_at = None
    result.handles, result.owned_ids = {}, set()
    return result


@pytest.mark.parametrize("enforce_timing_limits", [False, True])
def test_goal_accepted_after_stop_is_cancelled_and_cannot_resume(enforce_timing_limits):
    transport = stream()
    transport.enforce_timing_limits = enforce_timing_limits
    acceptance, terminal, cancellation = Future(), Future(), Future()
    cancellation.set_result(SimpleNamespace(return_code=0))
    transport.client.send_goal_async.return_value = acceptance
    assert transport.submit(np.ones(7) * .001)
    sent_goal = transport.client.send_goal_async.call_args.args[0]
    assert len(sent_goal.trajectory.points) == 1
    assert sent_goal.trajectory.points[0].time_from_start.nanosec == 60_000_000
    transport.cancel()
    assert transport.draining
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = terminal
    handle.cancel_goal_async.return_value = cancellation
    acceptance.set_result(handle)
    handle.cancel_goal_async.assert_called_once()
    assert transport.draining
    assert not transport.submit(np.ones(7) * .002)
    terminal.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED,
                                        result=SimpleNamespace(error_code=0, error_string="")))
    assert transport.quiescent and not transport.draining
    transport.failed.assert_not_called()
    transport.client.send_goal_async.return_value = Future()
    assert transport.submit(np.ones(7) * .001)
    assert not transport.draining  # A new generation is not an old cancellation.


def test_controller_rejection_and_missing_acceptance_are_reported():
    transport = stream()
    acceptance = Future()
    transport.client.send_goal_async.return_value = acceptance
    transport.submit(np.zeros(7))
    with pytest.raises(ValueError, match="acceptance timeout"):
        transport.check_deadlines(transport.pending[1] + 1., .3)
    acceptance.set_result(Mock(accepted=False))
    transport.failed.assert_called_once_with("left controller rejected trajectory")


def test_command_rate_counts_only_successfully_sent_and_accepted_requests():
    from ft_sensor_calibration.runtime_metrics import RuntimeMetrics
    transport = stream()
    metrics = transport.metrics = RuntimeMetrics()
    response = Future()
    transport.client.send_goal_async.return_value = response
    assert transport.submit(np.ones(7)*.001)
    assert not transport.submit(np.ones(7)*.002)  # Still waiting for acceptance.
    assert metrics.snapshot()['stages']['joint_goal_submit']['count'] == 1
    assert 'joint_goal_accepted' not in metrics.snapshot()['stages']
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()  # Previous goal keeps executing.
    response.set_result(handle)
    transport.client.send_goal_async.return_value = Future()
    assert transport.submit(np.ones(7)*.002)  # No wait for previous execution result.
    status = metrics.snapshot()['stages']
    assert status['joint_goal_submit']['count'] == 2
    assert status['joint_goal_accepted']['count'] == 1


def test_untimed_action_disables_local_deadlines_but_keeps_short_segment_duration():
    transport = stream()
    transport.enforce_timing_limits = False
    transport.client.send_goal_async.return_value = Future()
    assert transport.submit(np.zeros(7))
    message = transport.client.send_goal_async.call_args.args[0]
    assert message.goal_time_tolerance.sec == 0 and message.goal_time_tolerance.nanosec == 0
    assert message.trajectory.points[0].time_from_start.nanosec == 60_000_000
    transport.check_deadlines(transport.pending[1] + 1000., .3)
    transport.cancel()
    transport.check_deadlines(transport.cancelled_at + 1000., .3)
    assert transport.draining  # No new goal may bypass cancellation confirmation.


def test_exit_drains_callbacks_before_destroying_ros_entities(preview, monkeypatch):
    node, _, _, _ = preview
    entered, proceed, finished = threading.Event(), threading.Event(), threading.Event()
    events, submitted = [], []

    class CallbackPool(ThreadPoolExecutor):
        def shutdown(self, wait=True, **kwargs):
            events.append("drain_pool")
            proceed.set()
            return super().shutdown(wait=wait, **kwargs)

    pool = CallbackPool(max_workers=1)

    def callback():
        entered.set()
        assert proceed.wait(2.)
        with node.lock:
            assert node.closed and "destroy_node" not in events
        finished.set()

    def spin():
        submitted.append(pool.submit(callback))
        assert entered.wait(2.)
        raise KeyboardInterrupt

    def destroy_node():
        assert finished.is_set()
        events.append("destroy_node")

    executor = SimpleNamespace(
        _executor=pool, add_node=Mock(), remove_node=Mock(), spin=spin,
        shutdown=lambda: events.append("shutdown_executor"),
    )
    node.destroy_node = destroy_node
    monkeypatch.setattr(module, "MultiThreadedExecutor", lambda **kwargs: executor)
    monkeypatch.setattr(module.rclpy, "init", Mock())
    monkeypatch.setattr(module.rclpy, "ok", lambda: True)
    monkeypatch.setattr(module.rclpy, "shutdown", lambda: events.append("shutdown_context"))
    monkeypatch.setattr(module.signal, "signal", Mock())
    try:
        module.main(node_type=lambda: node)
        submitted[0].result(timeout=2.)
        assert events == ["drain_pool", "shutdown_executor", "destroy_node", "shutdown_context"]
    finally:
        proceed.set()
        pool.shutdown(wait=True)
