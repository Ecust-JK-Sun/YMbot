"""Response scheduling regressions without ROS contexts or motion interfaces."""

from dataclasses import replace
from types import SimpleNamespace
import threading
from unittest.mock import Mock

import numpy as np
import pytest
from geometry_msgs.msg import WrenchStamped
from rclpy.time import Time
from tf2_ros import TransformException

from test_cartesian_force_safety import preview, start, untimed  # noqa: F401
from basic_control.cartesian_force_safety_core import CartesianForceSafetyController, rotvec_to_matrix
from basic_control.cartesian_force_safety_ik import CartesianTcpPlanner


def advance(now, snap, seconds=.02):
    now[0] += seconds
    snap["force_stamp"] += int(seconds * 1e9)
    snap["joint_stamps"] = (snap["force_stamp"],) * 20


def motion(node):
    untimed(node)
    start(node)
    node.motion = True
    node.p.update(integrate_while_planning=True, reuse_completed_plans=True)
    node.transport = SimpleNamespace(pending=None, draining=False, sent=0,
                                     cancel=Mock(), submit=Mock(return_value=True))
    node.config = replace(node.config, force_limits_n=(10.,) * 3,
                          torque_limits_nm=(1.,) * 3)
    node.core = CartesianForceSafetyController(node.config, dt=1. / node.p["rate_hz"])


def complete(node, snap, *, goal=None):
    target = node.reference.copy()
    target[0, 3] += .001
    node.core.offset[0] = .001
    node.planner = SimpleNamespace(plan=Mock(return_value=(
        np.full(7, .001) if goal is None else goal)), last_diagnostics={})
    node._plan(node.snapshot(), target, node.generation)
    node.worker.join(timeout=2.)
    assert not node.worker.is_alive()
    assert node.ready_plan is not None and node.state == "running"
    node.transport.submit.assert_not_called()
    return target


@pytest.mark.parametrize("axis,offset", [(0, .0006), (3, .005)])
def test_small_targets_trigger_motion_independently_of_ik_fk_tolerances(preview, axis, offset):
    node, _, snap, *_ = preview
    motion(node)
    node.p.update(ik_position_tolerance_m=.001, ik_orientation_tolerance_rad=.01)
    node.core.offset[axis] = offset
    node.control_step(snap, .02)
    assert node.tracking_snapshot["motion_required"]
    assert node.p["ik_position_tolerance_m"] == .001
    assert node.p["ik_orientation_tolerance_rad"] == .01
    if axis == 0:
        assert node.tracking_snapshot["position_error_m"] < .001
    else:
        assert node.tracking_snapshot["orientation_error_rad"] < .01


@pytest.mark.parametrize("busy", ["worker", "acceptance", "draining"])
def test_fresh_input_keeps_integrating_while_planning_but_freezes_during_stop(preview, busy):
    node, now, snap, *_ = preview
    motion(node)
    node.worker = SimpleNamespace(is_alive=lambda: busy == "worker")
    node.transport.pending = (1,) if busy == "acceptance" else None
    node.transport.draining = busy == "draining"
    node._plan = Mock()
    snap["wrench"][0] = 4.
    for _ in range(4):
        advance(now, snap)
        node.tick()
    assert node.state == "running"
    if busy == "draining":
        assert node.integration_steps == 0 and node.integration_paused
        np.testing.assert_array_equal(node.core.offset, np.zeros(6))
    else:
        assert node.integration_steps == 4 and not node.integration_paused
        assert node.core.offset[0] < 0.
    node.transport.submit.assert_not_called()


def test_fast_plan_waits_for_new_complete_inputs_and_is_not_recomputed(preview):
    node, now, snap, *_ = preview
    motion(node)
    complete(node, snap)
    saved = node.ready_plan
    node.tick()  # Same complete batch: no re-integration, no command.
    assert node.ready_plan is saved
    snap["force_stamp"] += 20_000_000
    node.tick()  # Force alone cannot authorize submission.
    assert node.ready_plan is saved
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    now[0] += .02

    def accepted_later(goal):
        node.transport.pending = ("waiting",)
        return True

    node.transport.submit.side_effect = accepted_later
    node.tick()
    assert node.ready_plan is None and node.state == "running"
    node.transport.submit.assert_called_once()
    node.planner.plan.assert_called_once()
    assert node.ik_execution["submitted_completed"] == 1
    assert node.ik_execution["discarded_no_new_samples"] == 0


def test_a_pause_does_not_replay_stale_inputs_or_integrate_wall_clock_backlog(preview):
    node, now, snap, *_ = preview
    motion(node)
    node.worker = SimpleNamespace(is_alive=lambda: True)
    snap["wrench"][0] = 4.
    node.tick()
    assert node.integration_steps == 0
    advance(now, snap, seconds=30.)
    node.tick()
    assert node.integration_steps == 1
    assert abs(node.core.offset[0]) <= node.config.max_speed_m_s / node.p["rate_hz"]
    offset = node.core.offset.copy()
    now[0] += 30.
    node.tick()
    assert node.integration_steps == 1
    np.testing.assert_array_equal(node.core.offset, offset)


@pytest.mark.parametrize("invalid", ["expired", "reversed", "generation", "moved", "joint_step"])
def test_completed_plan_is_revalidated_and_invalid_results_are_never_sent(preview, invalid):
    node, now, snap, *_ = preview
    motion(node)
    goal = np.full(7, .009) if invalid == "joint_step" else None
    complete(node, snap, goal=goal)
    node._plan = Mock()  # Isolate handling of the already completed result.
    if invalid == "expired":
        now[0] += node.p["ready_plan_max_age_sec"] + .01
    elif invalid == "reversed":
        node.core.offset[0] = -.001
    elif invalid == "generation":
        node.generation += 1
    elif invalid == "moved":
        snap["q"][3] = .004
    else:
        snap["q"][3] = -.002
    advance(now, snap)
    node.tick()
    assert node.ready_plan is None and node.state == "running"
    node.transport.submit.assert_not_called()
    key = {"expired": "expired_completed", "reversed": "discarded_superseded_target",
           "moved": "discarded_feedback_moved", "joint_step": "discarded_feedback_moved"}.get(invalid)
    if key:
        assert node.ik_execution[key] == 1


def test_ready_result_survives_a_temporarily_missing_tf_then_uses_fresh_feedback(preview):
    node, now, snap, *_ = preview
    motion(node)
    complete(node, snap)
    original = node.snapshot.side_effect
    node.snapshot.side_effect = TransformException("waiting for acquisition-time TF")
    node.tick()
    assert node.ready_plan is not None and node.state == "running"
    node.transport.submit.assert_not_called()
    node.snapshot.side_effect = original
    advance(now, snap)
    node._plan = Mock()
    node.tick()
    node.transport.submit.assert_called_once()
    assert node.ik_execution["submitted_completed"] == 1


def test_hard_force_clears_completed_plan_before_submission(preview):
    node, now, snap, *_ = preview
    motion(node)
    complete(node, snap)
    snap["wrench"][0] = 12.
    advance(now, snap)
    node.tick()
    assert node.state == "fault" and node.ready_plan is None
    node.transport.cancel.assert_called_once()
    node.transport.submit.assert_not_called()


def test_final_speed_is_rechecked_for_completed_results(preview):
    node, now, snap, *_ = preview
    motion(node)
    complete(node, snap, goal=np.full(7, .009))
    node._plan = Mock()
    snap['q'][3] = -.0005
    advance(now, snap)
    node.tick()
    assert node.state == 'fault' and 'joint speed' in node.reason
    node.transport.submit.assert_not_called()


def test_new_external_publisher_still_blocks_a_completed_result(preview):
    node, now, snap, *_ = preview
    motion(node)
    complete(node, snap)
    node.count_publishers = lambda *_: 1
    node.get_publishers_info_by_topic = Mock(return_value=[])
    advance(now, snap)
    node.tick()
    assert node.state == 'fault' and 'trajectory' in node.reason
    assert node.ready_plan is None
    node.transport.submit.assert_not_called()


def test_completed_result_with_no_joint_progress_is_not_sent(preview):
    node, now, snap, *_ = preview
    motion(node)
    complete(node, snap, goal=np.zeros(7))
    node._plan = Mock()
    advance(now, snap)
    node.tick()
    assert node.ready_plan is None
    assert node.ik_execution['discarded_no_joint_progress'] == 1
    node.transport.submit.assert_not_called()


def test_completed_result_expires_even_when_no_new_input_arrives(preview):
    node, now, snap, *_ = preview
    motion(node)
    complete(node,snap)
    now[0] += node.p['ready_plan_max_age_sec']+.01
    node.watchdog()
    assert node.ready_plan is None and node.state == 'running'
    assert node.ik_execution['expired_completed'] == 1
    node.transport.submit.assert_not_called()


def test_subdivided_result_uses_validated_goal_pose_to_detect_pullback(preview):
    node, now, snap, *_ = preview
    motion(node)
    requested = node.reference.copy()
    requested[0, 3] = .0018
    actual_goal = node.reference.copy()
    actual_goal[0, 3] = .0004
    node.planner = SimpleNamespace(plan=Mock(return_value=np.full(7,.001)),
        last_diagnostics={'goal_left_base_pose':actual_goal.tolist()})
    node._plan(node.snapshot(),requested,node.generation)
    node.worker.join(timeout=2.)
    np.testing.assert_array_equal(node.ready_plan['target'],actual_goal)
    node._plan = Mock()
    snap['left'][0,3] = .0008
    node.core.offset[0] = .0014
    advance(now,snap)
    node.tick()
    assert node.ik_execution['discarded_superseded_target'] == 1
    node.transport.submit.assert_not_called()


def test_rotational_reversal_cannot_be_masked_by_forward_translation(preview):
    node, _, snap, *_ = preview
    motion(node)
    planned, latest = np.eye(4),np.eye(4)
    planned[0,3],latest[0,3] = .001,.0015
    planned[:3,:3] = rotvec_to_matrix([.003,0.,0.])
    latest[:3,:3] = rotvec_to_matrix([-.003,0.,0.])
    assert not node.pending_target_valid(snap,planned,latest)


@pytest.mark.parametrize('kind',['translation','rotation'])
def test_feedback_alignment_does_not_bypass_the_original_model_consistency_guard(kind):
    planner = object.__new__(CartesianTcpPlanner)
    from basic_control.cartesian_force_safety_core import CartesianSafetyConfig
    planner.config = CartesianSafetyConfig()
    planner.p = {'feedback_relative_targets':True,'ik_position_tolerance_m':.001,
                 'ik_orientation_tolerance_rad':.01}
    planner.forward = lambda q: (np.eye(4),np.eye(4))
    observed = np.eye(4)
    if kind=='translation':
        observed[0,3] = .0011
    else:
        observed[:3,:3] = rotvec_to_matrix([.0105,0.,0.])
    snap = {'q':np.zeros(20),'left':observed,'right':np.eye(4)}
    with pytest.raises(ValueError,match='URDF FK and feedback TF disagree'):
        planner._validated_plan(snap,observed,observed,None,{})


def test_async_target_publisher_cannot_block_integration_or_build_a_pose_queue(preview):
    node, now, snap, publishers, *_ = preview
    untimed(node)
    start(node)
    node.p['async_diagnostics'] = True
    snap['wrench'][0] = 4.
    advance(now,snap)
    node.tick()
    entered,release = threading.Event(),threading.Event()

    def delayed(*_):
        entered.set()
        assert release.wait(timeout=2.)

    publishers['~/target_tcp'].publish.side_effect = delayed
    thread = threading.Thread(target=node.publish_diagnostic_target)
    thread.start()
    try:
        assert entered.wait(timeout=1.)
        for _ in range(5):
            advance(now,snap)
            node.tick()
        assert node.integration_steps == 6
        assert node.target_sequence == 6
        assert node.published_target_sequence == 1
        assert node.latest_target[0,3] == node.core.offset[0]
    finally:
        release.set()
        thread.join(timeout=2.)
    publishers['~/target_tcp'].publish.side_effect = None
    node.publish_diagnostic_target()
    assert node.published_target_sequence == 6
    assert publishers['~/target_tcp'].publish.call_count == 2


def test_stopping_discards_ready_and_late_results(preview):
    node, _, snap, *_ = preview
    motion(node)
    complete(node, snap)
    node.stop(None, SimpleNamespace())
    assert node.ready_plan is None
    node.transport.submit.assert_not_called()


def test_stop_while_solver_is_busy_fences_its_late_result(preview):
    node, _, snap, *_ = preview
    motion(node)
    entered, release = threading.Event(), threading.Event()

    def solve(*_):
        entered.set()
        assert release.wait(timeout=2.)
        return np.full(7, .001)

    node.planner = SimpleNamespace(plan=solve)
    node._plan(node.snapshot(), node.reference.copy(), node.generation)
    try:
        assert entered.wait(timeout=1.)
        node.stop(None, SimpleNamespace())
    finally:
        release.set()
        node.worker.join(timeout=2.)
    assert not node.worker.is_alive() and node.ready_plan is None
    node.transport.submit.assert_not_called()


@pytest.mark.parametrize("blocked", ["status", "target", "graph"])
def test_slow_diagnostic_or_graph_operation_does_not_hold_the_input_mutex(preview, blocked):
    node, now, snap, publishers, *_ = preview
    start(node)
    now[0] += .02
    entered, release = threading.Event(), threading.Event()

    def delay(*_):
        entered.set()
        assert release.wait(timeout=2.)
        return 0

    if blocked == "status":
        publishers["~/status"].publish.side_effect = delay
        callback = node.publish_status
    elif blocked == "target":
        publishers["~/target_tcp"].publish.side_effect = delay
        callback = node.tick
    else:
        node.motion = True
        node.count_publishers = delay
        callback = node.tick
    thread = threading.Thread(target=callback)
    thread.start()
    input_done = threading.Event()

    def force_input():
        msg = WrenchStamped()
        msg.header.frame_id = "sensor_frame"
        msg.header.stamp = Time(seconds=100.).to_msg()
        node.on_force(msg)
        input_done.set()

    input_thread = None
    try:
        assert entered.wait(timeout=1.)
        input_thread = threading.Thread(target=force_input)
        input_thread.start()
        assert input_done.wait(timeout=.5)
        if blocked == "graph":
            # The operator can stop while graph inspection is still blocked.
            node.motion = False
            node.stop(None, SimpleNamespace())
    finally:
        release.set()
        thread.join(timeout=2.)
        if input_thread is not None:
            input_thread.join(timeout=2.)
    assert not thread.is_alive()
    stage = {"status": "status_publish", "target": "target_publish", "graph": "ownership_query"}[blocked]
    assert node.timings.snapshot()[stage]["count"] >= 1


def test_slow_performance_log_output_does_not_block_admittance(preview, monkeypatch):
    from ft_sensor_calibration.runtime_metrics import RuntimeMetrics
    node, now, snap, *_ = preview
    start(node)
    node.performance = RuntimeMetrics(enabled=True)
    advance(now, snap)
    node.tick()
    before = node.integration_steps
    entered, release = threading.Event(), threading.Event()
    logger = Mock()
    def delay(*args):
        entered.set()
        assert release.wait(timeout=2.)
    logger.info.side_effect = delay
    monkeypatch.setattr(type(node), 'get_logger', lambda self: logger)
    thread = threading.Thread(target=node.log_performance)
    thread.start()
    try:
        assert entered.wait(timeout=1.)
        advance(now, snap)
        node.tick()
        assert node.integration_steps == before+1
    finally:
        release.set()
        thread.join(timeout=2.)
    assert not thread.is_alive()
