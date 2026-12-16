"""ROS adapter lifecycle with mocked interfaces: no DDS or physical commands."""

import importlib.util
import json
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from threading import RLock
from unittest.mock import Mock

import numpy as np
import pytest
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import TransformStamped, WrenchStamped
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import TransformException

from test_cartesian_force_safety import preview  # noqa: F401
from basic_control import peg_insertion as module
from basic_control import x_admittance_action as action_module
from basic_control.admittance_node import JOINTS
from basic_control.cartesian_force_safety_core import rotvec_to_matrix
from basic_control.peg_insertion_ik import PegInsertionPlanner
from test_peg_insertion_core import legacy_profile, profile


@pytest.fixture
def task(preview, monkeypatch):
    _, now, snap, publishers, subscriptions, values = preview
    values.update(legacy_profile())
    monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=lambda: now[0]))
    node = module.PegInsertion()
    snap["sensor"][:3, :3] = rotvec_to_matrix([0., -np.pi/2, 0.])
    snap["feedback_tf_stamps"] = (snap["force_stamp"],)*2
    node.snapshot = Mock(side_effect=lambda: {
        key: value.copy() if hasattr(value,"copy") else value for key,value in snap.items()})
    response = node.start(None,SimpleNamespace())
    assert response.success,response.message
    return node,now,snap,publishers


def advance(now,snap,dt=.02):
    now[0] += dt
    stamp=int(now[0]*1e9)
    snap["force_stamp"]=stamp
    snap["joint_stamps"]=(stamp,)*20
    snap["feedback_tf_stamps"]=(stamp,)*2


@pytest.fixture
def terminal_task(preview, monkeypatch):
    _, now, snap, publishers, _, values = preview
    values.update(profile())
    monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=lambda: now[0]))
    node = module.PegInsertion()
    snap["sensor"] = np.eye(4)
    snap["wrench"][:] = 0.
    snap["feedback_tf_stamps"] = (snap["force_stamp"],)*2
    node.snapshot = Mock(side_effect=lambda: {
        k: v.copy() if hasattr(v, "copy") else v for k, v in snap.items()})
    response = node.start(None, SimpleNamespace())
    assert response.success
    node.motion = True
    node.transport = SimpleNamespace(pending=None, draining=False, quiescent=True,
                                     cancel=Mock(), submit=Mock(return_value=True))
    node._plan = Mock()
    return node, now, snap


def test_terminal_boundary_fences_old_plans_then_plans_only_locked_z(terminal_task):
    node, now, snap = terminal_task
    snap["left"][2, 3] = -.04
    snap["wrench_tcp"] = snap["left"].copy()
    node.ready_plan = {"generation": node.generation}
    generation = node.generation
    node.transport.quiescent = False
    node.transport.draining = True
    for _ in range(12):
        advance(now, snap); node.tick()
    assert node.state == "running" and node.insertion.phase == "cancelling"
    assert node.generation == generation+1 and node.ready_plan is None
    node.transport.cancel.assert_called_once()
    node._plan.assert_not_called()
    node.transport.quiescent = True
    node.transport.draining = False
    for _ in range(30):
        advance(now, snap); node.tick()
        if node.insertion.phase == "terminal":
            break
    assert node.insertion.phase == "terminal"
    locked = node.insertion.terminal_lock_pose.copy()
    snap["wrench"][:] = [.8, -.7, .5, .15, -.2, .08]
    # Accumulate enough substeps to exceed the normal IK motion trigger.
    for _ in range(10):
        advance(now, snap); node.tick()
    assert node.state == "running" and node.insertion.phase == "terminal"
    node._plan.assert_called()
    np.testing.assert_array_equal(node.latest_target[:2, 3], locked[:2, 3])
    np.testing.assert_array_equal(node.latest_target[:3, :3], locked[:3, :3])
    assert node.latest_target[2, 3] < locked[2, 3]


def test_terminal_contact_completes_after_cancel_without_new_rotation(terminal_task):
    node, now, snap = terminal_task
    snap["left"][2, 3] = -.045
    snap["wrench_tcp"] = snap["left"].copy()
    snap["wrench"][:] = [.4, -.5, node.insertion.s.terminal_stop_force_n, .15, -.2, .04]
    node.ready_plan = {"generation": node.generation}
    advance(now, snap); node.tick()
    assert node.insertion.phase == "cancelling" and node.ready_plan is None
    assert node.insertion.terminal_contact_latched
    for _ in range(70):
        snap["wrench"][2] = node.insertion.s.terminal_hold_force_n+.2
        advance(now, snap); node.tick()
    assert node.state == "running" and node.insertion.phase == "completed"
    node.transport.cancel.assert_called_once()
    node._plan.assert_not_called()
    assert node.control_status()["insertion"]["terminal_stop_force_n"] == node.insertion.s.terminal_stop_force_n
    held = node.latest_target.copy()
    snap["wrench"][:] = 0.
    for _ in range(20):
        advance(now, snap); node.tick()
    np.testing.assert_array_equal(node.latest_target, held)
    assert node.insertion.phase == "completed"


def test_terminal_bad_entry_or_lost_contact_never_restarts_planning(terminal_task):
    node, now, snap = terminal_task
    snap["left"][2, 3] = -.045
    snap["wrench_tcp"] = snap["left"].copy()
    snap["wrench"][2] = node.insertion.s.terminal_stop_force_n
    advance(now, snap); node.tick()
    snap["wrench"][2] = .1
    for _ in range(550):
        advance(now, snap); node.tick()
        if node.state == "fault":
            break
    assert node.state == "fault" and "verification timeout" in node.reason
    assert node.insertion.alignment_count == node.insertion.resume_count == 0
    node._plan.assert_not_called()


def loaded(task):
    node,now,snap,*_=task
    node.motion=True
    node.transport=SimpleNamespace(pending=None,draining=False,quiescent=True,sent=0,
                                   cancel=Mock(),submit=Mock(return_value=True))
    node._plan=Mock()
    snap["wrench"][:]=[2.,0.,0.,0.,0.,0.]
    for _ in range(5):advance(now,snap);node.tick()
    assert node.insertion.phase=="inserting" and node.state=="running"
    return node,now,snap


def test_feedback_bias_survives_hold_but_not_force_target_after_resume(task):
    node, now, snap = loaded(task)
    saved = node.insertion.correction_target.copy()
    snap["left"][:3, 3] = [.0005, -.0002, -.02]
    snap["left"][:3, :3] = rotvec_to_matrix([.001, -.001, .001])
    snap["wrench_tcp"] = snap["left"].copy()
    snap["wrench"][:] = [5.2, 0., 0., 0., 0., 0.]
    node.ready_plan = {"generation": node.generation}
    node.transport.quiescent = False
    node._plan.reset_mock()
    advance(now, snap); node.tick()
    assert node.insertion.phase == "cancelling" and node.ready_plan is None
    node.transport.cancel.assert_called_once()
    np.testing.assert_array_equal(node.insertion.target, snap["left"])
    np.testing.assert_array_equal(node.insertion.correction_target, saved)
    for _ in range(5):
        advance(now, snap); node.tick()
    node._plan.assert_not_called()
    node.transport.quiescent = True
    snap["wrench"][:] = 0.
    for _ in range(50):
        advance(now, snap); node.tick()
        if node.insertion.phase == "inserting":
            break
    assert node.insertion.phase == "inserting"
    np.testing.assert_array_equal(node.insertion.target, snap["left"])
    np.testing.assert_array_equal(node.insertion.correction_target, saved)
    advance(now, snap); node.tick()
    target = node.insertion.target
    assert 0. < snap["left"][0, 3]-target[0, 3] <= .02*node.insertion.s.lateral_speed_m_s+1e-12
    assert 0. < target[1, 3]-snap["left"][1, 3] <= .02*node.insertion.s.lateral_speed_m_s+1e-12
    assert target[2, 3] < snap["left"][2, 3]
    status = node.control_status()["insertion"]
    np.testing.assert_allclose(np.array(status["correction_target_base_pose"])[:2, 3], saved[:2, 3])
    assert node.state == "running"


def test_tracking_recovery_fences_actions_holds_z_and_keeps_freshness_guard(task):
    node, now, snap = loaded(task)
    saved = node.insertion.correction_target.copy()
    snap["left"][:3, 3] = [.005179080645457357, -.0016014089515529184, -.01426721125345043]
    snap["wrench_tcp"] = snap["left"].copy()
    snap["wrench"][:] = 0.
    node.ready_plan = {"generation": node.generation}
    node.transport.quiescent = False
    node.transport.draining = True
    node._plan.reset_mock()
    advance(now, snap); node.tick()
    assert node.insertion.phase == "cancelling" and node.ready_plan is None
    assert node.insertion.stop_destination == "recovering"
    node.transport.cancel.assert_called_once()
    for _ in range(5):
        advance(now, snap); node.tick()
    node._plan.assert_not_called()
    node.transport.quiescent = True
    node.transport.draining = False
    for _ in range(50):
        advance(now, snap); node.tick()
        if node.insertion.phase == "recovering":
            break
    assert node.insertion.phase == "recovering"
    for _ in range(25):
        advance(now, snap); node.tick()
    assert node.state == "running"
    node._plan.assert_called()
    assert node.latest_target[0, 3] < snap["left"][0, 3]
    assert node.latest_target[1, 3] > snap["left"][1, 3]
    assert node.latest_target[2, 3] == snap["left"][2, 3]
    np.testing.assert_array_equal(node.insertion.correction_target, saved)
    status = node.control_status()["insertion"]
    assert status["tracking_recovery_active"] and status["tracking_recovery_count"] == 1
    assert not status["force_control_active"] and status["axial_hold_active"]
    advance(now, snap)
    snap["force_stamp"] = int((now[0]-1.)*1e9)
    node.tick()
    assert node.state == "fault"  # Recovery never permits stale force data.
    assert "fresh" in node.reason or "watchdog" in node.reason


@pytest.mark.parametrize("enabled", [True, False])
def test_recovery_dispatch_waits_for_previous_result_when_enabled(task, enabled):
    node, now, snap = loaded(task)
    node.p["recovery_wait_for_goal_result"] = enabled
    snap["left"][:3, 3] = [1.5 * node.insertion.s.descent_resume_xy_tolerance_m, 0., -.02]
    snap["wrench_tcp"] = snap["left"].copy()
    snap["wrench"][:] = 0.
    node.insertion._resume(snap["left"], now[0], "recovering")
    node._try_completed_plan = Mock()
    node._plan.reset_mock()

    node.transport.quiescent = False  # Accepted trajectory still awaiting its result.
    for _ in range(5):
        advance(now, snap)
        node.tick()
    assert node.insertion.phase == "recovering"
    assert node.tracking_snapshot["recovery_waiting_for_goal_result"] is enabled
    assert node.latest_target[0, 3] < snap["left"][0, 3]
    assert node.latest_target[2, 3] == snap["left"][2, 3]
    if enabled:
        node._try_completed_plan.assert_not_called()
        node._plan.assert_not_called()
    else:
        node._try_completed_plan.assert_called()
        node._plan.assert_called()

    node._try_completed_plan.reset_mock()
    node._plan.reset_mock()
    node.transport.quiescent = True
    advance(now, snap)
    node.tick()
    assert not node.tracking_snapshot["recovery_waiting_for_goal_result"]
    node._try_completed_plan.assert_called_once()
    node._plan.assert_called_once()
    assert node._plan.call_args.args[0]["force_stamp"] == snap["force_stamp"]


def test_recovery_can_cancel_while_waiting_for_previous_result(task):
    node, now, snap = loaded(task)
    assert node.p["recovery_wait_for_goal_result"] is True
    snap["left"][:3, 3] = [1.5 * node.insertion.s.descent_resume_xy_tolerance_m, 0., -.02]
    snap["wrench_tcp"] = snap["left"].copy()
    snap["wrench"][:] = 0.
    node.insertion._resume(snap["left"], now[0], "recovering")
    node.transport.quiescent = False
    node._plan.reset_mock()
    advance(now, snap)
    node.tick()
    assert node.tracking_snapshot["recovery_waiting_for_goal_result"]

    snap["left"][0, 3] = .0005  # Reached the resume window while the action is active.
    advance(now, snap)
    node.tick()
    assert node.insertion.phase == "cancelling"
    node.transport.cancel.assert_called_once()
    node._plan.assert_not_called()


def test_late_cancel_rejection_keeps_insertion_fenced_until_original_result(monkeypatch):
    monkeypatch.setattr(action_module, "ActionClient", Mock())
    failures = Mock()
    stream = action_module.ActionStream(
        None, "/test", RLock(), failures, None, .15, .04,
        wait_on_cancel_rejection=module.PegInsertion.WAIT_ON_CANCEL_REJECTION,
    )
    token = (stream.epoch, stream.sequence)
    cancel_response = Future()
    handle = Mock()
    handle.cancel_goal_async.return_value = cancel_response
    stream.handles[token] = handle
    stream.cancel()
    cancel_response.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_REJECTED))
    failures.assert_not_called()
    assert stream.draining and not stream.quiescent
    assert not stream.submit([0.] * 7)

    result = Future()
    result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED, result=None))
    stream._finished(token, result)
    assert stream.quiescent and not stream.draining
    failures.assert_not_called()


def test_operator_stop_times_out_while_waiting_for_action_result(task):
    node, now, snap = loaded(task)
    node.transport.quiescent = False
    node.transport.draining = True
    node.transport.cancelled_at = now[0]
    assert node.stop(None, SimpleNamespace()).success
    assert node.state == "stopping"

    advance(now, snap, node.insertion_settings.stop_timeout_sec + .01)
    node.watchdog()
    assert node.state == "fault"
    assert not node.stop_confirmed
    assert "trajectory result did not arrive" in node.reason


def test_preview_subscribes_and_starts_without_ik_action(task):
    node,now,snap,publishers=task
    assert node.NODE_NAME=="peg_insertion"
    assert node.transport is None and node.planner is None
    advance(now,snap);node.tick()
    assert node.latest_target[2,3] < node.reference[2,3]
    np.testing.assert_allclose(node.latest_target[:2,3],node.reference[:2,3],atol=1e-12)
    assert node.insertion.phase=="inserting"
    assert node.control_status()["insertion"]["wrench_origin"]=="sensor"


def test_gravity_compensated_sensor_z_down_reaction_drives_then_pauses(task):
    node, now, snap, _ = task
    assert node.p["wrench_topic"] == "/kl6e/wrench_compensated"
    assert module.PegInsertion.DEFAULT_PARAMETERS["wrench_topic"] == node.p["wrench_topic"]
    # Right-handed mounting: sensor +Z points down, so upward contact is -sensor Z.
    snap["sensor"][:3, :3] = rotvec_to_matrix([np.pi, 0., 0.])
    drive_force = node.insertion.s.target_wrench[2]-node.insertion.s.error_deadband[2]-.1
    snap["wrench"][:] = [0., 0., -drive_force, 0., 0., 0.]
    advance(now, snap); node.tick()
    np.testing.assert_allclose(node.insertion.wrench, [0., 0., drive_force, 0., 0., 0.], atol=1e-12)
    assert node.insertion.phase == "inserting" and node.insertion.velocity[2] < 0.
    snap["wrench"][2] = -5.2
    advance(now, snap); node.tick()
    assert node.insertion.phase == "cancelling"
    np.testing.assert_array_equal(node.insertion.velocity, np.zeros(6))


def test_adapter_rotates_control_force_into_base_without_contact_gate(task):
    node,now,snap,*_=task
    snap["wrench"][:]=[2.,0.,0.,0.,0.,0.]
    for _ in range(5):advance(now,snap);node.tick()
    status=node.control_status()["insertion"]
    assert node.state=="running" and status["phase"]=="inserting"
    assert "contact_sensor_fx_n" not in status
    assert status["completion_force_frame"]=="base_link"
    np.testing.assert_allclose(status["sensor_wrench_base_N_Nm"],[0.,0.,2.,0.,0.,0.],atol=1e-12)
    assert node.insertion.velocity[2]<0.


def test_status_publishes_during_tracking_limit_and_feedback_recovery(task):
    node, now, snap = loaded(task)
    publishers = task[3]
    node.insertion.target[2, 3] = -node.insertion.s.max_tracking_lead_m
    advance(now, snap)
    node.tick()
    assert node.state == "running"
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    assert status["insertion"]["tracking_limited"] is True
    assert status["integration_paused"] is True
    held = node.insertion.target.copy()
    np.testing.assert_array_equal(node.insertion.velocity, np.zeros(6))

    snap["left"] = held.copy()
    snap["wrench_tcp"] = held.copy()
    advance(now, snap)
    node.tick()
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    assert status["state"] == "running"
    assert status["insertion"]["tracking_limited"] is False
    assert status["integration_paused"] is False
    assert node.insertion.target[2, 3] < held[2, 3]


def test_elapsed_integration_preserves_speed_at_thirty_hz(task):
    node, now, snap = loaded(task)
    beginning = node.insertion.target.copy()
    for _ in range(30):
        advance(now, snap, 1./30.)
        node.tick()
        assert node.state == "running", node.reason
    moved = beginning[2, 3]-node.insertion.target[2, 3]
    assert moved == pytest.approx(node.insertion.s.insert_speed_m_s, abs=1e-12)
    assert node.control_status()["insertion"]["integration_dt_sec"] == pytest.approx(1./30.)


@pytest.mark.parametrize("gap", [.12, .3, 1.])
def test_long_clock_gap_holds_until_new_force_joints_and_tf_without_catchup(task, gap):
    node, now, snap = loaded(task)
    held = node.insertion.target.copy()
    saved = node.insertion.correction_target.copy()
    steps = node.integration_steps
    node._plan.reset_mock()
    advance(now, snap, gap)
    node.tick()
    assert node.state == "running"
    np.testing.assert_array_equal(node.insertion.target, held)
    np.testing.assert_array_equal(node.insertion.velocity, np.zeros(6))
    np.testing.assert_array_equal(node.insertion.admittance_velocity, np.zeros(6))
    np.testing.assert_array_equal(node.insertion.correction_target, saved)
    assert node.integration_steps == steps and node.integration_paused
    status = node.control_status()["insertion"]
    assert status["integration_gap_waiting_for_feedback"]
    assert status["last_integration_gap_sec"] == pytest.approx(gap)
    assert status["integration_gap_count"] == 1
    node._plan.assert_not_called()

    # Repeating a still-fresh cached batch must not restart integration.
    now[0] += .02
    node.tick()
    np.testing.assert_array_equal(node.insertion.target, held)
    assert node.integration_steps == steps
    # Force alone, then force+joints alone, cannot bypass the TF recheck.
    now[0] += .02
    snap["force_stamp"] = int(now[0]*1e9)
    node.tick()
    assert node.integration_steps == steps
    now[0] += .02
    snap["joint_stamps"] = (int(now[0]*1e9),)*20
    node.tick()
    assert node.integration_steps == steps
    node._plan.assert_not_called()

    advance(now, snap)
    node.tick()
    assert node.state == "running"
    assert node.integration_steps == steps+1
    assert not node.control_status()["insertion"]["integration_gap_waiting_for_feedback"]
    assert node.integration_dt_sec == pytest.approx(.02)
    assert held[2, 3]-node.insertion.target[2, 3] == pytest.approx(.02*node.insertion.s.insert_speed_m_s)


@pytest.mark.parametrize("guard", ["stale", "axial", "torque", "lateral_travel"])
def test_safety_guards_remain_live_while_waiting_after_clock_gap(task, guard):
    node, now, snap = loaded(task)
    advance(now, snap, .12); node.tick()
    assert node.state == "running" and node._integration_gap_feedback is not None
    if guard == "stale":
        now[0] += .16
    else:
        advance(now, snap)
        if guard == "axial":
            snap["wrench"][0] = node.insertion.s.max_axial_force_n+1.
        elif guard == "torque":
            snap["wrench"][3] = node.insertion.s.max_sensor_torque_nm+1.
        else:
            snap["left"][0, 3] = node.insertion.s.max_lateral_m+.001
    node.tick()
    assert node.state == "fault"
    assert node._integration_gap_feedback is None
    np.testing.assert_array_equal(node.insertion.velocity, np.zeros(6))


def test_recovery_clock_gap_preserves_correction_goal_and_axial_hold(task):
    node, now, snap = loaded(task)
    snap["left"][0, 3] = .006
    snap["wrench"][:] = 0.
    node.insertion._resume(snap["left"], now[0], "recovering")
    node._reset_integration_clock()
    advance(now, snap); node.tick()
    assert node.insertion.phase == "recovering"
    held = node.insertion.target.copy()
    saved = node.insertion.correction_target.copy()
    advance(now, snap, .12); node.tick()
    assert node.state == "running" and node._integration_gap_feedback is not None
    np.testing.assert_array_equal(node.insertion.target, held)
    np.testing.assert_array_equal(node.insertion.correction_target, saved)
    advance(now, snap); node.tick()
    assert node.state == "running" and node.insertion.phase == "recovering"
    assert node._integration_gap_feedback is None
    assert held[0, 3]-node.insertion.target[0, 3] == pytest.approx(
        .02*node.insertion.s.lateral_speed_m_s)
    assert node.insertion.target[2, 3] == held[2, 3]
    np.testing.assert_array_equal(node.insertion.correction_target, saved)


def test_axial_contact_cancellation_takes_priority_over_clock_gap_wait(task):
    node, now, snap = loaded(task)
    advance(now, snap, .12); node.tick()
    node.transport.quiescent = False
    snap["wrench"][:] = [5.2, 0., 0., 0., 0., 0.]
    advance(now, snap); node.tick()
    assert node.state == "running" and node.insertion.phase == "cancelling"
    node.transport.cancel.assert_called_once()
    assert node._integration_gap_feedback is None


def test_cancellation_and_hold_time_are_not_integrated_after_resume(task):
    node, now, snap = loaded(task)
    node.transport.quiescent = False
    snap["wrench"][:] = [5.2, 0., 0., 0., 0., 0.]
    advance(now, snap); node.tick()
    assert node.insertion.phase == "cancelling" and node._last_integration_mono is None
    for _ in range(50):
        advance(now, snap); node.tick()
    node.transport.quiescent = True
    snap["wrench"][:] = 0.
    for _ in range(50):
        advance(now, snap); node.tick()
        if node.insertion.phase == "inserting":
            break
    assert node.insertion.phase == "inserting"
    before = node.insertion.target.copy()
    advance(now, snap); node.tick()
    assert node.state == "running"
    assert before[2, 3]-node.insertion.target[2, 3] == pytest.approx(.02*node.insertion.s.insert_speed_m_s)
    assert node.integration_dt_sec == pytest.approx(.02)


def test_draining_holds_targets_and_resets_elapsed_clock(task):
    node, now, snap = loaded(task)
    held = node.insertion.target.copy()
    node.transport.draining = True
    for _ in range(30):
        advance(now, snap); node.tick()
        np.testing.assert_array_equal(node.insertion.target, held)
        assert node._last_integration_mono is None
    node.transport.draining = False
    advance(now, snap); node.tick()
    assert node.state == "running"
    assert held[2, 3]-node.insertion.target[2, 3] == pytest.approx(.02*node.insertion.s.insert_speed_m_s)


def test_force_pause_cancels_once_fences_ready_plan_then_confirms_at_rest(task):
    node,now,snap=loaded(task)
    snap["left"][2,3]=-.04
    snap["wrench"][0]=5.2
    snap["wrench_tcp"]=snap["left"].copy()
    node.ready_plan={"generation":node.generation}
    generation=node.generation
    def cancelling():
        node.transport.quiescent=False;node.transport.draining=True
    node.transport.cancel.side_effect=cancelling
    advance(now,snap);node.tick()
    assert node.generation==generation+1 and node.ready_plan is None
    assert node.insertion.phase=="cancelling"
    assert node.last_output["suppress_planning"]
    node._plan.reset_mock()
    for _ in range(20):advance(now,snap);node.tick()
    assert node.insertion.phase=="cancelling" and node.state=="running"
    node.transport.cancel.assert_called_once()
    node._plan.assert_not_called()
    node.transport.quiescent=True;node.transport.draining=False
    for _ in range(180):advance(now,snap);node.tick()
    assert node.insertion.phase=="completed"
    held=node.latest_target.copy()
    snap["wrench"][0]=8.  # Completed fixed hold does not resume force tracking.
    for _ in range(20):advance(now,snap);node.tick()
    np.testing.assert_array_equal(node.latest_target,held)
    node._plan.assert_not_called()
    assert node.insertion.status()["completed"]


def test_pause_uses_base_fz_even_when_sensor_fx_is_zero(task):
    node,now,snap=loaded(task)
    snap["left"][2,3]=-.04
    snap["wrench_tcp"]=snap["left"].copy()
    snap["sensor"]=np.eye(4)
    snap["wrench"][:]=[0.,0.,5.2,0.,0.,0.]
    advance(now,snap);node.tick()
    assert node.state=="running" and node.insertion.phase=="cancelling"
    assert node.insertion.wrench[2]==pytest.approx(5.2)


def test_lateral_hysteresis_only_cancels_after_sustained_entry(task):
    node, now, snap = loaded(task)
    generation = node.generation
    for i in range(25):
        snap["wrench"][1] = .49 if i % 2 else .53  # Sensor Y equals base Y in this fixture.
        advance(now, snap); node.tick()
        assert node.insertion.phase == "inserting"
    node.transport.cancel.assert_not_called()
    assert node.generation == generation and node._plan.called
    snap["wrench"][1] = 1.2
    for _ in range(10):
        advance(now, snap); node.tick()
        assert node.insertion.phase == "inserting"
    node.transport.cancel.assert_not_called()
    # Breaking the condition clears the pending window without changing generations.
    snap["wrench"][1] = .53
    advance(now, snap); node.tick()
    assert node.generation == generation
    snap["wrench"][1] = 1.2
    node.transport.cancel.side_effect = lambda: setattr(node.transport, "quiescent", False)
    for _ in range(10):
        advance(now, snap); node.tick()
        assert node.insertion.phase == "inserting"
    for _ in range(5):
        advance(now, snap); node.tick()
        if node.insertion.phase == "cancelling":
            break
    assert node.insertion.phase == "cancelling" and node.state == "running"
    assert node.generation == generation+1 and node.ready_plan is None
    node.transport.cancel.assert_called_once()
    assert node.last_output["suppress_planning"]


def test_low_force_resumes_from_feedback_after_terminal_and_stable_hold(task):
    node,now,snap=loaded(task)
    snap["left"][2,3]=-.04
    snap["wrench_tcp"]=snap["left"].copy()
    snap["wrench"][0]=5.2
    node.ready_plan={"generation":node.generation}
    old_generation=node.generation
    advance(now,snap);node.tick()
    assert node.generation==old_generation+1 and node.ready_plan is None
    for _ in range(20):advance(now,snap);node.tick()
    assert node.insertion.phase=="verifying"
    node._plan.reset_mock()
    snap["wrench"][0]=4.5
    for _ in range(280):advance(now,snap);node.tick()
    assert node.state=="running" and node.insertion.phase=="verifying"
    node._plan.assert_not_called()
    node.publish_status()
    status=json.loads(task[3]["~/status"].publish.call_args.args[0].data)
    assert status["insertion"]["confirmation_elapsed_sec"]==0.
    snap["wrench"][0]=3.9
    advance(now,snap);node.tick()
    assert node.insertion.phase=="verifying"
    for _ in range(15):
        advance(now,snap);node.tick()
        if node.insertion.phase=="inserting":break
    assert node.insertion.phase=="inserting" and node.insertion.resume_count==1
    np.testing.assert_array_equal(node.insertion.target,snap["left"])
    advance(now,snap);node.tick()
    assert node.state=="running" and node.reference[2,3]==0.
    assert 0.<snap["left"][2,3]-node.insertion.target[2,3]<=.00004
    node._plan.assert_not_called()  # First step is below the 50 um holding gate.
    # The holding trigger may need more than two cycles at the configured speed.
    for _ in range(10):
        advance(now,snap);node.tick()
        if node._plan.called:
            break
    distance = snap["left"][2,3]-node.insertion.target[2,3]
    trigger = node.p["holding_position_tolerance_m"]
    assert trigger < distance <= trigger+node.insertion.s.insert_speed_m_s*.02
    node._plan.assert_called_once()


def test_blocked_contact_fences_downward_plans_then_keeps_alignment_planning(task):
    node, now, snap = loaded(task)
    snap["left"][2, 3] = -.02
    snap["wrench_tcp"] = snap["left"].copy()
    snap["wrench"][:] = [5., 0., 0., 0., -.2, 0.]
    node.ready_plan = {"generation": node.generation}
    old_generation = node.generation
    def cancel_old():
        node.transport.quiescent = False
        node.transport.draining = True
    node.transport.cancel.side_effect = cancel_old
    advance(now, snap); node.tick()
    assert node.insertion.stop_destination == "aligning"
    assert node.generation == old_generation+1 and node.ready_plan is None
    node._plan.reset_mock()
    for _ in range(10):
        advance(now, snap); node.tick()
    assert node.insertion.phase == "cancelling"
    node._plan.assert_not_called()
    node.transport.cancel.assert_called_once()
    node.transport.quiescent = True
    node.transport.draining = False
    for _ in range(35):
        advance(now, snap); node.tick()
    assert node.state == "running" and node.insertion.phase == "aligning"
    assert node.insertion.velocity[4] > 0.  # User's +Y sign for negative base Ty.
    assert node.latest_target[2, 3] == snap["left"][2, 3]
    assert node._plan.called
    assert not node.last_output["suppress_planning"]
    assert node.insertion.confirm_samples == 0
    node.publish_status()
    status = json.loads(task[3]["~/status"].publish.call_args.args[0].data)
    assert status["instance"]["status_schema_version"] == 3
    assert status["insertion"]["axial_hold_active"]


def test_completion_residual_disturbance_restarts_ik_after_stopped_hold(task):
    node, now, snap = loaded(task)
    snap["left"][2, 3] = -.04
    snap["wrench_tcp"] = snap["left"].copy()
    snap["wrench"][0] = 5.
    for _ in range(35):
        advance(now, snap); node.tick()
    assert node.insertion.phase == "verifying"
    node._plan.reset_mock()
    snap["wrench"][4] = -.2
    for _ in range(20):
        advance(now, snap); node.tick()
    assert node.state == "running" and node.insertion.phase == "aligning"
    assert node.insertion.confirm_since is None
    assert node._plan.called


def test_cached_feedback_cannot_finish_settling(task):
    node,now,snap=loaded(task)
    snap["left"][2,3]=-.04;snap["wrench_tcp"]=snap["left"].copy()
    snap["wrench"][0]=5.2
    advance(now,snap);node.tick()
    advance(now,snap);node.tick()
    assert node.insertion.phase=="settling"
    for _ in range(5):
        now[0] += .02
        node.tick()
    assert node.insertion.phase=="settling"


def test_stale_inputs_fault_even_with_legacy_timing_disabled(task):
    node,now,snap,*_=task
    assert not node.timing_limits_enabled
    now[0] += .2
    node.tick()
    assert node.state=="fault" and "requires fresh" in node.reason
    assert node.insertion.phase=="fault"


def test_snapshot_failure_cannot_leave_old_command_running_indefinitely(task):
    node,now,snap,*_=task
    node.last_force_received=(snap["force_stamp"],now[0])
    node.last_snapshot_mono=now[0]-.2
    node.watchdog()
    assert node.state=="fault" and "watchdog" in node.reason


@pytest.fixture
def delayed_force_tf(task):
    node, now, _, _ = task
    node.motion = True
    node.transport = SimpleNamespace(pending=None, draining=False, quiescent=True, cancel=Mock())
    node._plan = Mock()
    node._try_completed_plan = Mock()
    node.snapshot = Mock(side_effect=lambda: module.PegInsertion.snapshot(node))
    covered = [int(now[0]*1e9)]

    def lookup(parent, frame, point):
        stamp = point.nanoseconds or covered[0]
        if stamp > covered[0]:
            raise TransformException("requested force timestamp is ahead of TF")
        tf = TransformStamped()
        tf.header.stamp = Time(nanoseconds=stamp).to_msg()
        if frame == "sensor_frame":
            tf.transform.rotation.x = 1.  # Sensor +Z points down.
            tf.transform.rotation.w = 0.
        else:
            tf.transform.rotation.w = 1.
        return tf

    node.tf_buffer.lookup_transform.side_effect = lookup

    def feed():
        now[0] += .02
        stamp = Time(seconds=now[0]).to_msg()
        joints = JointState()
        joints.header.stamp = stamp
        joints.name = list(JOINTS)
        joints.position = [0.]*20
        node.on_joints(joints)
        force = WrenchStamped()
        force.header.stamp = stamp
        force.header.frame_id = "sensor_frame"
        force.wrench.force.z = -1.
        node.on_force(force)
        return force

    return node, now, covered, feed


def test_continuously_newer_force_does_not_starve_40ms_delayed_tf(delayed_force_tf):
    node, now, covered, feed = delayed_force_tf
    for _ in range(25):
        force = feed()
        stamp = force.header.stamp.sec*10**9+force.header.stamp.nanosec
        covered[0] = stamp-40_000_000
        node.tick()
        node.watchdog()
        assert node.state == "running", node.reason
    assert node.integration_steps >= 20 and node._plan.called
    selected = node.last_snapshot["force_stamp"]
    assert selected == covered[0] < node.force[0]
    np.testing.assert_allclose(node.insertion.wrench, [0., 0., 1., 0., 0., 0.], atol=1e-12)
    assert node.sample_timing["force_tf_alignment_lag_sec"] == pytest.approx(.04)
    acquisition_queries = [c.args[2].nanoseconds for c in
                           node.tf_buffer.lookup_transform.call_args_list
                           if c.args[1] == "sensor_frame" and c.args[2].nanoseconds]
    assert acquisition_queries and acquisition_queries[-1] == selected


def test_frozen_tf_still_faults_with_fresh_force_and_joints(delayed_force_tf):
    node, _, _, feed = delayed_force_tf
    for _ in range(12):
        feed()
        node.tick()
        node.watchdog()
        if node.state == "fault":
            break
    assert node.state == "fault" and "watchdog timeout" in node.reason
    assert "snapshot_age_sec=" in node.reason
    node._plan.assert_not_called()


def test_force_pairing_waits_for_tcp_lever_arm_tf_too(delayed_force_tf):
    node, _, covered, feed = delayed_force_tf
    for _ in range(6):
        feed()
    covered[0] = node.force[0]
    lookup = node.tf_buffer.lookup_transform.side_effect
    tcp_stamp = covered[0]-40_000_000

    def slow_tcp(parent, frame, point):
        if frame == "left_gripper_link":
            if point.nanoseconds > tcp_stamp:
                raise TransformException("TCP TF has not covered acquisition time")
            point = point if point.nanoseconds else Time(nanoseconds=tcp_stamp)
        return lookup(parent, frame, point)

    node.tf_buffer.lookup_transform.side_effect = slow_tcp
    snap = module.PegInsertion.snapshot(node)
    assert snap["force_stamp"] == tcp_stamp
    assert snap["joint_stamps"] == (tcp_stamp,)*20
    calls = node.tf_buffer.lookup_transform.call_args_list
    assert any(call.args[1] == "left_gripper_link" and
               call.args[2].nanoseconds == tcp_stamp for call in calls)


def test_tf_pairing_rejects_expired_force_even_with_legacy_timing_disabled(delayed_force_tf):
    node, now, covered, feed = delayed_force_tf
    feed()
    covered[0] = node.force[0]
    module.PegInsertion.snapshot(node)
    now[0] += .16
    with pytest.raises(ValueError, match="fresh|expired|age"):
        module.PegInsertion.snapshot(node)


def test_invalid_input_clears_force_pairing_history(delayed_force_tf):
    node, _, _, feed = delayed_force_tf
    feed()
    msg = feed()
    assert node.force_history
    msg.header.frame_id = "wrong_sensor_frame"
    node.on_force(msg)
    assert node.force is None and not node.force_history
    with pytest.raises(ValueError, match="valid.*wrench"):
        module.PegInsertion.snapshot(node)


def test_actual_sensor_load_guard_still_operates_when_completed(task):
    node,now,snap=loaded(task)
    node.insertion.phase="completed";node.insertion.target=np.eye(4)
    snap["wrench"][4]=2.1
    advance(now,snap);node.tick()
    assert node.state=="fault" and "torque" in node.reason


def test_stop_then_reset_clear_task_without_starting_new_motion(task):
    node,*_=task
    response=node.stop(None,SimpleNamespace())
    assert response.success and node.stop_confirmed
    assert node.insertion.phase=="stopped"
    response=node.reset(None,SimpleNamespace())
    assert response.success and node.insertion.phase=="idle"
    assert node.reference is None and node.state=="observing"


def test_start_rejects_old_free_admittance_process(task):
    node,*_=task
    node.stop(None,SimpleNamespace())
    node.motion=True
    node.get_node_names=Mock(return_value=["peg_insertion","x_axis_admittance"])
    result=node.start(None,SimpleNamespace())
    assert not result.success and "exit other" in result.message


def test_planner_checks_task_lateral_envelope_at_path_samples(task):
    node,*_=task
    planner=object.__new__(PegInsertionPlanner)
    planner._insertion_bounds=node.insertion
    pose=np.eye(4);pose[2,3]=-.02
    planner.validate_path_pose(pose,np.eye(4),None)
    pose[1,3]=node.insertion.s.max_lateral_m+.001
    with pytest.raises(ValueError,match="lateral travel"):
        planner.validate_path_pose(pose,np.eye(4),None)


@pytest.mark.parametrize("arguments,motion", [([],False),(["--preview"],False),(["--motion"],True),
    (["--ros-args","-p","enable_motion:=true"],False)])
def test_source_entry_defaults_preview_and_requires_explicit_motion(arguments,motion,monkeypatch):
    path=Path(__file__).resolve().parents[3]/"peg_insertion_demo.py"
    spec=importlib.util.spec_from_file_location("peg_entry",path)
    entry=importlib.util.module_from_spec(spec);spec.loader.exec_module(entry)
    runner=Mock();monkeypatch.setattr(module,"main",runner)
    assert entry.main(arguments)==0
    args=runner.call_args.kwargs["args"]
    assert args[-1]==f"enable_motion:={'true' if motion else 'false'}"
    assert "peg_insertion.yaml" in args[2]
