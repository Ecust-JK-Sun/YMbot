"""Unload cancellation/feedback hold regressions without robot interfaces."""

from dataclasses import replace
from types import SimpleNamespace
import threading
from unittest.mock import Mock

import numpy as np
import pytest

from test_cartesian_force_safety import preview, start, untimed  # noqa: F401
from test_cartesian_response_scheduling import advance
from basic_control.cartesian_force_safety_core import (
    CartesianForceSafetyController, rotvec_to_matrix,
)


def configured(preview, *, motion=True):
    node, now, snap, *_ = preview
    untimed(node)
    node.p.update(hold_on_release=True, integrate_while_planning=True, reuse_completed_plans=True)
    node.config = replace(node.config, force_stiffness=0., torque_stiffness=0.,
                          force_response_sign=1., torque_response_sign=1.,
                          force_threshold_n=(.5,) * 3, torque_threshold_nm=(.2,) * 3,
                          force_limits_n=(50.,) * 3, torque_limits_nm=(1.,) * 3,
                          max_command_lead_m=.01, max_displacement_m=.02)
    node.core = CartesianForceSafetyController(node.config, dt=.02)
    start(node)
    node.motion = motion
    if motion:
        node.transport = SimpleNamespace(pending=None, draining=False, quiescent=True, sent=0,
                                          cancel=Mock(), submit=Mock(return_value=True))

        def cancel():
            node.transport.draining = True
            node.transport.quiescent = False

        node.transport.cancel.side_effect = cancel
    node._plan = Mock()
    return node, now, snap


def load(node, now, snap, wrench=None):
    snap["wrench"][:] = [2., 0., 0., 0., 0., 0.] if wrench is None else wrench
    advance(now, snap)
    node.tick()
    assert node.release_phase == "tracking" and node.state == "running"


def release(node, now, snap):
    snap["wrench"][:] = 0.
    for _ in range(5):
        advance(now, snap)
        node.tick()
        if node.release_phase == "cancelling":
            break
    assert node.release_phase == "cancelling"


def settle(node, now, snap):
    if node.motion:
        node.transport.pending = None
        node.transport.draining = False
        node.transport.quiescent = True
    for _ in range(20):
        advance(now, snap)
        node.tick()
        if node.release_phase == "holding":
            break
    assert node.state == "running" and node.release_phase == "holding"


def test_real_profile_enables_hold_but_legacy_default_retains_spring_mode(preview):
    from pathlib import Path
    import yaml
    from basic_control.cartesian_force_safety import CartesianForceSafety

    profile = yaml.safe_load((Path(__file__).resolve().parents[1] /
                             "cfg/x_axis_admittance_real_test.yaml").read_text())
    assert profile["x_axis_admittance"]["ros__parameters"]["hold_on_release"] is True
    assert CartesianForceSafety.DEFAULT_PARAMETERS["hold_on_release"] is False


def test_unloaded_start_does_not_chase_submillimeter_feedback_noise(preview):
    node, now, snap = configured(preview)
    snap["left"][0, 3] = .00055  # Reproduce the recorded 0.55 mm residual.
    for _ in range(30):
        advance(now, snap)
        node.tick()
    assert node.state == "running" and node.release_phase == "holding"
    assert node.tracking_snapshot["position_error_m"] == pytest.approx(.00055)
    assert not node.tracking_snapshot["motion_required"]
    node._plan.assert_not_called()
    node.transport.submit.assert_not_called()
    node.transport.cancel.assert_not_called()


def test_release_clears_velocity_drops_result_and_requests_cancel_once(preview):
    node, now, snap = configured(preview)
    load(node, now, snap)
    node.core.offset[:3] = [.008, -.002, 0.]
    node.core.velocity[:3] = [.01, -.005, 0.]
    snap["left"][:3, 3] = [.001, -.001, 0.]
    node.ready_plan = {"generation": node.generation, "completed_mono": now[0],
                       "snapshot": node.snapshot(), "target": node.reference.copy(),
                       "goal": np.full(7, .001)}
    node.transport.pending = ("awaiting_acceptance",)
    old_generation = node.generation
    release(node, now, snap)
    assert node.generation == old_generation + 1
    assert node.ready_plan is None and node.release_count == 1
    np.testing.assert_array_equal(node.core.velocity, np.zeros(6))
    np.testing.assert_allclose(node.latest_target, snap["left"])
    node._plan.reset_mock()
    for _ in range(30):
        advance(now, snap)
        node.tick()
    assert node.release_phase == "cancelling"
    node.transport.cancel.assert_called_once()
    node._plan.assert_not_called()
    node.transport.submit.assert_not_called()


def test_repeated_stale_or_interrupted_force_does_not_confirm_unload(preview):
    node, now, snap = configured(preview)
    load(node, now, snap)
    snap["wrench"][:] = 0.
    advance(now, snap)
    node.tick()
    first_count = node.release_quiet_samples
    # No new force stamp: elapsed wall time is not evidence of release.
    for _ in range(8):
        now[0] += .02
        node.tick()
    assert node.release_quiet_samples == first_count and node.release_count == 0
    # After a gap, fresh data must begin a complete new confirmation window.
    snap["force_stamp"] = int(now[0] * 1e9)
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    node.tick()
    assert node.release_quiet_samples == 1 and node.release_count == 0
    # A stamp that advanced but is still old cannot authorize stopping/resume.
    snap["force_stamp"] += 1
    now[0] += .5
    node.tick()
    assert node.release_quiet_samples == 0 and node.release_phase == "tracking"
    node.transport.cancel.assert_not_called()


def test_confirmation_requires_wall_time_and_all_six_axes_quiet(preview):
    node, now, snap = configured(preview)
    load(node, now, snap)
    snap["wrench"][:] = 0.
    for _ in range(4):
        advance(now, snap, .005)
        node.tick()
    assert node.release_quiet_samples == 4 and node.release_count == 0
    # A residual torque keeps the system tracking; no force-only release.
    snap["wrench"][4] = .3
    advance(now, snap)
    node.tick()
    assert node.release_phase == "tracking" and node.release_quiet_samples == 0
    release(node, now, snap)
    assert node.release_count == 1


def test_debounce_hysteresis_does_not_cancel_loaded_tracking_holding(preview):
    node, now, snap = configured(preview)
    load(node, now, snap)
    node.core.velocity.fill(0.)
    # Between release 0.6 N and activation 0.8 N: do not confirm unload.
    snap["wrench"][:] = [.7, 0., 0., 0., 0., 0.]
    for _ in range(20):
        snap["left"][:3, 3] = node.core.offset[:3]
        advance(now, snap)
        node.tick()
    assert node.release_phase == "tracking" and node.release_count == 0
    node.transport.cancel.assert_not_called()


def test_cancel_completion_requires_terminal_goal_and_fresh_settled_feedback(preview):
    node, now, snap = configured(preview)
    load(node, now, snap)
    release(node, now, snap)
    snap["wrench"][0] = 2.  # Repress while cancellation is pending.
    node._plan.reset_mock()
    for _ in range(15):
        advance(now, snap)
        node.tick()
    assert node.release_phase == "cancelling"
    node._plan.assert_not_called()
    # Transport may have no pending cancel RPC but must still have terminal results.
    node.transport.draining = False
    node.transport.quiescent = False
    advance(now, snap)
    node.tick()
    assert node.release_phase == "cancelling"
    node.transport.quiescent = True
    advance(now, snap)
    node.tick()
    assert node.release_phase == "settling"
    # Reusing the same joint feedback cannot prove settling.
    for _ in range(15):
        now[0] += .02
        node.tick()
    assert node.release_phase == "settling"
    # A movement resets the stable-feedback interval.
    snap["q"][3] += .001
    snap["left"][0, 3] = .001
    snap["force_stamp"] = int(now[0] * 1e9)
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    advance(now, snap)
    node.tick()
    assert node.release_phase == "settling"
    for _ in range(5):
        advance(now, snap)
        node.tick()
    assert node.release_phase == "settling"
    settle(node, now, snap)
    np.testing.assert_allclose(node.latest_target, snap["left"])
    node._plan.assert_not_called()
    # Only a later fresh, complete batch may resume the held pose.
    advance(now, snap)
    node.tick()
    assert node.release_phase == "tracking"


@pytest.mark.parametrize("axis", range(6))
@pytest.mark.parametrize("sign", [-1., 1.])
def test_settled_hold_and_repress_resume_from_feedback_without_return_home(preview, axis, sign):
    node, now, snap = configured(preview)
    startup = node.reference.copy()
    load(node, now, snap)
    release(node, now, snap)
    snap["left"][:3, 3] = [.003, -.002, .001]
    snap["left"][:3, :3] = rotvec_to_matrix([.002, -.003, .001])
    settle(node, now, snap)
    held = node.latest_target.copy()
    offset = node.core.offset.copy()
    node._plan.reset_mock()
    for _ in range(30):
        snap["left"][2, 3] = held[2, 3] + .0003
        advance(now, snap)
        node.tick()
        np.testing.assert_array_equal(node.latest_target, held)
        np.testing.assert_array_equal(node.core.offset, offset)
        np.testing.assert_array_equal(node.core.velocity, np.zeros(6))
    node._plan.assert_not_called()
    np.testing.assert_array_equal(node.reference, startup)
    before = snap["left"].copy()
    wrench = np.zeros(6)
    wrench[axis] = sign * (2. if axis < 3 else .4)
    # wrench_tcp and sensor at the same origin: isolate signed per-axis behavior.
    load(node, now, snap, wrench)
    target = node.latest_target
    if axis < 3:
        assert sign * (target[axis, 3] - before[axis, 3]) > 0.
        assert np.linalg.norm(target[:3, 3] - before[:3, 3]) <= node.config.max_speed_m_s * .02 + 1e-12
    else:
        from basic_control.cartesian_force_safety_core import matrix_to_rotvec
        delta = matrix_to_rotvec(target[:3, :3] @ before[:3, :3].T)
        assert sign * delta[axis - 3] > 0.
    np.testing.assert_array_equal(node.reference, startup)


@pytest.mark.parametrize("fail_worker", [False, True])
def test_ik_finishing_after_release_cannot_send_or_fault_new_generation(preview, fail_worker):
    node, now, snap = configured(preview)
    load(node, now, snap)
    # Use the real worker scheduling implementation for the delayed old IK.
    from basic_control.admittance_node import AdmittanceNode
    node._plan = AdmittanceNode._plan.__get__(node)
    entered, finish = threading.Event(), threading.Event()

    def plan(*args):
        entered.set()
        assert finish.wait(3.)
        if fail_worker:
            raise ValueError("old IK failure after unload")
        return np.full(7, .001)

    node.planner = SimpleNamespace(plan=plan, last_diagnostics={})
    target = node.reference.copy()
    target[0, 3] += .001
    node._plan(node.snapshot(), target, node.generation)
    assert entered.wait(1.)
    try:
        release(node, now, snap)
        finish.set()
        node.worker.join(timeout=2.)
        assert not node.worker.is_alive() and node.ready_plan is None
        assert node.state == "running"
        node.transport.submit.assert_not_called()
    finally:
        finish.set()
        node.worker.join(timeout=2.)


@pytest.mark.parametrize("phase", ["holding", "cancelling", "settling"])
@pytest.mark.parametrize("failure", ["sensor_load", "tcp_load", "workspace", "separation", "fixed_joints"])
def test_release_phases_preserve_load_workspace_separation_and_session_guards(preview, phase, failure):
    node, now, snap = configured(preview)
    if phase != "holding":
        load(node, now, snap)
        release(node, now, snap)
    if phase == "settling":
        node.transport.draining = False
        node.transport.quiescent = True
        advance(now, snap)
        node.tick()
    if failure == "sensor_load":
        snap["wrench"][0] = 50.
    elif failure == "tcp_load":
        snap["wrench"][0] = 20.
        snap["wrench_tcp"][2, 3] = .1
    elif failure == "workspace":
        snap["left"][0, 3] = .021
    elif failure == "separation":
        snap["left"][0, 3] = .011
    else:
        snap["q"][7] = .1
    advance(now, snap)
    node.tick()
    assert node.state == "fault"
    node.transport.submit.assert_not_called()


def test_virtual_preview_uses_same_release_hold_without_action_client(preview):
    node, now, snap = configured(preview, motion=False)
    load(node, now, snap)
    release(node, now, snap)
    settle(node, now, snap)
    target = node.latest_target.copy()
    for _ in range(20):
        advance(now, snap)
        node.tick()
    np.testing.assert_array_equal(node.latest_target, target)
    assert node.transport is None and node.release_count == 1


@pytest.mark.parametrize("phase", ["holding", "settling"])
def test_feedback_capture_cannot_hide_a_separation_violation(preview, phase):
    node, now, snap = configured(preview)
    if phase == "settling":
        load(node, now, snap)
        release(node, now, snap)
        node.transport.draining = False
        node.transport.quiescent = True
        for _ in range(8):
            advance(now, snap)
            node.tick()
        assert node.release_phase == "settling"
    snap["left"][0, 3] = .011  # Inside workspace, outside 10 mm separation.
    snap["wrench"][0] = 2.
    advance(now, snap)
    node.tick()
    assert node.state == "fault" and "separation exceeded" in node.reason


def test_long_feedback_gap_restarts_settling_window(preview):
    node, now, snap = configured(preview)
    load(node, now, snap)
    release(node, now, snap)
    node.transport.draining = False
    node.transport.quiescent = True
    for _ in range(7):
        advance(now, snap)
        node.tick()
    assert node.release_phase == "settling"
    advance(now, snap, .3)
    node.tick()
    assert node.release_phase == "settling" and node.release_settle_since == now[0]
    for _ in range(5):
        advance(now, snap)
        node.tick()
    assert node.release_phase == "settling"
    settle(node, now, snap)


def test_force_without_new_fresh_joint_feedback_does_not_resume(preview):
    node, now, snap = configured(preview)
    snap["wrench"][0] = 2.
    now[0] += .02
    snap["force_stamp"] += 20_000_000
    node.tick()
    assert node.release_phase == "holding"
    now[0] += .5
    snap["force_stamp"] = int(now[0] * 1e9)
    node.tick()
    assert node.release_phase == "holding"
    load(node, now, snap)


def test_resume_outside_correction_cap_fails_without_clipping_back_toward_start(preview):
    node, now, snap = configured(preview)
    # Remain inside workspace and command separation, but outside the original
    # per-axis correction envelope. Do not silently move back toward the start.
    node.release_pose[0, 3] = .011
    snap["left"][0, 3] = .011
    snap["wrench"][0] = 2.
    advance(now, snap)
    node.tick()
    assert node.state == "fault" and "per-axis correction envelope" in node.reason
    node._plan.assert_not_called()
    node.transport.submit.assert_not_called()


@pytest.mark.parametrize("changes,error", [
    ({"release_min_samples":1}, "release_min_samples"),
    ({"release_threshold_ratio":1.}, "release_threshold_ratio"),
    ({"release_confirm_sec":0.}, "release_confirm_sec"),
    ({"use_target_topic":True}, "use_target_topic=false"),
])
def test_invalid_release_settings_are_rejected(preview, changes, error):
    node, _, _ = configured(preview)
    node.motion = False
    node.p.update(changes)
    with pytest.raises(ValueError, match=error):
        node._validate_parameters()
