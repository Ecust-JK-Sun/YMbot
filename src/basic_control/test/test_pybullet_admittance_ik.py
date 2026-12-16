"""Real PyBullet/URDF regressions without a ROS context or command endpoints."""

from dataclasses import fields
import logging
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from basic_control.cartesian_force_safety import CartesianForceSafety
from basic_control.cartesian_force_safety_core import CartesianSafetyConfig, rotvec_to_matrix
from basic_control.cartesian_force_safety_ik import CartesianTcpPlanner
from basic_control.x_admittance_core import angle_between


START = np.array([
    .125595, .430761, -.390398, -.910130, -.035473, .780125, -.177367,
    -.127608, -.426638, .380140, .930263, .038254, .751459, .181393,
    -.634589, 1.527749, .767662, .028475, 0., -.959984,
])


@pytest.fixture(scope="module")
def planner():
    profile = Path(__file__).resolve().parents[1]/"cfg/x_axis_admittance_real_test.yaml"
    parameters = dict(CartesianForceSafety.DEFAULT_PARAMETERS)
    parameters.update(yaml.safe_load(profile.read_text())["x_axis_admittance"]["ros__parameters"])
    config = CartesianSafetyConfig(**{
        f.name: parameters.get(f.name, getattr(CartesianSafetyConfig(), f.name))
        for f in fields(CartesianSafetyConfig)})
    # Exercise the optional backend independently of the active hardware profile.
    parameters.update(ik_backend='pybullet', collision_check_enabled=False)
    result = CartesianTcpPlanner(
        SimpleNamespace(get_logger=lambda: logging.getLogger('pybullet_test')), START, parameters, config)
    yield result
    result.close()


@pytest.mark.parametrize('axis', range(6))
@pytest.mark.parametrize('sign', [-1., 1.])
def test_small_six_axis_targets_preserve_tcp_frame_and_other_joints(planner, axis, sign):
    feedback = START.copy()
    feedback[14] += .0004  # Actual body feedback differs from the initialized solver.
    left, right = planner.forward(feedback)
    target = left.copy()
    if axis < 3:
        target[axis, 3] += sign*.0005
    else:
        dr = np.zeros(3)
        dr[axis-3] = sign*.003
        target[:3, :3] = rotvec_to_matrix(dr) @ target[:3, :3]
    snapshot = dict(q=feedback, left=left, right=right)
    goal = planner.plan(snapshot, target, left, None)
    commanded = feedback.copy()
    commanded[:7] = goal
    actual_left, actual_right = planner.forward(commanded)
    assert np.linalg.norm(actual_left[:3, 3]-target[:3, 3]) < .0002
    assert angle_between(actual_left[:3, :3], target[:3, :3]) < .00174533
    np.testing.assert_allclose(actual_right, right, atol=1e-12)
    np.testing.assert_array_equal(snapshot['q'], feedback)
    assert np.max(np.abs(goal-feedback[:7])) > 1e-6
    d = planner.last_diagnostics
    assert d['ik_backend'] == 'pybullet'
    assert d['ik_solver_duration_sec'] > 0
    assert d['collision_check_enabled'] is False


def test_disabled_collision_geometry_is_never_built_or_checked(planner, monkeypatch):
    assert planner.checker.status()['enabled'] is False
    assert not hasattr(planner.checker, 'robot')
    def forbidden(*args):
        raise AssertionError('collision query performed while disabled')
    monkeypatch.setattr(planner.checker, '_perform_collision_check', forbidden)
    left, right = planner.forward(START)
    target = left.copy()
    target[1, 3] += .0005
    planner.plan(dict(q=START.copy(), left=left, right=right), target, left, None)


def test_new_backend_keeps_original_model_consistency_guard(planner):
    left, right = planner.forward(START)
    measured = left.copy()
    measured[0, 3] += .002
    with pytest.raises(ValueError, match='URDF FK and feedback TF disagree'):
        planner.plan(dict(q=START.copy(), left=measured, right=right), measured, measured, None)


def test_every_native_ik_attempt_reports_a_timing_event(planner):
    events = []
    planner.timing_callback = events.append
    try:
        left, right = planner.forward(START)
        target = left.copy()
        target[0, 3] += .0005
        planner.plan(dict(q=START.copy(), left=left, right=right), target, left, None)
        assert events and all(event['stage'] == 'ik' for event in events)
        assert all(event['duration_sec'] > 0 and event['solver_ms'] > 0 for event in events)
        assert all(event['outcome'] == 'solved' for event in events)
    finally:
        planner.timing_callback = None


def test_failed_native_call_still_reports_timing_and_preserves_failure(planner, monkeypatch):
    from basic_control.pybullet_control import p
    events = []
    def fail(*args, **kwargs):
        raise RuntimeError('synthetic native IK error')
    monkeypatch.setattr(p, 'calculateInverseKinematics', fail)
    planner.timing_callback = events.append
    try:
        left, right = planner.forward(START)
        target = left.copy()
        target[0, 3] += .0005
        with pytest.raises(RuntimeError, match='synthetic native IK error'):
            planner.plan(dict(q=START.copy(), left=left, right=right), target, left, None)
        assert len(events) == 1 and events[0]['outcome'] == 'failed'
        assert events[0]['solver_ms'] > 0
    finally:
        planner.timing_callback = None
