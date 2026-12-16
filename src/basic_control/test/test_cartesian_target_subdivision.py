"""Bounded pose subdivision keeps joint, path and model guards effective."""
from pathlib import Path
import sys
from unittest.mock import Mock

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from basic_control.cartesian_force_safety_core import (  # noqa: E402
    CartesianSafetyConfig, matrix_to_rotvec, rotvec_to_matrix,
)
from basic_control.cartesian_force_safety_ik import CartesianTcpPlanner  # noqa: E402
from basic_control.x_admittance_ik import JointSegmentLimitError, LeftTcpPlanner  # noqa: E402


@pytest.fixture
def planner():
    result = object.__new__(CartesianTcpPlanner)
    result.config = CartesianSafetyConfig(max_displacement_m=.05)
    result.p = {'ik_position_tolerance_m': .0005, 'ik_orientation_tolerance_rad': .005}
    return result


@pytest.mark.parametrize('limit_kind', ['step', 'speed'])
def test_subdivision_recomputes_pose_ik_until_joint_segment_is_valid(monkeypatch, planner, limit_kind):
    actual = np.eye(4)
    target = actual.copy()
    target[0, 3] = .02
    target[:3, :3] = rotvec_to_matrix([.04, -.02, .01])
    attempted = []

    def solve(self, snapshot, effective, reference, direction, diagnostics):
        attempted.append(effective.copy())
        step = effective[0, 3] * 15.
        diagnostics['max_joint_step_rad'] = step
        if step > .12:
            raise JointSegmentLimitError('IK joint step too large' if limit_kind == 'step'
                                         else 'joint segment speed limit')
        return np.full(7, step)

    monkeypatch.setattr(LeftTcpPlanner, '_validated_plan', solve)
    diagnostics = {'target_base_pose': target.tolist()}
    goal = planner._validated_plan({'left': actual}, target, actual, None, diagnostics)
    assert len(attempted) == 3
    np.testing.assert_allclose(goal, .075)
    np.testing.assert_allclose(matrix_to_rotvec(attempted[-1][:3, :3]), [.01, -.005, .0025])
    assert diagnostics['target_subdivision']['fraction'] == .25
    np.testing.assert_array_equal(diagnostics['requested_target_base_pose'], target)
    assert target[0, 3] == .02  # Caller-owned target and feedback are not modified.
    np.testing.assert_array_equal(actual, np.eye(4))


@pytest.mark.parametrize('error', ['robot self-collision', 'URDF FK and feedback TF disagree',
                                  'IK TCP target error', 'Jacobian near singularity',
                                  'Cartesian travel limit'])
def test_other_guards_are_not_retried_or_hidden(monkeypatch, planner, error):
    def solve(self, snapshot, effective, reference, direction, diagnostics):
        if effective[0, 3] > .015:
            raise JointSegmentLimitError('IK joint step too large')
        raise ValueError(error)
    monkeypatch.setattr(LeftTcpPlanner, '_validated_plan', solve)
    target = np.eye(4)
    target[0, 3] = .02
    with pytest.raises(ValueError, match=error):
        planner._validated_plan({'left': np.eye(4)}, target, np.eye(4), None, {})


def test_full_target_outside_workspace_cannot_be_hidden_by_subdivision(monkeypatch, planner):
    solve = Mock()
    monkeypatch.setattr(LeftTcpPlanner, '_validated_plan', solve)
    target = np.eye(4)
    target[0, 3] = .06
    with pytest.raises(ValueError, match='Cartesian travel limit'):
        planner._validated_plan({'left': np.eye(4)}, target, np.eye(4), None, {})
    solve.assert_not_called()


@pytest.mark.parametrize('distance,expected_attempts', [(.04, 6), (.0008, 1)])
def test_unreachable_request_has_bounded_retries_and_never_succeeds_as_noop(
        monkeypatch, planner, distance, expected_attempts):
    solve = Mock(side_effect=JointSegmentLimitError('IK joint step too large'))
    monkeypatch.setattr(LeftTcpPlanner, '_validated_plan', solve)
    target = np.eye(4)
    target[0, 3] = distance
    with pytest.raises(JointSegmentLimitError, match='no valid intermediate target'):
        planner._validated_plan({'left': np.eye(4)}, target, np.eye(4), None, {})
    assert solve.call_count == expected_attempts


def test_subdivision_uses_independent_holding_gate_for_small_targets(monkeypatch, planner):
    planner.p.update(ik_position_tolerance_m=.001, holding_position_tolerance_m=.0002,
                     holding_orientation_tolerance_rad=.0017453292519943296)
    attempted = []

    def solve(self, snapshot, target, reference, direction, diagnostics):
        attempted.append(target[0, 3])
        if len(attempted) == 1:
            raise JointSegmentLimitError('joint segment speed limit')
        diagnostics['max_joint_step_rad'] = .001
        return np.full(7, .001)

    monkeypatch.setattr(LeftTcpPlanner, '_validated_plan', solve)
    target = np.eye(4)
    target[0, 3] = .0008
    planner._validated_plan({'left': np.eye(4)}, target, np.eye(4), None, {})
    assert attempted == [.0008, .0004]
