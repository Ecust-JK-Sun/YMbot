"""Numerical IK regressions using the URDF; no ROS nodes or robot commands."""

import os
import logging
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

ca = pytest.importorskip("casadi")
pin = pytest.importorskip("pinocchio")
pytest.importorskip("pinocchio.casadi")
from ik_solver_pkg.robot_control.ymbot_ikf_waypoint_gripper import (  # noqa: E402
    YmbotArmIKWaypointGripper,
)
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from basic_control.admittance_node import DEFAULTS  # noqa: E402
from basic_control.cartesian_force_safety_core import CartesianSafetyConfig, rotvec_to_matrix  # noqa: E402
from basic_control.cartesian_force_safety_ik import CartesianTcpPlanner  # noqa: E402
from basic_control.x_admittance_core import angle_between  # noqa: E402


# Rounded feedback from the robot when diagnosing the small-angle gradient fault.
START = np.array([
    .125595, .430761, -.390398, -.910130, -.035473, .780125, -.177367,
    -.127608, -.426638, .380140, .930263, .038254, .751459, .181393,
    -.634589, 1.527749, .767662, .028475, 0., -.959984,
])


@pytest.fixture(scope="module")
def solver():
    with patch.dict(os.environ, {
        "YMBOT_IK_ENABLE_AXIS_TR": "0",
        "YMBOT_IK_TRANSLATION_WEIGHT": "5000.0",
        "YMBOT_IK_ROTATION_WEIGHT": "500.0",
        "YMBOT_IK_ROTATION_COST": "chordal",
        "YMBOT_IK_REGULARIZATION_WEIGHT": "0.0",
        "YMBOT_IK_SMOOTH_WEIGHT": "1.0",
        "YMBOT_IK_IPOPT_MAX_ITER": "50",
    }):
        result = YmbotArmIKWaypointGripper(START, Visualization=False)
    return result


def forward(solver, q):
    data = solver.reduced_robot.model.createData()
    pin.framesForwardKinematics(solver.reduced_robot.model, data, q)
    return [data.oMf[index].homogeneous.copy()
            for index in (solver.L_hand_id, solver.R_hand_id)]


@pytest.fixture(scope="module")
def objective(solver):
    cost = solver.rotation_cost
    return ca.Function(
        "rotation_objective_derivatives",
        [solver.var_q, solver.param_tf_l, solver.param_tf_r],
        [cost, ca.gradient(cost, solver.var_q), ca.hessian(cost, solver.var_q)[0]],
    ).expand()


@pytest.mark.parametrize("angle", [0., 1e-10, 6.2e-7, 1e-5, .003])
def test_rotation_objective_has_finite_gradient_and_hessian_at_small_angles(
        solver, objective, angle):
    q = solver.reduced_robot.data.q.copy()
    targets = forward(solver, q)
    axis = np.array([-.474, -.0154, .880])
    axis /= np.linalg.norm(axis)
    for target in targets:
        target[:3, :3] = pin.exp3(axis * angle) @ target[:3, :3]
    cost, gradient, hessian = objective(q, *targets)
    assert all(np.isfinite(np.asarray(value)).all() for value in (cost, gradient, hessian))
    assert float(cost) == pytest.approx(8. * np.sin(angle / 2.) ** 2, rel=1e-5, abs=1e-22)
    if angle == 0.:
        assert np.linalg.norm(gradient) < 1e-12
        assert np.linalg.norm(hessian) > 1.


@pytest.mark.parametrize("axis", range(6))
def test_micro_pose_targets_solve_while_right_arm_stays_at_feedback(solver, axis):
    q = solver.reduced_robot.data.q.copy()
    left, right = forward(solver, q)
    if axis < 3:
        left[axis, 3] += 1e-5
    else:
        rotation = np.zeros(3)
        rotation[axis - 3] = 1e-4
        left[:3, :3] = pin.exp3(rotation) @ left[:3, :3]
    solution, torque = solver.solve_ik(left, right, current_lr_arm_motor_q=START[:14])
    assert np.isfinite(solution).all() and np.isfinite(torque).all()
    assert np.max(np.abs(solution[:7] - START[:7])) > 1e-8
    np.testing.assert_allclose(solution[7:], START[7:14], atol=5e-6, rtol=0.)
    result_left, result_right = forward(solver, solver.init_data)
    for actual, target in ((result_left, left), (result_right, right)):
        assert np.linalg.norm(actual[:3, 3] - target[:3, 3]) < 2e-6
        assert np.linalg.norm(pin.log3(actual[:3, :3] @ target[:3, :3].T)) < 2e-5
    # Existing users of this diagnostic still receive two rotation vectors.
    assert solver.rotational_error(solver.init_data, left, right).shape == (6, 1)


@pytest.fixture(scope="module")
def full_planner(solver):
    parameters = {**DEFAULTS, "ik_position_tolerance_m": .0002,
                  "ik_orientation_tolerance_rad": .001}
    config = CartesianSafetyConfig(max_displacement_m=.003, max_orientation_displacement_rad=.01)
    node = SimpleNamespace(get_logger=lambda: logging.getLogger('numeric_ik_regression'))
    # Reuse the real numerical model from this module, avoiding duplicate model
    # expansion. FK, optimization and collision/path checks all remain real.
    with patch('ik_solver_pkg.robot_control.ymbot_ikf_waypoint_gripper.YmbotArmIKWaypointGripper',
               return_value=solver):
        return CartesianTcpPlanner(node, START, parameters, config)


def test_fixed_pair_reuse_matches_complete_checks_on_real_meshes(full_planner):
    checker = full_planner.checker
    rng = np.random.default_rng(20261108)
    cases = [START.copy()]
    for _ in range(60):
        q = START.copy()
        q[:14] += rng.normal(0., .8, 14)
        q[14:] += rng.normal(0., .03, 6)
        cases.append(np.clip(q, full_planner.model.lowerPositionLimit[full_planner.indices],
                             full_planner.model.upperPositionLimit[full_planner.indices]))
    original_flags = list(checker.robot.collision_data.activeCollisionPairs)
    outcomes = set()
    checker.begin_plan()
    try:
        for q in cases:
            expected = checker.original._perform_collision_check(q)
            assert checker._perform_collision_check(q) == expected
            outcomes.add(bool(expected))
            assert list(checker.robot.collision_data.activeCollisionPairs) == original_flags
    finally:
        checker.end_plan()
    assert checker.fixed_pairs and outcomes == {False, True}


@pytest.mark.parametrize("axis", range(6))
@pytest.mark.parametrize("body_delta", [-.0004, .0004])
def test_world_tcp_targets_remain_valid_when_locked_body_differs_from_feedback(
        full_planner, axis, body_delta):
    reference, _ = full_planner.forward(START)
    feedback = START.copy()
    feedback[14] += body_delta
    left, right = full_planner.forward(feedback)
    target = reference.copy()
    if axis < 3:
        target[axis, 3] += .0005
    else:
        rotation = np.zeros(3)
        rotation[axis - 3] = .0015
        target[:3, :3] = rotvec_to_matrix(rotation) @ target[:3, :3]
    snapshot = {'q': feedback, 'left': left, 'right': right}
    goal = full_planner.plan(snapshot, target, reference, None)
    np.testing.assert_array_equal(snapshot['q'], feedback)
    assert snapshot['q'][14] == START[14] + body_delta  # Actual feedback is preserved.
    commanded = feedback.copy()
    commanded[:7] = goal
    actual_left, actual_right = full_planner.forward(commanded)
    assert np.linalg.norm(actual_left[:3, 3] - target[:3, 3]) < .00002
    assert angle_between(actual_left[:3, :3], target[:3, :3]) < .001
    np.testing.assert_allclose(actual_right, right, atol=1e-12, rtol=0.)
    assert full_planner.last_diagnostics['outcome'] == 'validated'
    assert max(abs(v) for v in full_planner.last_diagnostics['locked_body_neck_delta_rad']) == pytest.approx(.0004)


def test_captured_millimetre_target_preserves_orientation_with_real_planner():
    """The former soft-cost solution passed position but missed orientation."""
    case = json.loads((Path(__file__).parent / 'data/ik_orientation_fault_20261108.json').read_text())
    q20 = np.array(case['feedback_q_rad'])
    parameters = {**DEFAULTS, 'trajectory_horizon_sec': .1,
                  'max_joint_step_rad': .25, 'max_joint_speed_rad_s': 3.75,
                  'ik_position_tolerance_m': .0002, 'ik_orientation_tolerance_rad': .001}
    config = CartesianSafetyConfig(max_displacement_m=.025, max_command_lead_m=.025,
                                   max_orientation_displacement_rad=.01)
    node = SimpleNamespace(get_logger=lambda: logging.getLogger('captured_ik_regression'))
    planner = CartesianTcpPlanner(node, q20, parameters, config)
    snapshot = {'q': q20, 'left': np.array(case['feedback_left_base_pose']),
                'right': np.array(case['right_target_base_pose'])}
    target = np.array(case['target_base_pose'])
    reference = np.array(case['reference_base_pose'])
    goal = planner.plan(snapshot, target, reference, None)
    commanded = q20.copy()
    commanded[:7] = goal
    left, right = planner.forward(commanded)
    assert np.linalg.norm(left[:3, 3] - target[:3, 3]) < .0002
    assert angle_between(left[:3, :3], target[:3, :3]) < .001
    np.testing.assert_allclose(right, snapshot['right'], atol=1e-12, rtol=0.)
    assert planner.last_diagnostics['outcome'] == 'validated'


def test_captured_large_joint_target_subdivides_and_preserves_all_path_guards():
    from basic_control.x_admittance_ik import JointSegmentLimitError, LeftTcpPlanner

    case = json.loads((Path(__file__).parent / 'data/ik_joint_step_fault_20261108.json').read_text())
    q20 = np.array(case['feedback_q_rad'])
    initial = q20.copy()
    initial[14:] -= case['locked_body_neck_delta_rad']
    parameters = {**DEFAULTS, 'trajectory_horizon_sec': .3,
                  'max_joint_step_rad': .12, 'max_joint_speed_rad_s': 1.,
                  'ik_position_tolerance_m': .0005, 'ik_orientation_tolerance_rad': .005}
    config = CartesianSafetyConfig(max_displacement_m=.05, max_command_lead_m=.025,
                                   max_orientation_displacement_rad=np.deg2rad(5.))
    node = SimpleNamespace(get_logger=lambda: logging.getLogger('captured_joint_step_regression'))
    planner = CartesianTcpPlanner(node, initial, parameters, config)
    snapshot = {'q': q20, 'left': np.array(case['feedback_left_base_pose']),
                'right': np.array(case['right_target_base_pose'])}
    target, reference = np.array(case['target_base_pose']), np.array(case['reference_base_pose'])
    original = {}
    with pytest.raises(JointSegmentLimitError, match='IK joint step too large'):
        LeftTcpPlanner._validated_plan(planner, snapshot, target, reference, None, original)
    assert original['max_joint_step_rad'] == pytest.approx(case['max_joint_step_rad'], abs=1e-8)
    goal = planner.plan(snapshot, target, reference, None)
    evidence = planner.last_diagnostics
    assert evidence['outcome'] == 'validated'
    assert evidence['target_subdivision']['fraction'] == .5
    assert np.max(np.abs(goal - q20[:7])) <= .12
    np.testing.assert_array_equal(evidence['requested_target_base_pose'], target)
    intermediate = np.array(evidence['target_base_pose'])
    np.testing.assert_allclose(intermediate[:3, 3], (target[:3, 3]+snapshot['left'][:3, 3])*.5)
    assert evidence['path_validation_duration_sec'] > 0.
    commanded = q20.copy()
    commanded[:7] = goal
    left, right = planner.forward(commanded)
    assert np.linalg.norm(left[:3, 3]-intermediate[:3, 3]) < .0005
    assert angle_between(left[:3, :3], intermediate[:3, :3]) < .005
    np.testing.assert_allclose(right, snapshot['right'], atol=.0005, rtol=0.)


@pytest.fixture(scope="module")
def response_planner():
    """Real model with the actual new response profile, without ROS context."""
    from dataclasses import fields
    import yaml
    path = Path(__file__).resolve().parents[1] / 'cfg/x_axis_admittance_real_test.yaml'
    parameters = {**DEFAULTS, **yaml.safe_load(path.read_text())['x_axis_admittance']['ros__parameters']}
    config = CartesianSafetyConfig(**{f.name: parameters[f.name] for f in fields(CartesianSafetyConfig)})
    node = SimpleNamespace(get_logger=lambda: logging.getLogger('response_profile_numeric'))
    return CartesianTcpPlanner(node, START, parameters, config)


@pytest.mark.parametrize('axis', range(6))
@pytest.mark.parametrize('sign', [-1., 1.])
def test_response_profile_resolves_targets_smaller_than_ik_acceptance_gate(
        response_planner, axis, sign):
    planner = response_planner
    left, right = planner.forward(START)
    snapshot = {'q': START.copy(), 'left': left, 'right': right}
    target = left.copy()
    if axis < 3:
        target[axis, 3] += sign * .0003
    else:
        rotation = np.zeros(3)
        rotation[axis - 3] = sign * .0025
        target[:3, :3] = rotvec_to_matrix(rotation) @ left[:3, :3]
    goal = planner.plan(snapshot, target, left, None)
    commanded = START.copy()
    commanded[:7] = goal
    actual, held = planner.forward(commanded)
    assert np.linalg.norm(actual[:3, 3] - target[:3, 3]) < planner.p['holding_position_tolerance_m']
    assert angle_between(actual[:3, :3], target[:3, :3]) < planner.p['holding_orientation_tolerance_rad']
    assert np.max(np.abs(goal - START[:7])) > 1e-8
    assert np.max(np.abs(goal - START[:7])) <= planner.p['max_joint_step_rad']
    assert np.max(np.abs(goal - START[:7])) / planner.p['trajectory_horizon_sec'] <= 1.
    np.testing.assert_allclose(held, right, atol=1e-12, rtol=0.)


@pytest.mark.parametrize('axis', range(3))
@pytest.mark.parametrize('sign', [-1., 1.])
def test_response_profile_keeps_small_step_direction_despite_accepted_fk_tf_bias(
        response_planner, axis, sign):
    planner = response_planner
    model_left, right = planner.forward(START)
    observed = model_left.copy()
    observed[:3, 3] += [.0005, -.0005, .0005]
    observed[:3, :3] = rotvec_to_matrix([.003, 0., 0.]) @ observed[:3, :3]
    snapshot = {'q': START.copy(), 'left': observed, 'right': right}
    desired = observed.copy()
    desired[axis, 3] += sign * .0003
    goal = planner.plan(snapshot, desired, observed, None)
    q = START.copy()
    q[:7] = goal
    actual_model, _ = planner.forward(q)
    expected_physical = observed @ np.linalg.inv(model_left) @ actual_model
    assert (expected_physical[axis, 3] - observed[axis, 3]) * sign > .0001
    assert np.linalg.norm(expected_physical[:3, 3] - desired[:3, 3]) < .0002
    assert angle_between(expected_physical[:3, :3], desired[:3, :3]) < .00174533
    np.testing.assert_allclose(planner.last_diagnostics['goal_left_feedback_aligned_pose'],
                               expected_physical, atol=1e-12)
