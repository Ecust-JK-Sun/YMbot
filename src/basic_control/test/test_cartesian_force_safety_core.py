"""Physical frame, correction and latched-stop contracts without robot I/O."""

from dataclasses import fields, replace
from pathlib import Path
import math
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from basic_control.cartesian_force_safety_core import (  # noqa: E402
    CartesianForceSafetyController, CartesianSafetyConfig, matrix_to_quaternion,
    matrix_to_rotvec, pose_matrix, rotvec_to_matrix,
)
from basic_control.x_admittance_core import rotation_xyzw  # noqa: E402


@pytest.mark.parametrize("angle", [0., 1e-10, .5, math.pi - 1e-9, math.pi, math.pi + .1])
@pytest.mark.parametrize("axis", [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.], [1., -2., 3.]])
def test_pose_conversions_preserve_orientation_including_pi(angle, axis):
    axis = np.asarray(axis) / np.linalg.norm(axis)
    rotation = rotvec_to_matrix(axis * angle)
    np.testing.assert_allclose(rotvec_to_matrix(matrix_to_rotvec(rotation)), rotation, atol=1e-9)
    np.testing.assert_allclose(rotation_xyzw(matrix_to_quaternion(rotation)), rotation, atol=1e-9)


def test_below_threshold_passes_nominal_target_and_preserves_extra_fields():
    controller = CartesianForceSafetyController()
    target = np.array([.2, .1, .3, .1, -.2, .3, .75])
    result, stopped, correction, _ = controller.correct_target(
        np.zeros(6), target, [.5, -.5, .5, .02, -.02, .02], np.eye(4))
    np.testing.assert_allclose(result, target, atol=1e-12)
    np.testing.assert_array_equal(correction, np.zeros(6))
    assert not stopped


@pytest.mark.parametrize("axis", range(6))
@pytest.mark.parametrize("sign", [-1., 1.])
def test_each_signed_axis_corrects_with_limits_and_returns_to_nominal_after_release(axis, sign):
    controller = CartesianForceSafetyController()
    wrench = np.zeros(6)
    wrench[axis] = sign * (4. if axis < 3 else .4)
    current = np.eye(4)
    for _ in range(200):
        current, stopped, correction, _ = controller.correct_target(current, np.eye(4), wrench, np.eye(4))
        assert not stopped
        assert np.all(np.abs(correction) <= controller.max_correction)
        assert np.all(np.abs(controller.velocity) <= controller.max_vel)
    assert correction[axis] * sign < 0.
    np.testing.assert_array_equal(np.delete(correction, axis), np.zeros(5))
    for _ in range(1500):
        current, _, correction, _ = controller.correct_target(current, np.eye(4), np.zeros(6), np.eye(4))
    np.testing.assert_array_equal(correction, np.zeros(6))
    np.testing.assert_array_equal(current, np.eye(4))


def test_tf_rotation_and_signed_lever_arm_replace_sensor_axis_presets():
    controller = CartesianForceSafetyController()
    sensor = np.eye(4)
    sensor[:3, :3] = rotvec_to_matrix([0., 0., math.pi / 2])
    sensor[:3, 3] = [.1, 0., 0.]
    tcp = np.eye(4)
    tcp[:3, :3] = rotvec_to_matrix([.5, .2, -.4])
    wrench = controller._wrench_in_base([1., 0., 0., 0., 0., 0.], tcp, sensor)
    np.testing.assert_allclose(wrench, [0., 1., 0., 0., 0., .1], atol=1e-12)
    # A wrench caused solely by a TCP force loses its sensor-origin moment.
    tcp = np.eye(4)
    tcp[2, 3] = .1
    wrench = controller._wrench_in_base([1., 0., 0., 0., .1, 0.], tcp, np.eye(4))
    np.testing.assert_allclose(wrench, [1., 0., 0., 0., 0., 0.], atol=1e-12)


def test_rotation_correction_composes_in_base_instead_of_adding_pose_vectors():
    controller = CartesianForceSafetyController()
    target = pose_matrix([.1, .2, .3, .4, -.3, .2])
    result, _, correction, _ = controller.correct_target(
        target, target, [0., 0., 0., .5, 0., 0.], target)
    np.testing.assert_allclose(result[:3, :3], rotvec_to_matrix(correction[3:]) @ target[:3, :3])


def test_hard_stop_holds_exact_feedback_discards_offset_and_stays_latched():
    config = CartesianSafetyConfig(force_limits_n=(10.,) * 3, torque_limits_nm=(1.,) * 3)
    controller = CartesianForceSafetyController(config)
    current = pose_matrix([.1, .2, .3, .2, -.1, .3])
    controller.correct_target(current, current, [4., 0., 0., 0., 0., 0.], current)
    assert np.any(controller.offset)
    target = pose_matrix([.2, .1, .4, -.3, .1, .4])
    result, stopped, correction, _ = controller.correct_target(
        current, target, [10., 0., 0., 0., 0., 0.], current)
    np.testing.assert_array_equal(result, current)
    np.testing.assert_array_equal(correction, np.zeros(6))
    np.testing.assert_array_equal(controller.velocity, np.zeros(6))
    assert stopped and controller.state == "fault"
    result, stopped, _, _ = controller.correct_target(current, target, np.zeros(6), current)
    assert stopped
    np.testing.assert_array_equal(result, current)
    controller.reset()
    assert not controller.correct_target(current, target, np.zeros(6), current)[1]


def test_transferred_tcp_torque_can_trip_even_when_sensor_torque_is_zero():
    controller = CartesianForceSafetyController(CartesianSafetyConfig(
        force_limits_n=(10.,) * 3, torque_limits_nm=(1.,) * 3))
    tcp = np.eye(4)
    tcp[2, 3] = .3
    result, stopped, _, wrench = controller.correct_target(
        tcp, np.eye(4), [5., 0., 0., 0., 0., 0.], np.eye(4))
    assert stopped and abs(wrench[4]) == pytest.approx(1.5)
    np.testing.assert_array_equal(result, tcp)


@pytest.mark.parametrize("wrench,dt", [
    ([1., 2., 3.], .02), ([float("nan"), 0., 0., 0., 0., 0.], .02),
    ([0.] * 6, 0.), ([0.] * 6, -.02), ([0.] * 6, .2), ([0.] * 6, float("nan")),
])
def test_invalid_input_or_dt_latches_fault_without_padding_missing_torque(wrench, dt):
    controller = CartesianForceSafetyController()
    controller.update([4., 0., 0., 0., 0., 0.], np.eye(4), np.eye(4))
    with pytest.raises(ValueError):
        controller.update(wrench, np.eye(4), np.eye(4), dt)
    assert controller.state == "fault"
    np.testing.assert_array_equal(controller.velocity, np.zeros(6))


def test_saturation_discards_outward_velocity_and_unloads_without_windup():
    controller = CartesianForceSafetyController(replace(CartesianSafetyConfig(), max_correction_m=1e-5))
    controller.update([4., 0., 0., 0., 0., 0.], np.eye(4), np.eye(4))
    assert controller.offset[0] == -1e-5 and controller.velocity[0] == 0.
    controller.update(np.zeros(6), np.eye(4), np.eye(4))
    assert controller.velocity[0] > 0. and controller.offset[0] > -1e-5


def test_positive_response_is_configurable_and_high_damping_stays_finite():
    controller = CartesianForceSafetyController(replace(
        CartesianSafetyConfig(), force_response_sign=1., force_damping=1e6, force_stiffness=1e6))
    correction, stopped, _ = controller.update([4., 0., 0., 0., 0., 0.], np.eye(4), np.eye(4))
    assert correction[0] > 0. and not stopped and np.isfinite(correction).all()


def test_real_profile_yields_to_captured_press_with_limits_and_unloads():
    profile = Path(__file__).resolve().parents[1] / "cfg/x_axis_admittance_real_test.yaml"
    parameters = yaml.safe_load(profile.read_text())["x_axis_admittance"]["ros__parameters"]
    config = CartesianSafetyConfig(**{field.name: parameters[field.name]
                                     for field in fields(CartesianSafetyConfig)})
    controller = CartesianForceSafetyController(config, dt=1. / parameters["rate_hz"])
    controller.start(np.zeros(3), np.eye(3), np.eye(3), np.zeros(6))
    # Fault frame, already expressed at the TCP in base axes. Identity transforms
    # isolate the response from the separately tested sensor/lever-arm conversion.
    wrench = np.array([-.10684597089774824, .8063599586104645, -1.4099597513632471,
                       -.022240979010714493, -.11060364458991087, -.08396032897402411])
    for _ in range(80):
        correction, stopped, _ = controller.update(wrench, np.eye(4), np.eye(4))
        assert not stopped
        assert np.all(np.abs(correction) <= controller.max_correction)
        assert np.all(np.abs(controller.velocity) <= controller.max_vel)
    assert correction[1] > 0. and correction[2] < 0.
    assert np.dot(correction[:3], wrench[:3]) > 0.
    np.testing.assert_array_equal(correction[[0, 3, 4, 5]], np.zeros(4))
    for _ in range(1500):
        correction, stopped, _ = controller.update(np.zeros(6), np.eye(4), np.eye(4))
        assert not stopped
    np.testing.assert_allclose(controller.velocity, np.zeros(6), atol=1e-12)
    if config.force_stiffness == 0.:
        # The current zero-stiffness profile settles without spring return.
        assert correction[1] > 0. and correction[2] < 0.
    else:
        np.testing.assert_allclose(correction[:3], np.zeros(3), atol=1e-9)


@pytest.mark.parametrize("changes", [
    {"force_threshold_n": [1., 2.]}, {"torque_threshold_nm": [0., .1, .1]},
    {"force_limits_n": [10., 0., 10.]}, {"force_limits_n": [2.3] * 3},
    {"torque_limits_nm": [.23] * 3}, {"force_inv_mass": 0.},
    {"force_response_sign": 0.}, {"torque_stiffness": -1.}, {"max_correction_rad": float("nan")},
])
def test_invalid_parameters_are_rejected(changes):
    with pytest.raises(ValueError):
        replace(CartesianSafetyConfig(), **changes)


def test_start_requires_quiet_force_and_torque_and_fault_requires_reset():
    controller = CartesianForceSafetyController()
    with pytest.raises(ValueError, match="release"):
        controller.start(np.zeros(3), np.eye(3), np.eye(3), [0., 0., 0., .04, 0., 0.])
    controller.fault("test")
    with pytest.raises(ValueError, match="reset"):
        controller.start(np.zeros(3), np.eye(3), np.eye(3), np.zeros(6))


def test_untimed_core_uses_nominal_step_after_a_long_pause_and_still_trips_load_limit():
    config = CartesianSafetyConfig(enforce_timing_limits=False,
                                    force_limits_n=(50.,) * 3, torque_limits_nm=(50.,) * 3)
    delayed, nominal = CartesianForceSafetyController(config), CartesianForceSafetyController(config)
    wrench = [4., 0., 0., 0., 0., 0.]
    actual = delayed.update(wrench, np.eye(4), np.eye(4), dt=30.)
    expected = nominal.update(wrench, np.eye(4), np.eye(4), dt=.02)
    np.testing.assert_array_equal(actual[0], expected[0])
    assert not actual[1] and delayed.state == "following"
    assert abs(actual[0][0]) <= config.max_speed_m_s * .02
    _, stopped, _ = delayed.update([50., 0., 0., 0., 0., 0.], np.eye(4), np.eye(4), dt=30.)
    assert stopped and delayed.state == "fault"


def test_pausing_integration_preserves_state_while_recomputing_tcp_loads():
    controller = CartesianForceSafetyController()
    controller.update([4., 0., 0., 0., 0., 0.], np.eye(4), np.eye(4))
    offset, velocity = controller.offset.copy(), controller.velocity.copy()
    tcp = np.eye(4)
    tcp[2, 3] = .1
    for _ in range(100):
        correction, stopped, wrench = controller.update(
            [5., 0., 0., 0., 0., 0.], tcp, np.eye(4), integrate=False)
        np.testing.assert_array_equal(correction, offset)
        np.testing.assert_array_equal(controller.velocity, velocity)
        assert not stopped and wrench[4] == pytest.approx(-.5)
    controller.update([4., 0., 0., 0., 0., 0.], np.eye(4), np.eye(4))
    assert controller.offset[0] < offset[0]


def test_paused_integration_still_latches_transferred_tcp_torque_limit():
    controller = CartesianForceSafetyController(CartesianSafetyConfig(
        force_limits_n=(10.,) * 3, torque_limits_nm=(1.,) * 3))
    tcp = np.eye(4)
    tcp[2, 3] = .3
    _, stopped, _, wrench = controller.correct_target(
        tcp, tcp, [4., 0., 0., 0., 0., 0.], np.eye(4), integrate=False)
    assert stopped and controller.state == "fault" and abs(wrench[4]) == pytest.approx(1.2)


def test_timing_switch_requires_a_boolean():
    with pytest.raises(ValueError, match="boolean"):
        CartesianSafetyConfig(enforce_timing_limits="false")
