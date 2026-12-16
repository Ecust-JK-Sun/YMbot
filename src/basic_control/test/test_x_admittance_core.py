"""Control/safety contracts with a virtual TCP; no ROS context or hardware."""

from dataclasses import replace
from pathlib import Path
import math
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from basic_control.x_admittance_core import (  # noqa: E402
    AdmittanceConfig, AxisAdmittance, rotation_xyzw,
)


def started(config=None, rotation=None):
    controller = AxisAdmittance(config or AdmittanceConfig(
        force_limits_n=(10., 10., 10.), torque_limits_nm=(1., 1., 1.)))
    orientation = np.eye(3) if rotation is None else rotation
    controller.start(np.zeros(3), orientation, orientation, np.zeros(6))
    return controller, np.zeros(3), orientation


def advance(controller, position, rotation, force, steps):
    output = None
    for _ in range(steps):
        output = controller.step(force, rotation, position, rotation, .02)
        position = output["position"]
    return position, output


def test_no_force_and_sub_deadband_noise_do_not_move():
    controller, position, rotation = started()
    for i in range(1000):
        output = controller.step([.1 * math.sin(i), .1, -.1, 0, 0, 0],
                                 rotation, position, rotation, .02)
        np.testing.assert_array_equal(output["position"], position)
        assert output["speed_m_s"] == 0.


@pytest.mark.parametrize("direction", [-1., 1.])
def test_signed_push_tracks_without_lateral_or_angular_motion(direction):
    controller, position, rotation = started()
    previous_speed = 0.
    for _ in range(100):
        output = controller.step([direction * 2., 0, 0, 0, 0, 0],
                                 rotation, position, rotation, .02)
        position = output["position"]
        assert abs(output["speed_m_s"]) <= controller.config.max_speed_m_s
        assert abs(output["speed_m_s"] - previous_speed) <= .001 * .02 + 1e-12
        previous_speed = output["speed_m_s"]
        assert direction * position[0] > 0.
        np.testing.assert_array_equal(position[1:], [0., 0.])
        np.testing.assert_array_equal(output["rotation"], rotation)


def test_release_stops_in_finite_time_and_holds_new_position():
    controller, position, rotation = started()
    position, _ = advance(controller, position, rotation, [2., 0, 0, 0, 0, 0], 100)
    pushed_position = position.copy()
    stopped_position, output = advance(controller, position, rotation, np.zeros(6), 60)
    assert output["speed_m_s"] == 0.
    assert controller.state == "holding"
    assert stopped_position[0] >= pushed_position[0] > 0.
    position, _ = advance(controller, stopped_position, rotation, np.zeros(6), 100)
    np.testing.assert_array_equal(position, stopped_position)


def test_startup_sensor_x_is_frozen_in_base_and_force_is_rotated():
    rotated = rotation_xyzw([0., 0., math.sin(math.pi / 4), math.cos(math.pi / 4)])
    controller, position, rotation = started(rotation=rotated)
    np.testing.assert_allclose(controller.direction, [0., 1., 0.], atol=1e-12)
    position, _ = advance(controller, position, rotation, [2., 0, 0, 0, 0, 0], 50)
    assert position[1] > 0.
    assert abs(position[0]) < 1e-12
    # Sensor turns 90 degrees back: its +Y is now the original fixed +X axis.
    result = controller.step([0., 2., 0., 0., 0., 0.], np.eye(3),
                             position, rotation, .02)
    assert result["projected_force_n"] == pytest.approx(2.)
    np.testing.assert_allclose(controller.direction, [0., 1., 0.], atol=1e-12)


@pytest.mark.parametrize("wrench", [
    [float("nan"), 0, 0, 0, 0, 0], [float("inf"), 0, 0, 0, 0, 0],
    [0, 0, 0], [0, 11, 0, 0, 0, 0], [0, 0, 0, 0, 0, 2],
])
def test_invalid_or_any_axis_overload_latches_fault_and_clears_velocity(wrench):
    controller, position, rotation = started()
    position, _ = advance(controller, position, rotation, [2., 0, 0, 0, 0, 0], 10)
    assert controller.speed > 0
    with pytest.raises(ValueError):
        controller.step(wrench, rotation, position, rotation, .02)
    assert controller.state == "fault"
    assert controller.speed == 0.
    with pytest.raises(ValueError, match="reset"):
        controller.start(position, rotation, rotation, np.zeros(6))


@pytest.mark.parametrize("dt", [0., -.02, .5, float("nan")])
def test_time_anomalies_stop_instead_of_integrating_old_velocity(dt):
    controller, position, rotation = started()
    position, _ = advance(controller, position, rotation, [2., 0, 0, 0, 0, 0], 10)
    with pytest.raises(ValueError, match="time|deadline"):
        controller.step(np.zeros(6), rotation, position, rotation, dt)
    assert controller.state == "fault" and controller.speed == 0.


def test_stationary_robot_does_not_accumulate_unbounded_command_lead():
    controller, position, rotation = started()
    with pytest.raises(ValueError, match="lead"):
        for _ in range(200):
            controller.step([2., 0, 0, 0, 0, 0], rotation, position, rotation, .02)
    assert controller.displacement <= controller.config.max_command_lead_m
    assert controller.speed == 0.


def test_travel_limit_stops_both_push_directions():
    for sign in (-1., 1.):
        controller, position, rotation = started()
        with pytest.raises(ValueError, match="travel"):
            for _ in range(1000):
                output = controller.step([sign * 2, 0, 0, 0, 0, 0],
                                         rotation, position, rotation, .02)
                position = output["position"]
        assert abs(position[0]) < .01 and controller.speed == 0.


@pytest.mark.parametrize("position,rotation", [
    ([0., .01, 0.], np.eye(3)),
    ([0., 0., 0.], rotation_xyzw([.1, 0, 0, 1.])),
])
def test_fixed_line_and_posture_are_supervised(position, rotation):
    controller, _, _ = started()
    with pytest.raises(ValueError, match="tracking"):
        controller.step(np.zeros(6), np.eye(3), position, rotation, .02)


def test_restart_requires_a_new_reference_and_start_requires_no_external_force():
    controller, position, rotation = started()
    controller.fault("test")
    controller.reset()
    with pytest.raises(ValueError, match="release"):
        controller.start([.2, .1, .3], rotation, rotation, [2., 0, 0, 0, 0, 0])
    controller.start([.2, .1, .3], rotation, rotation, np.zeros(6))
    output = controller.step(np.zeros(6), rotation, [.2, .1, .3], rotation, .02)
    np.testing.assert_array_equal(output["position"], [.2, .1, .3])


def test_exact_discretization_is_bounded_when_euler_would_be_unstable():
    config = replace(AdmittanceConfig(), mass_kg=.001, damping_ns_m=1e6)
    controller, position, rotation = started(config=config)
    position, output = advance(controller, position, rotation, [2., 0, 0, 0, 0, 0], 100)
    assert 0 < output["speed_m_s"] < .00001
    assert np.isfinite(position).all()


def test_limits_are_explicit_and_malformed_triplets_are_rejected():
    assert not AdmittanceConfig().limits_configured
    assert AdmittanceConfig(force_limits_n=[10., 10., 10.],
                            torque_limits_nm=[1., 1., 1.]).limits_configured
    for limits in ([1., 1.], [1., 0., 1.], [1., float("nan"), 1.]):
        with pytest.raises(ValueError):
            AdmittanceConfig(force_limits_n=limits)
