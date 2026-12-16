"""Locked terminal approach and latched contact checks, without robot I/O."""

from dataclasses import fields, replace
import json

import numpy as np
import pytest

from basic_control.cartesian_force_safety_core import CartesianSafetyConfig, rotvec_to_matrix
from basic_control.peg_insertion_core import InsertionSettings, PegInsertionController
from test_peg_insertion_core import poll, pose_at, profile


@pytest.fixture
def terminal():
    p = profile()
    settings = InsertionSettings.from_parameters(p)
    assert settings.terminal_lock_enabled
    safety = CartesianSafetyConfig(**{f.name: p[f.name] for f in fields(CartesianSafetyConfig)
                                    if f.name in p})
    c = PegInsertionController(settings, safety)
    c.start(np.eye(4), 0.)
    return c


def lock(c):
    pose = pose_at(.04)
    pose[:2, 3] = [.001, -.002]
    pose[:3, :3] = rotvec_to_matrix([.01, -.02, .03])
    for i in range(1, 50):
        poll(c, pose, .1, i*.02)
        if c.phase == "terminal":
            return pose, i*.02
    pytest.fail("did not enter the locked terminal phase")


def terminal_verify(c, force=None, wrench=None):
    force = c.s.terminal_stop_force_n if force is None else force
    pose, now = lock(c)
    pose[2, 3] = -.045
    for i in range(1, 50):
        poll(c, pose, force, now+i*.02, wrench=wrench)
        if c.phase == "verifying":
            return pose, now+i*.02
    pytest.fail("did not reach stopped terminal verification")


def test_current_profile_keeps_descending_through_sub_pause_axial_pulses(terminal):
    actual = np.eye(4)
    for i in range(1, 151):
        now = i*.02
        # Repeated 0..2.2 N disturbances stay below the early pause threshold.
        force = 1.1*(1.+np.sin(2.*np.pi*now/2.5))
        terminal.observe(actual, [0., 0., force, 0., 0., 0.], i*20_000_000, now)
        actual = terminal.step(actual, .02).copy()
    assert terminal.phase == "inserting"
    assert terminal.pause_count == terminal.alignment_count == 0
    assert -actual[2, 3] > .9*terminal.s.insert_speed_m_s*3.


def test_current_profile_pauses_early_contact_and_requires_lower_force_to_resume(terminal):
    pose = pose_at(.02)
    poll(terminal, pose, np.nextafter(terminal.s.pause_force_n, 0.), .01)
    assert terminal.phase == "inserting"
    poll(terminal, pose, terminal.s.pause_force_n, .02)
    assert terminal.phase == "settling" and terminal.stop_destination == "aligning"
    for i in range(2, 60):
        poll(terminal, pose, terminal.s.resume_force_n, i*.02)
    assert terminal.phase == "aligning" and terminal.resume_count == 0
    terminal.step(pose, .02)
    assert terminal.velocity[2] == 0.
    for i in range(60, 120):
        poll(terminal, pose, terminal.s.resume_force_n-.01, i*.02)
        if terminal.phase == "inserting":
            break
    assert terminal.phase == "inserting" and terminal.resume_count == 1
    assert terminal.step(pose, .02)[2, 3] < pose[2, 3]
    assert not terminal.terminal_contact_latched and not terminal.status()["completed"]


@pytest.mark.parametrize("axis", [0, 1, 3, 4, 5])
def test_wider_axial_deadband_preserves_other_axis_corrections(terminal, axis):
    wrench = np.array([0., 0., 1., 0., 0., 0.])
    wrench[axis] = .5 if axis < 2 else .05
    terminal.observe(np.eye(4), wrench, 20_000_000, .02)
    terminal.step(np.eye(4), .02)
    assert terminal.phase == "inserting" and terminal.velocity[2] < 0.
    assert np.sign(terminal.velocity[axis]) == -terminal.s.response_signs[axis]


def test_terminal_stop_force_before_forty_mm_is_not_success(terminal):
    pose = pose_at(.02)
    force = max(terminal.s.pause_force_n, terminal.s.terminal_stop_force_n)
    for i in range(1, 50):
        poll(terminal, pose, force, i*.02)
    assert terminal.phase == "aligning"
    assert not terminal.terminal_latched and not terminal.status()["completed"]
    terminal.step(pose, .02)
    assert terminal.velocity[2] == 0.


@pytest.mark.parametrize("force_margin", [4., 2., .01])
def test_terminal_drive_remains_downward_below_stop_force(terminal, force_margin):
    force = terminal.s.terminal_stop_force_n - force_margin
    actual, now = lock(terminal)
    for i in range(1, 30):
        stamp = int(round((now+i*.02)*1e9))
        terminal.observe(actual, [0., 0., force, 0., 0., 0.], stamp, now+i*.02)
        target = terminal.step(actual, .02)
        assert terminal.phase == "terminal" and not terminal.terminal_contact_latched
        assert target[2, 3] < actual[2, 3]
        np.testing.assert_array_equal(target[:2, 3], actual[:2, 3])
        np.testing.assert_array_equal(target[:3, :3], actual[:3, :3])
        actual = target.copy()


@pytest.mark.parametrize("changes", [
    {"target_wrench": (0., 0., 8., 0., 0., 0.)},
    {"target_wrench": (0., 0., 10., 0., 0., 0.)},
    {"error_deadband": (.4, .4, 3.5, .04, .04, .04)},
    {"pause_force_n": 7.5},
])
def test_wide_axial_deadband_cannot_hide_stop_or_pause_threshold(terminal, changes):
    with pytest.raises(ValueError, match="target force - axial error deadband"):
        replace(terminal.s, **changes)


def test_terminal_caps_old_target_and_stops_on_boundary_with_feedback_lag(terminal):
    current = pose_at(.0398)
    terminal.target = pose_at(.039995)
    terminal.observe(current, np.zeros(6), 20_000_000, .02)
    target = terminal.step(current, .02)
    assert target[2, 3] == -.04
    terminal.observe(current, np.zeros(6), 40_000_000, .04)
    assert terminal.phase == "cancelling" and terminal.cancel_requested
    assert terminal.stop_destination == "terminal"
    np.testing.assert_array_equal(terminal.velocity, np.zeros(6))
    assert terminal.depth == pytest.approx(.0398)
    json.dumps(terminal.status(), allow_nan=False)


def test_terminal_waits_for_old_actions_and_locks_actual_pose(terminal):
    pose = pose_at(.04)
    for i in range(1, 25):
        poll(terminal, pose, .1, i*.02, quiescent=False)
    assert terminal.phase == "cancelling" and terminal.terminal_lock_pose is None
    for i in range(25, 60):
        poll(terminal, pose, .1, i*.02)
        if terminal.phase == "terminal":
            break
    assert terminal.phase == "terminal"
    np.testing.assert_array_equal(terminal.terminal_lock_pose, pose)


def test_locked_approach_ignores_correction_residuals_but_still_advances_z(terminal):
    pose, now = lock(terminal)
    locked = terminal.terminal_lock_pose.copy()
    disturbed = pose.copy()
    disturbed[:2, 3] += [.0001, -.0001]
    for i in range(1, 30):
        terminal.observe(disturbed, [1., -.8, .5, .2, -.2, .1],
                         int(round((now+i*.02)*1e9)), now+i*.02)
        target = terminal.step(disturbed, .02)
        np.testing.assert_array_equal(target[:2, 3], locked[:2, 3])
        np.testing.assert_array_equal(target[:3, :3], locked[:3, :3])
        np.testing.assert_array_equal(terminal.velocity[[0, 1, 3, 4, 5]], np.zeros(5))
    assert terminal.phase == "terminal" and terminal.alignment_count == 0
    assert target[2, 3] < locked[2, 3]


@pytest.mark.parametrize("offset,sign,stops", [(-.001, 1., False), (0., 1., True), (0., -1., False)])
def test_terminal_contact_uses_positive_base_axial_force(terminal, offset, sign, stops):
    pose, now = lock(terminal)
    terminal.velocity[:] = .001
    force = sign*(terminal.s.terminal_stop_force_n+offset)
    poll(terminal, pose, force, now+.02, quiescent=False)
    assert terminal.terminal_contact_latched is stops
    if stops:
        assert terminal.phase == "cancelling"
        np.testing.assert_array_equal(terminal.velocity, np.zeros(6))
    else:
        assert terminal.phase == "terminal"


def test_contact_during_boundary_cancellation_never_enters_approach(terminal):
    pose = pose_at(.041)
    poll(terminal, pose, .1, .02, quiescent=False)
    poll(terminal, pose, terminal.s.terminal_stop_force_n, .04, quiescent=False)
    assert terminal.stop_destination == "verifying"
    for i in range(3, 50):
        force = terminal.s.terminal_hold_force_n+.2
        poll(terminal, pose, force, i*.02, wrench=[0., 0., force, .15, -.12, .02])
    assert terminal.phase == "completed"
    assert terminal.terminal_lock_pose is None


def test_terminal_completes_with_nonzero_moments_after_fresh_confirmation(terminal):
    pose, now = terminal_verify(terminal, wrench=[.8, -.7, terminal.s.terminal_stop_force_n,
                                                .15, -.2, .08])
    assert not terminal.aligned
    for i in range(1, 25):
        force = terminal.s.terminal_hold_force_n
        poll(terminal, pose, force, now+i*.02, wrench=[.8, -.7, force, .15, -.2, .08])
        assert terminal.phase == "verifying"
    for i in range(25, 32):
        force = terminal.s.terminal_hold_force_n
        poll(terminal, pose, force, now+i*.02, wrench=[.8, -.7, force, .15, -.2, .08])
    assert terminal.phase == "completed"
    assert terminal.status()["confirmation_elapsed_sec"] == .5
    assert terminal.status()["min_completion_depth_m"] == .04
    json.dumps(terminal.status(), allow_nan=False)


def test_unloading_after_contact_never_restarts_approach_or_rotation(terminal):
    pose, now = terminal_verify(terminal)
    target = terminal.target.copy()
    for i in range(1, 110):
        poll(terminal, pose, .1, now+i*.02)
    assert terminal.phase == "verifying" and terminal.confirm_since is None
    np.testing.assert_array_equal(terminal.target, target)
    assert terminal.resume_count == terminal.alignment_count == 0
    with pytest.raises(ValueError, match="verification timeout"):
        for i in range(110, 550):
            poll(terminal, pose, .1, now+i*.02)


@pytest.mark.parametrize("clock", ["cached", "slow"])
def test_terminal_confirmation_requires_distinct_force_acquisitions(terminal, clock):
    pose, now = terminal_verify(terminal)
    stamp = terminal.last_force_stamp
    for i in range(1, 70):
        force_stamp = stamp if clock == "cached" else stamp+i*1_000_000
        poll(terminal, pose, terminal.s.terminal_stop_force_n, now+i*.02, stamp=force_stamp)
    assert terminal.phase == "verifying" and not terminal.status()["completed"]


def test_terminal_force_dip_restarts_full_confirmation(terminal):
    pose, now = terminal_verify(terminal)
    for i in range(1, 20):
        poll(terminal, pose, terminal.s.terminal_stop_force_n, now+i*.02)
    poll(terminal, pose, terminal.s.terminal_hold_force_n-.01, now+.4)
    assert terminal.confirm_since is None
    for i in range(21, 45):
        poll(terminal, pose, terminal.s.terminal_hold_force_n+.2, now+i*.02)
        assert terminal.phase == "verifying"
    for i in range(45, 50):
        poll(terminal, pose, terminal.s.terminal_hold_force_n+.2, now+i*.02)
    assert terminal.phase == "completed"


@pytest.mark.parametrize("axis", [0, 1, 3, 4, 5])
def test_terminal_excess_load_stops_instead_of_aligning(terminal, axis):
    pose, now = lock(terminal)
    wrench = np.zeros(6)
    wrench[axis] = (terminal.s.terminal_lateral_force_limit_n if axis < 2
                    else terminal.s.terminal_torque_limit_nm)
    with pytest.raises(ValueError, match="terminal .* limit"):
        poll(terminal, pose, 0., now+.02, wrench=wrench)
    assert terminal.alignment_count == 0


def test_bad_entry_alignment_holds_without_rotating_and_has_deadline(terminal):
    pose = pose_at(.04)
    with pytest.raises(ValueError, match="terminal entry not stable/aligned"):
        for i in range(1, 180):
            poll(terminal, pose, .1, i*.02, wrench=[0., 0., .1, .1, 0., 0.])
            np.testing.assert_array_equal(terminal.velocity, np.zeros(6))
    assert terminal.phase == "settling" and terminal.alignment_count == 0


def test_terminal_shallow_contact_is_not_success_even_after_target_boundary(terminal):
    terminal.target = pose_at(.04)
    pose = pose_at(.0398)
    with pytest.raises(ValueError, match="outside completion depth window"):
        for i in range(1, 80):
            poll(terminal, pose, terminal.s.terminal_stop_force_n, i*.02)
    assert terminal.phase != "completed" and terminal.alignment_count == 0


def test_terminal_no_contact_at_maximum_stroke_is_not_success(terminal):
    pose, now = lock(terminal)
    with pytest.raises(ValueError, match="maximum stroke"):
        poll(terminal, pose_at(.052), .1, now+.02)
    assert not terminal.status()["completed"]


def test_terminal_reset_requires_new_start_and_releases_latches(terminal):
    lock(terminal)
    terminal.start(np.eye(4), 5.)
    assert not terminal.terminal_latched and not terminal.terminal_contact_latched
    assert terminal.phase == "inserting" and terminal.terminal_lock_pose is None


@pytest.mark.parametrize("changes", [
    {"terminal_lock_enabled": 1}, {"terminal_start_depth_m": 0.},
    {"terminal_start_depth_m": .052}, {"terminal_hold_force_n": 7.},
    {"terminal_stop_force_n": 7.5}, {"terminal_force_confirm_sec": 10.},
    {"terminal_lateral_force_limit_n": .5}, {"terminal_torque_limit_nm": .03},
    {"terminal_lateral_force_limit_n": 15.}, {"terminal_torque_limit_nm": 15.},
])
def test_invalid_terminal_configuration_is_rejected(terminal, changes):
    with pytest.raises(ValueError):
        replace(terminal.s, **changes)


def test_terminal_lock_depth_can_precede_a_stricter_completion_window(terminal):
    terminal.s = replace(terminal.s, min_depth_m=.044)
    pose, now = lock(terminal)
    assert terminal.phase == "terminal" and terminal.depth == .04
    pose[2, 3] = -.043
    with pytest.raises(ValueError, match="outside completion depth window"):
        for i in range(1, 60):
            poll(terminal, pose, terminal.s.terminal_stop_force_n, now+i*.02)


def test_simulated_current_profile_locks_then_stops_without_seating_rotation():
    import importlib.util
    from pathlib import Path
    path = Path(__file__).resolve().parents[3]/"scripts/simulate_peg_insertion.py"
    spec = importlib.util.spec_from_file_location("terminal_simulation", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    result, trace = module.simulate(profile())
    assert result["completed"], result
    assert not result["robot_commands_sent"] and not result["physical_signs_verified"]
    assert 40. <= result["final_depth_mm"] <= 52.
    assert result["status"]["terminal_contact_latched"]
    assert result["status"]["confirmation_elapsed_sec"] == .5
    late = [r for r in trace if r["phase"] == "terminal"]
    assert late and max(abs(r["Tx_Nm"]) for r in late) >= .1
    first_terminal = next(i for i, r in enumerate(trace) if r["phase"] == "terminal")
    assert not any(r["phase"] == "aligning" for r in trace[first_terminal:])
