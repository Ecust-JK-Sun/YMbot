"""Regression for feedback errors accumulated across insertion handoffs."""

import json
from dataclasses import replace

import numpy as np
import pytest

from basic_control.cartesian_force_safety_core import matrix_to_rotvec, rotvec_to_matrix
from test_peg_insertion_core import insertion, poll, pose_at  # noqa: F401


def pause_and_resume(c, current, now, *, destination="inserting"):
    """Exercise cancellation and fresh stationary feedback, without actions."""
    now += .02
    poll(c, current, c.s.pause_force_n, now, quiescent=False)
    assert c.phase == "cancelling"
    np.testing.assert_array_equal(c.target, current)
    wrench = np.zeros(6)
    if destination == "aligning":
        wrench[2] = c.s.pause_force_n
    for _ in range(60):
        now += .02
        poll(c, current, wrench[2], now, wrench=wrench)
        if c.phase == destination:
            return now
    pytest.fail("did not resume after stationary feedback")


@pytest.mark.parametrize("destination", ["inserting", "aligning"])
def test_handoff_retains_force_target_and_recovers_at_bounded_speed(insertion, destination):
    c = insertion
    # Establish genuine force-driven corrections before adding execution bias.
    c.observe(np.eye(4), [.8, -.8, 0., .08, -.08, .08], 20_000_000, .02)
    c.step(np.eye(4), .02)
    intended = c.target.copy()
    current = intended.copy()
    current[:3, 3] += [.0005, -.0002, -.02]
    current[:3, :3] = rotvec_to_matrix([.001, -.001, .001]) @ current[:3, :3]
    now = pause_and_resume(c, current, .02, destination=destination)
    # The first resumed target remains continuous with the stopped position.
    np.testing.assert_array_equal(c.target, current)
    caps = np.array([c.s.lateral_speed_m_s]*2 + [c.s.insert_speed_m_s]
                    + [c.s.angular_speed_rad_s]*3)
    for _ in range(80):
        now += .02
        wrench = [0., 0., c.s.pause_force_n if destination == "aligning" else 0., 0., 0., 0.]
        c.observe(current, wrench, int(round(now*1e9)), now)
        previous = c.target.copy()
        target = c.step(current, .02)
        increment = np.r_[target[:3, 3]-previous[:3, 3],
                          matrix_to_rotvec(target[:3, :3] @ previous[:3, :3].T)]
        assert np.all(np.abs(increment) <= .02*caps+1e-12)
        np.testing.assert_allclose(c.velocity, increment/.02, atol=1e-12)
        current = target.copy()
    np.testing.assert_allclose(c.target[:2, 3], intended[:2, 3], atol=1e-12)
    np.testing.assert_allclose(c.target[:3, :3], intended[:3, :3], atol=1e-12)
    if destination == "aligning":
        assert c.target[2, 3] == pytest.approx(intended[2, 3]-.02)
    else:
        assert c.target[2, 3] < intended[2, 3]-.02
    json.dumps(c.status(), allow_nan=False)


def test_repeated_pauses_do_not_ratchet_xy_or_orientation(insertion):
    c = insertion
    now = 0.
    current = pose_at(.005)
    for _ in range(25):
        # A repeatable execution bias must not redefine the force target.
        current[:2, 3] = [.0005, -.0002]
        current[:3, :3] = rotvec_to_matrix([.001, -.001, .001])
        now = pause_and_resume(c, current, now)
        for _ in range(35):
            now += .02
            c.observe(current, np.zeros(6), int(round(now*1e9)), now)
            current = c.step(current, .02).copy()
            current[:2, 3] += [.0005, -.0002]
            current[:3, :3] = rotvec_to_matrix([.001, -.001, .001]) @ current[:3, :3]
        np.testing.assert_allclose(c.target[:2, 3], 0., atol=1e-12)
        np.testing.assert_allclose(c.target[:3, :3], np.eye(3), atol=1e-12)
    assert c.pause_count == c.resume_count == 25


def test_new_force_can_change_saved_target_during_recovery(insertion):
    c = insertion
    current = pose_at(.02)
    current[0, 3] = .0005
    now = pause_and_resume(c, current, 0.)
    c.observe(current, [.8, 0., 0., 0., 0., 0.], int(round((now+.02)*1e9)), now+.02)
    c.step(current, .02)
    assert c.correction_target[0, 3] > 0.
    assert c.target[0, 3] < current[0, 3]  # Recovery and admittance are distinct.


@pytest.mark.parametrize("axis", range(6))
def test_hard_load_guards_remain_active_during_recovery(insertion, axis):
    c = insertion
    current = pose_at(.02)
    current[0, 3] = .0005
    now = pause_and_resume(c, current, 0.)
    wrench = np.zeros(6)
    wrench[axis] = (c.s.max_lateral_force_n if axis < 2 else
                    c.s.max_axial_force_n if axis == 2 else c.s.max_sensor_torque_nm)
    with pytest.raises(ValueError, match="force limit|torque limit"):
        c.observe(current, wrench, int(round((now+.02)*1e9)), now+.02)


def test_tracking_guard_prevents_hidden_force_target_windup(insertion):
    c = insertion
    current = np.eye(4)
    c.target[2, 3] = -c.s.max_tracking_lead_m
    c.observe(current, [.8, 0., 0., 0., 0., 0.], 20_000_000, .02)
    saved = c.correction_target.copy()
    for _ in range(50):
        c.step(current, .02)
        assert c.tracking_limited
        np.testing.assert_array_equal(c.correction_target, saved)
        np.testing.assert_array_equal(c.velocity, np.zeros(6))
        np.testing.assert_array_equal(c.admittance_velocity, np.zeros(6))


def test_new_start_discards_previous_correction_memory(insertion):
    c = insertion
    c.observe(np.eye(4), [.8, 0., 0., 0., .08, 0.], 20_000_000, .02)
    c.step(np.eye(4), .02)
    reference = pose_at(.01)
    reference[0, 3] = .2
    c.start(reference, 1.)
    np.testing.assert_array_equal(c.correction_target, reference)
    np.testing.assert_array_equal(c.admittance_velocity, np.zeros(6))


def enter_tracking_recovery(c, current, now=0.):
    now += .02
    poll(c, current, 0., now, quiescent=False)
    assert c.phase == "cancelling" and c.stop_destination == "recovering"
    np.testing.assert_array_equal(c.target, current)
    for _ in range(5):
        now += .02
        poll(c, current, 0., now, quiescent=False)
        assert c.phase == "cancelling"
    for _ in range(50):
        now += .02
        poll(c, current, 0., now)
        if c.phase == "recovering":
            return now
    pytest.fail("did not enter tracking recovery after old actions stopped")


def test_recorded_180214_tracking_error_allows_bounded_return_without_z(insertion):
    c = insertion
    # Relative feedback at the recorded stall: saved XY = 0, actual error >5 mm.
    current = pose_at(.01426721125345043)
    current[:2, 3] = [.005179080645457357, -.0016014089515529184]
    saved = c.correction_target.copy()
    now = enter_tracking_recovery(c, current)
    c.observe(current, [.8, -.8, 0., .08, -.08, .08], int(round((now+.02)*1e9)), now+.02)
    target = c.step(current, .02)
    assert target[0, 3] < current[0, 3] and target[1, 3] > current[1, 3]
    assert target[2, 3] == current[2, 3]
    assert np.linalg.norm(target[:3, 3]-current[:3, 3]) <= c.s.max_tracking_lead_m
    assert np.all(np.abs(target[:2, 3]-current[:2, 3]) <= .02*c.s.lateral_speed_m_s+1e-12)
    np.testing.assert_array_equal(c.correction_target, saved)
    np.testing.assert_array_equal(c.admittance_velocity, np.zeros(6))
    status = c.status()
    assert status["tracking_limited"] and status["tracking_recovery_active"]
    assert status["axial_hold_active"] and not status["force_control_active"]
    json.dumps(status, allow_nan=False)


def test_tracking_recovery_longer_than_depth_window_uses_actual_error_progress(insertion):
    c = insertion
    c.s = replace(c.s, lateral_speed_m_s=.000175, alignment_timeout_sec=40.)
    current = pose_at(.014)
    current[0, 3] = .006
    now = began = enter_tracking_recovery(c, current)
    for _ in range(1800):
        now += .02
        poll(c, current, 0., now)
        if c.phase != "recovering":
            break
        current = c.step(current, .02).copy()
        assert current[2, 3] == -.014
    else:
        pytest.fail("actual feedback returned inside the window but did not finish recovery")
    assert now-began > c.s.progress_window_sec
    assert c.phase in ("cancelling", "settling") and c.stop_destination == "inserting"
    assert c.descent_pose_in_tolerance
    for _ in range(50):
        now += .02
        poll(c, current, 0., now)
        if c.phase == "inserting":
            break
    assert c.phase == "inserting"
    assert c.progress_since == now  # A fresh depth-progress window after recovery.
    assert c.step(current, .02)[2, 3] < current[2, 3]


def test_recovery_exit_waits_for_old_actions_before_downward_resume(insertion):
    c = insertion
    current = pose_at(.02)
    current[0, 3] = .006
    now = enter_tracking_recovery(c, current)
    current[0, 3] = .0039
    now += .02
    poll(c, current, 0., now, quiescent=False)
    assert c.tracking_error_ratio < c.TRACKING_RECOVERY_RESUME_RATIO
    assert c.phase == "recovering"  # Old recovery hysteresis is insufficient for descent.
    current[0, 3] = .0009
    now += .02
    poll(c, current, 0., now, quiescent=False)
    assert c.phase == "cancelling" and c.stop_destination == "inserting"
    for _ in range(20):
        now += .02
        poll(c, current, 0., now, quiescent=False)
        np.testing.assert_array_equal(c.velocity, np.zeros(6))
        assert c.phase == "cancelling" and c.target[2, 3] == current[2, 3]
    for _ in range(50):
        now += .02
        poll(c, current, 0., now)
        if c.phase == "inserting":
            break
    assert c.phase == "inserting"
    assert c.step(current, .02)[2, 3] < current[2, 3]


@pytest.mark.parametrize("offset", ["xy", "angle"])
def test_force_relief_requires_fresh_pose_and_force_before_descent(insertion, offset):
    c = insertion
    current = pose_at(.014)
    if offset == "xy":
        current[:2, 3] = .8 * c.s.descent_resume_xy_tolerance_m  # The XY norm exceeds the limit.
    else:
        current[:3, :3] = rotvec_to_matrix([0., np.deg2rad(.65), 0.])
    poll(c, current, c.s.pause_force_n, .02, quiescent=False)
    assert c.phase == "cancelling"
    for index in range(2, 30):
        now = index*.02
        poll(c, current, 0., now)
        if c.phase == "recovering":
            break
    assert c.phase == "recovering" and c.recovery_destination == "inserting"
    assert c.tracking_error_ratio < 1. and not c.descent_pose_in_tolerance
    target = c.step(current, .02)
    assert target[2, 3] == current[2, 3]
    np.testing.assert_array_equal(c.correction_target, np.eye(4))

    aligned = pose_at(.014)
    now += .02
    poll(c, aligned, 0., now)
    assert c.phase == "settling"
    stamp = c.last_force_stamp
    for _ in range(20):
        now += .02
        poll(c, aligned, 0., now, stamp=stamp)
        assert c.phase == "settling" and not c.switch_windows["descent"]["confirmed"]

    for _ in range(9):
        now += .02
        poll(c, aligned, 0., now)
        assert c.phase == "settling"
    for _ in range(10):
        now += .02
        poll(c, aligned, 0., now)
        if c.phase == "inserting":
            break
    assert c.phase == "inserting"
    assert c.step(aligned, .02)[2, 3] < aligned[2, 3]


def test_pose_drift_during_stopped_confirmation_blocks_descent(insertion):
    c = insertion
    current = pose_at(.014)
    current[0, 3] = .006
    now = enter_tracking_recovery(c, current)
    near = pose_at(.014)
    now += .02
    poll(c, near, 0., now)
    assert c.phase == "settling"
    for _ in range(5):
        now += .02
        poll(c, near, 0., now)
    assert c.switch_windows["descent"]["samples"] > 0
    current[0, 3] = 1.5 * c.s.descent_resume_xy_tolerance_m
    for _ in range(20):
        now += .02
        poll(c, current, 0., now)
        assert c.phase != "inserting"
        if c.phase == "recovering":
            break
    assert c.phase == "recovering" and c.resume_count == 0
    assert c.step(current, .02)[2, 3] == current[2, 3]


def test_unmoving_feedback_cannot_clear_recovery_or_reset_its_watchdog(insertion):
    c = insertion
    current = pose_at(.02)
    current[0, 3] = .006
    now = enter_tracking_recovery(c, current)
    with pytest.raises(ValueError, match="tracking recovery stalled"):
        for _ in range(400):
            now += .02
            poll(c, current, 0., now)
            c.step(current, .02)
    assert c.phase == "recovering" and c.tracking_error_ratio > 1.
    assert c.target[2, 3] == current[2, 3]


def test_recovery_deadline_remains_bounded_despite_actual_progress(insertion):
    c = insertion
    c.s = replace(c.s, alignment_timeout_sec=.5, recovery_startup_sec=.1,
                  recovery_baseline_window_sec=.06)
    current = pose_at(.02)
    current[0, 3] = .006
    now = enter_tracking_recovery(c, current)
    with pytest.raises(ValueError, match="tracking recovery timeout"):
        for _ in range(40):
            now += .02
            poll(c, current, 0., now)
            current = c.step(current, .02).copy()


def test_rotation_only_recovery_holds_z_and_keeps_saved_orientation(insertion):
    c = insertion
    current = pose_at(.02)
    current[:3, :3] = rotvec_to_matrix([0., c.s.max_tracking_angle_rad*1.2, 0.])
    now = enter_tracking_recovery(c, current)
    c.observe(current, np.zeros(6), int(round((now+.02)*1e9)), now+.02)
    target = c.step(current, .02)
    assert c.velocity[4] < 0. and abs(c.velocity[4]) <= c.s.angular_speed_rad_s+1e-12
    np.testing.assert_array_equal(target[:3, 3], current[:3, 3])
    np.testing.assert_array_equal(c.correction_target[:3, :3], np.eye(3))


@pytest.mark.parametrize("axis", range(6))
def test_hard_load_guards_remain_active_while_tracking_recovery_moves(insertion, axis):
    c = insertion
    current = pose_at(.02)
    current[0, 3] = .006
    now = enter_tracking_recovery(c, current)
    c.step(current, .02)
    wrench = np.zeros(6)
    wrench[axis] = (c.s.max_lateral_force_n if axis < 2 else
                    c.s.max_axial_force_n if axis == 2 else c.s.max_sensor_torque_nm)
    with pytest.raises(ValueError, match="force limit|torque limit"):
        c.observe(current, wrench, int(round((now+.02)*1e9)), now+.02)


def test_short_repeated_handoffs_enter_recovery_then_resume_without_ratchet(insertion):
    c = insertion
    c.s = replace(c.s, lateral_speed_m_s=.000175, alignment_timeout_sec=40.)
    current = pose_at(.005)
    now = 0.
    for _ in range(20):
        current = c.target.copy()
        current[0, 3] += .0005
        current[2, 3] = -.005
        now += .02
        poll(c, current, c.s.pause_force_n, now, quiescent=False)
        for _ in range(50):
            now += .02
            poll(c, current, 0., now)
            if c.phase in ("inserting", "recovering"):
                break
        if c.phase == "recovering":
            break
        assert c.phase == "inserting"
        # Only 60 ms of return before another contact; no time to remove bias.
        for _ in range(3):
            now += .02
            poll(c, current, 0., now)
            current = c.step(current, .02).copy()
    assert c.phase == "recovering"
    np.testing.assert_array_equal(c.correction_target[:2, 3], [0., 0.])
    for _ in range(1000):
        now += .02
        poll(c, current, 0., now)
        if c.phase != "recovering":
            break
        current = c.step(current, .02).copy()
    assert c.phase in ("cancelling", "settling")
    for _ in range(50):
        now += .02
        poll(c, current, 0., now)
        if c.phase == "inserting":
            break
    assert c.phase == "inserting"
    assert c.step(current, .02)[2, 3] < current[2, 3]
    np.testing.assert_array_equal(c.correction_target[:2, 3], [0., 0.])


def test_recorded_recovery_transient_sets_one_post_startup_baseline(insertion):
    c = insertion
    c.s = replace(c.s, alignment_timeout_sec=40.)
    current = pose_at(.014)
    current[0, 3] = .0052845
    now = began = enter_tracking_recovery(c, current)
    baseline = None
    for _ in range(400):
        now += .02
        elapsed = now-began
        # Shape of the 18:28:43 recording: initial excursion, then return.
        current[0, 3] = np.interp(elapsed, [0., 1., 2., 5., 8.],
                                 [.0052845, .0058592, .0058, .00524, .0049])
        poll(c, current, 0., now)
        c.step(current, .02)
        if elapsed < c.s.recovery_startup_sec-.02:
            assert c.recovery_baseline_error is None
        if c.recovery_baseline_error is not None:
            if baseline is None:
                baseline = c.recovery_baseline_error
            assert c.recovery_baseline_error == baseline
        assert c.phase == "recovering"
    assert baseline is not None and baseline*5 > 5.7
    assert c.recovery_progress_since > began+5.
    assert c.recovery_best_error < baseline


def test_recovery_baseline_does_not_follow_later_worsening_error(insertion):
    c = insertion
    current = pose_at(.02)
    current[0, 3] = .006
    now = began = enter_tracking_recovery(c, current)
    baseline = None
    with pytest.raises(ValueError, match="tracking recovery stalled"):
        for _ in range(450):
            now += .02
            current[0, 3] = .006 if now-began < 3. else .0065
            poll(c, current, 0., now)
            c.step(current, .02)
            if c.recovery_baseline_error is not None:
                baseline = c.recovery_baseline_error if baseline is None else baseline
                assert c.recovery_baseline_error == baseline
    assert baseline == pytest.approx(1.2)
    assert c.s.recovery_startup_sec+c.s.progress_window_sec <= now-began < 7.2


def test_cached_samples_cannot_establish_recovery_baseline(insertion):
    c = insertion
    current = pose_at(.02)
    current[0, 3] = .006
    now = began = enter_tracking_recovery(c, current)
    stamp = c.last_force_stamp
    with pytest.raises(ValueError, match="baseline not ready"):
        for _ in range(400):
            now += .02
            poll(c, current, 0., now, stamp=stamp)
            c.step(current, .02)
            assert c.recovery_baseline_error is None
    assert now-began < 7.2
    assert len(c.recovery_samples) == 1


@pytest.mark.parametrize("changes", [
    {"recovery_startup_sec": 0.},
    {"recovery_startup_sec": 15.},
    {"recovery_baseline_window_sec": 2.1},
])
def test_invalid_recovery_startup_configuration_is_rejected(insertion, changes):
    with pytest.raises(ValueError, match="positive|recovery baseline"):
        replace(insertion.s, **changes)
