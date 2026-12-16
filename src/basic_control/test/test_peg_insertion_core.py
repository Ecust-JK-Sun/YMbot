"""Contact alignment, safe handoffs and residual-gated completion without ROS."""

from dataclasses import fields, replace
import json
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from basic_control.cartesian_force_safety_core import (
    CartesianSafetyConfig, rotvec_to_matrix,
)
from basic_control.peg_insertion_core import InsertionSettings, PegInsertionController


def profile():
    p = yaml.safe_load((Path(__file__).resolve().parents[1] / "cfg/peg_insertion.yaml").read_text())[
        "peg_insertion"]["ros__parameters"]
    # Keep the synthetic contact thresholds independent of physical YAML tuning.
    for name in ("lateral_force_tolerance_by_axis_n", "torque_tolerance_by_axis_nm",
                 "alignment_enter_force_by_axis_n", "alignment_enter_torque_by_axis_nm"):
        p.pop("insertion_" + name, None)
    p.update(insertion_error_deadband=[.4, .4, 3., .04, .04, .04],
             insertion_lateral_force_tolerance_n=.8, insertion_torque_tolerance_nm=.08,
             insertion_alignment_enter_force_n=1.1, insertion_terminal_lateral_force_limit_n=1.5)
    return p


def legacy_profile():
    # Fixed historical contract: tuning the real robot YAML must not silently
    # redefine regression cases that explicitly exercise 5 N / 45 mm behavior.
    p = profile()
    p.update(insertion_terminal_lock_enabled=False, insertion_pause_force_n=5.,
             insertion_target_wrench=[0., 0., 5., 0., 0., 0.],
             insertion_error_deadband=[.4, .4, .4, .04, .04, .04],
             insertion_resume_force_n=4., insertion_depth_m=.045,
             insertion_min_depth_m=.035, insertion_timeout_sec=120.,
             insertion_alignment_timeout_sec=15., insertion_alignment_enter_force_n=1.,
             insertion_insert_speed_m_s=.001, insertion_lateral_speed_m_s=.001,
             insertion_angular_speed_rad_s=np.deg2rad(1.),
             insertion_max_tracking_lead_m=.005,
             insertion_max_tracking_angle_rad=.020726646259971648,
             max_correction_m=.05, max_displacement_m=.05)
    return p


@pytest.fixture
def insertion():
    p = legacy_profile()
    safety = CartesianSafetyConfig(**{f.name: p[f.name] for f in fields(CartesianSafetyConfig)
                                    if f.name in p})
    c = PegInsertionController(InsertionSettings.from_parameters(p), safety)
    c.start(np.eye(4), 0.)
    return c


def pose_at(depth):
    pose = np.eye(4)
    pose[2, 3] = -depth
    return pose


def poll(c, pose, force, now, *, stamp=None, joints=None, quiescent=True, wrench=None):
    stamp = int(round(now*1e9)) if stamp is None else stamp
    c.observe(pose, [0., 0., force, 0., 0., 0.] if wrench is None else wrench, stamp, now)
    if c.phase in c.PAUSED:
        c.settle(pose, np.zeros(7) if joints is None else joints,
                 (int(round(now*1e9)),)*7, now, quiescent=quiescent,
                 tolerance=.0001, duration=.2)


def verify(c, depth=.04, force=5.2):
    pose = pose_at(depth)
    for i in range(1, 30):
        now = i*.02
        poll(c, pose, force, now)
        if c.phase == "verifying":
            c.cancel_requested = False
            return pose, now
    pytest.fail("did not reach stationary force verification")


def confirm(c, pose, start, force=5.2):
    for i in range(1, 165):
        now = start+i*.02
        poll(c, pose, force, now)
        if c.phase == "completed":
            return now
    pytest.fail("force was not confirmed")


def test_rotation_keeps_torque_at_sensor_origin(insertion):
    sensor = np.eye(4)
    sensor[:3, :3] = rotvec_to_matrix([0., 0., np.pi/2])
    sensor[:3, 3] = [10., 20., 30.]
    got = insertion.sensor_wrench_in_base([2., 0., 0., 0., 3., 0.], sensor)
    np.testing.assert_allclose(got, [0., 2., 0., -3., 0., 0.], atol=1e-12)


def test_force_control_starts_without_contact_and_moves_minus_base_z(insertion):
    assert insertion.phase == "inserting"
    insertion.observe(np.eye(4), np.zeros(6), 20_000_000, .02)
    target = insertion.step(np.eye(4), .02)
    assert target[2, 3] < 0.
    assert abs(insertion.velocity[2]) <= insertion.s.insert_speed_m_s
    assert "contacted" not in insertion.status()


def test_startup_tool_rotation_does_not_rotate_insertion_axis(insertion):
    reference = np.eye(4)
    reference[:3, 3] = [.3, .2, .8]
    reference[:3, :3] = rotvec_to_matrix([.4, -.2, .3])
    insertion.start(reference, 0.)
    insertion.observe(reference, np.zeros(6), 20_000_000, .02)
    target = insertion.step(reference, .02)
    assert target[2, 3] < reference[2, 3]
    np.testing.assert_array_equal(target[:2, 3], reference[:2, 3])
    np.testing.assert_array_equal(target[:3, :3], reference[:3, :3])


@pytest.mark.parametrize("axis", [0, 1, 3, 4, 5])
@pytest.mark.parametrize("sign", [-1., 1.])
def test_all_corrections_are_simultaneous_from_start(insertion, axis, sign):
    wrench = np.array([0., 0., 2., 0., 0., 0.])
    wrench[axis] = sign*insertion.s.error_deadband[axis]*1.2
    insertion.observe(np.eye(4), wrench, 20_000_000, .02)
    insertion.step(np.eye(4), .02)
    assert insertion.velocity[2] < 0.
    assert np.sign(insertion.velocity[axis]) == -insertion.s.response_signs[axis]*sign


@pytest.mark.parametrize("axis", [0, 1, 3, 4, 5])
@pytest.mark.parametrize("sign", [-1., 1.])
def test_blocked_corrections_use_configured_signs_on_all_axes(insertion, axis, sign):
    # The user's +Y rotation sign is intentionally distinct from free admittance.
    pose = pose_at(.02)
    wrench = np.array([0., 0., 5., 0., 0., 0.])
    wrench[axis] = sign*(1. if axis < 3 else .1)
    now = enter_alignment(insertion, pose, wrench)
    insertion.step(pose, .02)
    assert np.sign(insertion.velocity[axis]) == -insertion.s.response_signs[axis]*sign
    assert insertion.velocity[2] == 0.
    assert now < 1.


def test_force_below_pause_has_no_old_contact_loss_or_sensor_sign_gate(insertion):
    insertion.observe(np.eye(4), [0., 0., -1.1, 0., 0., 0.], 20_000_000, .02)
    insertion.observe(pose_at(.001), np.zeros(6), 2_000_000_000, 2.)
    assert insertion.phase == "inserting"


@pytest.mark.parametrize("force,drives", [(4.5, True), (4.7, False)])
def test_axial_deadband_stops_drive_without_claiming_force_completion(insertion, force, drives):
    insertion.observe(np.eye(4), [0., 0., force, 0., 0., 0.], 20_000_000, .02)
    insertion.step(np.eye(4), .02)
    if drives:
        assert insertion.velocity[2] < 0.
    else:
        assert insertion.velocity[2] == 0.
    assert insertion.phase == "inserting" and not insertion.status()["completed"]


@pytest.mark.parametrize("force", [5., 5.2])
def test_pause_trigger_uses_base_fz_and_clears_all_velocity(insertion, force):
    insertion.velocity[:] = .001
    pose = pose_at(.04)
    insertion.observe(pose, [0., 0., force, 0., 0., 0.], 20_000_000, .02)
    assert insertion.phase == "cancelling" and insertion.cancel_requested
    assert insertion.pause_count == 1
    np.testing.assert_array_equal(insertion.velocity, np.zeros(6))
    np.testing.assert_array_equal(insertion.target, pose)


def test_pause_waits_for_terminal_and_fresh_stable_joints(insertion):
    pose = pose_at(.04)
    for i in range(1, 50):
        poll(insertion, pose, 5.2, i*.02, quiescent=False)
    assert insertion.phase == "cancelling" and insertion.confirm_since is None
    poll(insertion, pose, 5.2, 1.)
    stamp = (1_020_000_000,)*7
    for i in range(1, 20):
        now = 1.+i*.02
        insertion.observe(pose, [0., 0., 5.2, 0., 0., 0.], int(now*1e9), now)
        insertion.settle(pose, np.zeros(7), stamp, now,
                         quiescent=True, tolerance=.0001, duration=.2)
    assert insertion.phase == "settling"
    for i in range(20, 40):
        now = 1.+i*.02
        poll(insertion, pose, 5.2, now)
        if insertion.phase == "verifying":
            break
    assert insertion.phase == "verifying" and insertion.confirm_since is None


@pytest.mark.parametrize("depth", [.035, .04, .045])
def test_completion_requires_fresh_three_seconds_at_rest_inside_window(insertion, depth):
    pose, start = verify(insertion, depth, force=5.)
    for i in range(1, 149):
        poll(insertion, pose, 5., start+i*.02)
    assert insertion.phase == "verifying"
    end = confirm(insertion, pose, start+148*.02, force=5.)
    assert end-start >= 3.
    assert insertion.phase == "completed"
    assert insertion.status()["confirmation_elapsed_sec"] == 3.
    np.testing.assert_array_equal(insertion.target, pose)
    # Completed fixed hold is not restarted by unloading.
    poll(insertion, pose, 0., end+.02)
    assert insertion.phase == "completed"


def test_repeated_force_sample_cannot_prove_three_seconds(insertion):
    pose, start = verify(insertion)
    stamp = insertion.last_force_stamp
    for i in range(1, 165):
        poll(insertion, pose, 5.2, start+i*.02, stamp=stamp)
    assert insertion.phase == "verifying" and insertion.confirm_since is None


@pytest.mark.parametrize("force", [4., 4.5, 4.999])
def test_four_to_five_newtons_holds_and_resets_confirmation(insertion, force):
    pose, start = verify(insertion)
    for i in range(1, 90):
        poll(insertion, pose, 5.2, start+i*.02)
    poll(insertion, pose, force, start+1.8)
    assert insertion.phase == "verifying" and insertion.confirm_since is None
    np.testing.assert_array_equal(insertion.velocity, np.zeros(6))
    end = confirm(insertion, pose, start+1.8)
    assert end-start >= 4.8


def test_low_force_resumes_only_after_stop_and_reanchors_target(insertion):
    pose = pose_at(.039)
    poll(insertion, pose, 5.2, .02, quiescent=False)
    poll(insertion, pose, 3.9, .04, quiescent=False)
    assert insertion.phase == "cancelling"
    for i in range(3, 40):
        now = i*.02
        poll(insertion, pose, 3.9, now)
        if insertion.resume_count:
            break
    assert insertion.phase == "inserting" and insertion.resume_count == 1
    np.testing.assert_array_equal(insertion.target, pose)
    np.testing.assert_array_equal(insertion.velocity, np.zeros(6))
    assert insertion.progress_since == now
    assert insertion.reference[2, 3] == 0.  # Original stroke reference is preserved.
    target = insertion.step(pose, .02)
    assert 0. < pose[2, 3]-target[2, 3] <= .02*insertion.s.insert_speed_m_s


def test_repeated_pause_requires_a_new_full_confirmation_interval(insertion):
    pose, start = verify(insertion)
    for i in range(1, 100):
        poll(insertion, pose, 5.2, start+i*.02)
    for i in range(100, 113):
        poll(insertion, pose, 3.9, start+i*.02)
    assert insertion.phase == "inserting"
    for i in range(113, 152):
        poll(insertion, pose, 5.2, start+i*.02)
        if insertion.phase == "verifying":
            break
    assert insertion.pause_count == 2 and insertion.confirm_since is None
    end = confirm(insertion, pose, start+i*.02)
    assert insertion.phase == "completed" and end-start > 5.


def test_joint_motion_resets_force_confirmation(insertion):
    pose, start = verify(insertion)
    for i in range(1, 150):
        poll(insertion, pose, 5.2, start+i*.02)
    poll(insertion, pose, 5.2, start+3., joints=np.full(7, .001))
    assert insertion.phase == "settling" and insertion.confirm_since is None


def test_input_gap_cannot_count_as_continuous_stopped_force(insertion):
    pose, start = verify(insertion)
    poll(insertion, pose, 5.2, start+.02)
    poll(insertion, pose, 5.2, start+.22)
    assert insertion.phase == "settling" and insertion.confirm_since is None


def test_force_time_cannot_be_faked_by_wall_clock_progress(insertion):
    pose, start = verify(insertion)
    initial = insertion.last_force_stamp
    for i in range(1, 165):
        poll(insertion, pose, 5.2, start+i*.02, stamp=initial+i*1_000_000)
    assert insertion.phase == "verifying"  # Only 164 ms of force acquisitions.


def test_stable_force_before_35mm_enters_alignment_instead_of_finishing(insertion):
    pose = pose_at(.0349)
    now = enter_alignment(insertion, pose, [0., 0., 5., 0., 0., 0.])
    for i in range(1, 200):
        poll(insertion, pose, 5., now+i*.02)
        insertion.step(pose, .02)
    assert insertion.phase == "aligning"
    assert insertion.confirm_since is None
    assert insertion.velocity[2] == 0.


def enter_alignment(c, pose, wrench):
    for i in range(1, 40):
        now = i*.02
        poll(c, pose, wrench[2], now, wrench=wrench)
        if c.phase == "aligning":
            c.cancel_requested = False
            return now
    pytest.fail("did not reach active alignment")


def test_alignment_preserves_corrections_while_axial_target_is_held(insertion):
    pose = pose_at(.02)
    now = enter_alignment(insertion, pose, [1., 0., 5., 0., -.2, 0.])
    target = insertion.step(pose, .02)
    assert target[0, 3] != pose[0, 3]
    assert not np.array_equal(target[:3, :3], pose[:3, :3])
    assert target[2, 3] == pose[2, 3]
    assert insertion.status()["force_control_active"]
    assert insertion.status()["axial_hold_active"]
    assert not insertion.status()["aligned"]
    # No Z progress for >5 s is intentional here, not a stalled-insertion fault.
    for i in range(1, 280):
        poll(insertion, pose, 5., now+i*.02, wrench=[1., 0., 5., 0., -.2, 0.])
    assert insertion.phase == "aligning"


def test_user_axial_hold_preserves_zero_z_for_overload_and_underload(insertion):
    pose = pose_at(.02)
    now = enter_alignment(insertion, pose, [0., 0., 6., 0., 0., 0.])
    assert insertion.step(pose, .02)[2, 3] == pose[2, 3]
    assert insertion.velocity[2] == 0.
    poll(insertion, pose, 4.5, now+.02)
    insertion.velocity[2] = -.002  # An old downward velocity must not survive.
    before = insertion.target[2, 3]
    assert insertion.step(pose, .02)[2, 3] == before
    assert insertion.velocity[2] == 0.


def test_axial_resume_requires_both_low_force_and_small_residuals(insertion):
    pose = pose_at(.02)
    now = enter_alignment(insertion, pose, [1., 0., 5., 0., 0., 0.])
    poll(insertion, pose, 3., now+.02, wrench=[1., 0., 3., 0., 0., 0.])
    assert insertion.phase == "aligning"
    poll(insertion, pose, 3., now+.04, quiescent=False)
    assert insertion.phase == "aligning"
    for i in range(3, 16):
        poll(insertion, pose, 3., now+i*.02, quiescent=False)
        if insertion.phase == "cancelling":
            break
    assert insertion.phase == "cancelling" and insertion.stop_destination == "inserting"
    for i in range(i+1, i+30):
        poll(insertion, pose, 3., now+i*.02)
        if insertion.phase == "inserting":
            break
    assert insertion.phase == "inserting"
    np.testing.assert_array_equal(insertion.target, pose)
    assert insertion.reference[2, 3] == 0.
    assert insertion.step(pose, .02)[2, 3] < pose[2, 3]


@pytest.mark.parametrize("axis", [0, 1, 3, 4, 5])
def test_depth_and_axial_force_do_not_complete_with_large_residual(insertion, axis):
    pose = pose_at(.04)
    wrench = np.array([0., 0., 5., 0., 0., 0.])
    wrench[axis] = 1. if axis < 3 else .1
    now = enter_alignment(insertion, pose, wrench)
    for i in range(1, 200):
        poll(insertion, pose, 5., now+i*.02, wrench=wrench)
    assert insertion.phase == "aligning"
    assert not insertion.status()["completed"]
    # After correction, the same depth/force may start a new stopped confirmation.
    poll(insertion, pose, 5., now+4., quiescent=False)
    assert insertion.phase == "cancelling" and insertion.stop_destination == "verifying"


@pytest.mark.parametrize("axis", [0, 1, 3, 4, 5])
def test_residual_rise_during_confirmation_resumes_alignment(insertion, axis):
    pose, start = verify(insertion)
    for i in range(1, 100):
        poll(insertion, pose, 5.2, start+i*.02)
    wrench = np.array([0., 0., 5.2, 0., 0., 0.])
    wrench[axis] = 1.2 if axis < 3 else .12
    for i in range(100, 113):
        poll(insertion, pose, 5.2, start+i*.02, wrench=wrench)
    assert insertion.phase == "aligning"
    assert insertion.confirm_since is None
    assert insertion.verify_started is None
    assert not insertion.status()["completed"]


def test_alignment_has_its_own_bounded_deadline(insertion):
    pose = pose_at(.02)
    start = enter_alignment(insertion, pose, [0., 0., 5., 0., 0., 0.])
    with pytest.raises(ValueError, match="alignment timeout"):
        poll(insertion, pose, 5., start+insertion.s.alignment_timeout_sec+.02)


def test_bad_residual_during_cancel_prevents_entry_to_verification(insertion):
    pose = pose_at(.04)
    poll(insertion, pose, 5., .02, quiescent=False)
    assert insertion.stop_destination == "verifying"
    for i in range(2, 30):
        poll(insertion, pose, 5., i*.02, wrench=[0., 0., 5., 0., .1, 0.])
        if insertion.phase == "aligning":
            break
    assert insertion.phase == "aligning" and insertion.confirm_since is None


def test_depth_alone_does_not_complete(insertion):
    with pytest.raises(ValueError, match="maximum stroke reached before force confirmation"):
        insertion.observe(pose_at(.045), np.zeros(6), 20_000_000, .02)
    assert insertion.phase != "completed"


def test_next_command_cannot_cross_45mm(insertion):
    insertion.target = pose_at(.04499)
    actual = pose_at(.0449)
    insertion.observe(actual, np.zeros(6), 20_000_000, .02)
    with pytest.raises(ValueError, match="maximum stroke"):
        insertion.step(actual, .02)


def test_stop_deadline_does_not_count_three_second_force_observation(insertion):
    pose, start = verify(insertion)
    confirm(insertion, pose, start)
    assert insertion.phase == "completed"


def test_missing_action_terminal_has_a_deadline(insertion):
    pose = pose_at(.04)
    poll(insertion, pose, 5.2, .02, quiescent=False)
    with pytest.raises(ValueError, match="force-pause stop not confirmed"):
        poll(insertion, pose, 5.2, 3.1, quiescent=False)


def test_four_to_five_wait_is_bounded_and_not_a_progress_fault(insertion):
    pose, start = verify(insertion)
    with pytest.raises(ValueError, match="stopped-force verification timeout"):
        for i in range(1, 600):
            poll(insertion, pose, 4.5, start+i*.02)


def test_tracking_limit_status_serializes_and_recovers(insertion):
    current = np.eye(4)
    insertion.target[2, 3] = -insertion.s.max_tracking_lead_m
    insertion.observe(current, np.zeros(6), 20_000_000, .02)
    held = insertion.step(current, .02)
    assert json.loads(json.dumps(insertion.status(), allow_nan=False))["tracking_limited"] is True
    np.testing.assert_array_equal(insertion.velocity, np.zeros(6))
    insertion.observe(held, np.zeros(6), 40_000_000, .04)
    target = insertion.step(held, .02)
    assert json.loads(json.dumps(insertion.status(), allow_nan=False))["tracking_limited"] is False
    assert target[2, 3] < held[2, 3]


@pytest.mark.parametrize("axis", range(6))
def test_hard_load_limits_remain_active(insertion, axis):
    wrench = np.zeros(6)
    wrench[axis] = (insertion.s.max_lateral_force_n if axis < 2 else
                    insertion.s.max_axial_force_n if axis == 2 else insertion.s.max_sensor_torque_nm)
    with pytest.raises(ValueError, match="force limit|torque limit"):
        insertion.observe(np.eye(4), wrench, 20_000_000, .02)


@pytest.mark.parametrize("axis", [0, 1])
def test_lateral_envelope_is_relative_to_original_start(insertion, axis):
    pose = np.eye(4)
    pose[axis, 3] = insertion.s.max_lateral_m+.0001
    with pytest.raises(ValueError, match="lateral travel"):
        insertion.validate_pose(pose)


def test_actual_stroke_and_orientation_limits(insertion):
    with pytest.raises(ValueError, match="maximum stroke"):
        insertion.validate_pose(pose_at(.045001))
    with pytest.raises(ValueError, match="retreated"):
        insertion.validate_pose(pose_at(-.0011))
    pose = np.eye(4)
    pose[:3, :3] = rotvec_to_matrix([0., insertion.s.max_rotation_rad+.001, 0.])
    with pytest.raises(ValueError, match="orientation"):
        insertion.validate_pose(pose)


def test_running_stall_and_total_timeout_remain_active(insertion):
    with pytest.raises(ValueError, match="stalled"):
        insertion.observe(np.eye(4), np.zeros(6), 6_000_000_000, 6.)
    with pytest.raises(ValueError, match="task timeout"):
        insertion.observe(np.eye(4), np.zeros(6), 130_000_000_000, 130.)


@pytest.mark.parametrize("axis", [0, 1, 3, 4, 5])
@pytest.mark.parametrize("sign", [-1., 1.])
def test_hysteresis_band_keeps_inserting_and_correcting(insertion, axis, sign):
    wrench = np.zeros(6)
    tolerance = insertion.s.lateral_force_tolerance_n if axis < 3 else insertion.s.torque_tolerance_nm
    entry = insertion.s.alignment_enter_force_n if axis < 3 else insertion.s.alignment_enter_torque_nm
    wrench[axis] = sign*(tolerance+entry)/2
    for i in range(1, 35):
        insertion.observe(np.eye(4), wrench, i*20_000_000, i*.02)
        insertion.step(np.eye(4), .02)
    assert insertion.phase == "inserting" and insertion.pause_count == 0
    assert not insertion.aligned
    assert not insertion.alignment_entry_exceeded
    assert insertion.velocity[axis] != 0. and insertion.velocity[2] < 0.


@pytest.mark.parametrize("axis", [0, 1, 3, 4, 5])
@pytest.mark.parametrize("sign", [-1., 1.])
def test_entry_needs_point_two_seconds_on_each_axis(insertion, axis, sign):
    wrench = np.zeros(6)
    wrench[axis] = sign*(1.2 if axis < 3 else .12)
    for i in range(1, 11):
        insertion.observe(np.eye(4), wrench, i*20_000_000, i*.02)
        assert insertion.phase == "inserting"  # First through last sample spans 0.18 s.
    insertion.observe(np.eye(4), wrench, 240_000_000, .24)
    assert insertion.phase == "cancelling" and insertion.stop_destination == "aligning"
    assert insertion.pause_count == 1


def test_entry_threshold_is_strict_and_a_good_sample_restarts_window(insertion):
    for i in range(1, 11):
        insertion.observe(np.eye(4), [1.2, 0., 0., 0., 0., 0.], i*20_000_000, i*.02)
    insertion.observe(np.eye(4), [1., 0., 0., 0., .10, 0.], 220_000_000, .22)
    assert insertion.switch_windows["enter"]["samples"] == 0
    for i in range(12, 22):
        insertion.observe(np.eye(4), [1.2, 0., 0., 0., 0., 0.], i*20_000_000, i*.02)
        assert insertion.phase == "inserting"
    insertion.observe(np.eye(4), [1.2, 0., 0., 0., 0., 0.], 460_000_000, .46)
    assert insertion.phase == "cancelling"


def test_cached_force_cannot_confirm_entry(insertion):
    for i in range(1, 45):
        insertion.observe(np.eye(4), [1.2, 0., 0., 0., 0., 0.], 20_000_000, i*.02)
    assert insertion.phase == "inserting"
    assert not insertion.switch_windows["enter"]["confirmed"]


@pytest.mark.parametrize("gap_clock", ["source", "wall"])
def test_source_or_wall_gap_restarts_entry_confirmation(insertion, gap_clock):
    wrench = [1.2, 0., 0., 0., 0., 0.]
    insertion.observe(np.eye(4), wrench, 20_000_000, .02)
    stamp, now = (220_000_000, .04) if gap_clock == "source" else (40_000_000, .22)
    for i in range(10):
        insertion.observe(np.eye(4), wrench, stamp+i*20_000_000, now+i*.02)
        assert insertion.phase == "inserting"
    assert insertion.switch_windows["enter"]["samples"] == 10


def test_fast_callbacks_with_slow_force_clock_cannot_confirm_entry(insertion):
    for i in range(1, 45):
        insertion.observe(np.eye(4), [1.2, 0., 0., 0., 0., 0.], i*1_000_000, i*.02)
    assert insertion.phase == "inserting"
    assert insertion.switch_windows["enter"]["elapsed_sec"] < .05


def test_axial_pause_and_hard_limits_bypass_pending_entry_confirmation(insertion):
    insertion.observe(np.eye(4), [1.2, 0., 0., 0., 0., 0.], 20_000_000, .02)
    assert insertion.phase == "inserting"
    insertion.observe(np.eye(4), [1.2, 0., 5., 0., 0., 0.], 40_000_000, .04)
    assert insertion.phase == "cancelling" and insertion.cancel_requested
    with pytest.raises(ValueError, match="lateral force limit"):
        insertion.observe(np.eye(4), [insertion.s.max_lateral_force_n, 0., 5., 0., 0., 0.],
                          60_000_000, .06)


def test_resume_window_restarts_on_residual_or_axial_condition_break(insertion):
    pose = pose_at(.02)
    start = enter_alignment(insertion, pose, [0., 0., 5., 0., 0., 0.])
    good = [.5, -.5, 3., .05, -.05, .05]
    for i in range(1, 10):
        poll(insertion, pose, 3., start+i*.02, wrench=good, quiescent=False)
        assert insertion.phase == "aligning"
    bad_force = insertion.s.lateral_force_tolerance_n+.03
    poll(insertion, pose, 3., start+.2, wrench=[bad_force, 0., 3., 0., 0., 0.], quiescent=False)
    assert insertion.switch_windows["resume"]["samples"] == 0
    for i in range(11, 20):
        poll(insertion, pose, 3., start+i*.02, wrench=good, quiescent=False)
    poll(insertion, pose, 4., start+.4, quiescent=False)
    assert insertion.switch_windows["resume"]["samples"] == 0  # Fz must be strictly below 4.
    for i in range(21, 31):
        poll(insertion, pose, 3., start+i*.02, wrench=good, quiescent=False)
        assert insertion.phase == "aligning"
    poll(insertion, pose, 3., start+.66, wrench=good, quiescent=False)
    assert insertion.phase == "cancelling" and insertion.stop_destination == "inserting"


@pytest.mark.parametrize("wrench", [(.55, .55, 3., .055, .055, .055),
                                    (.55, .35, 3., .055, .075, .055)])
def test_independent_axis_tolerances_gate_global_resume(insertion, wrench):
    settings = replace(insertion.s, lateral_force_tolerance_by_axis_n=(.6, .45),
                       torque_tolerance_by_axis_nm=(.06, .07, .08))
    control = PegInsertionController(settings, insertion.safety)
    control.start(np.eye(4), 0.)
    pose = pose_at(.02)
    start = enter_alignment(control, pose, [0., 0., 5., 0., 0., 0.])
    for i in range(1, 18):
        poll(control, pose, 3., start+i*.02, wrench=wrench, quiescent=False)
    assert control.phase == "aligning" and not control.aligned
    assert control.switch_windows["resume"]["samples"] == 0
    assert control.status()["lateral_force_tolerance_by_axis_n"] == [.6, .45]
    assert control.status()["torque_tolerance_by_axis_nm"] == [.06, .07, .08]
    for i in range(18, 32):
        poll(control, pose, 3., start+i*.02, wrench=[.55, .35, 3., .055, .055, .055],
             quiescent=False)
        if control.phase == "cancelling":
            break
    assert control.phase == "cancelling" and control.stop_destination == "inserting"


@pytest.mark.parametrize("axis,value,should_enter", [(0, .85, False), (1, -.85, True),
                                                      (3, .115, False), (4, -.115, True)])
def test_independent_entry_thresholds(insertion, axis, value, should_enter):
    settings = replace(insertion.s, lateral_force_tolerance_by_axis_n=(.65, .6),
                       alignment_enter_force_by_axis_n=(.95, .75),
                       alignment_enter_torque_by_axis_nm=(.13, .10, .12))
    control = PegInsertionController(settings, insertion.safety)
    control.start(np.eye(4), 0.)
    wrench = np.zeros(6)
    wrench[axis] = value
    for i in range(1, 13):
        control.observe(np.eye(4), wrench, i*20_000_000, i*.02)
    assert control.alignment_entry_exceeded == should_enter
    assert control.phase == ("cancelling" if should_enter else "inserting")
    assert control.status()["alignment_enter_force_by_axis_n"] == [.95, .75]
    assert control.status()["alignment_enter_torque_by_axis_nm"] == [.13, .10, .12]


def test_repeated_force_does_not_resume_alignment(insertion):
    pose = pose_at(.02)
    start = enter_alignment(insertion, pose, [0., 0., 5., 0., 0., 0.])
    stamp = int(round((start+.02)*1e9))
    for i in range(1, 45):
        poll(insertion, pose, 3., start+i*.02, stamp=stamp, quiescent=False)
    assert insertion.phase == "aligning"
    assert not insertion.switch_windows["resume"]["confirmed"]


def test_verification_hysteresis_band_invalidates_completion_without_chatter(insertion):
    pose, start = verify(insertion)
    force = (insertion.s.lateral_force_tolerance_n+insertion.s.alignment_enter_force_n)/2
    for i in range(1, 165):
        poll(insertion, pose, 5.2, start+i*.02, wrench=[force, 0., 5.2, 0., .06, 0.])
    assert insertion.phase == "verifying"
    assert insertion.confirm_since is None and not insertion.status()["completed"]
    assert insertion.pause_count == 1
    confirm(insertion, pose, start+164*.02)
    assert insertion.phase == "completed"


def test_recorded_half_newton_boundary_does_not_repeat_stop_cycle(insertion):
    actual = np.eye(4)
    for i in range(1, 151):
        wrench = [-.49 if i%2 else -.53, .407, .042, .009, .006, .023]
        insertion.observe(actual, wrench, i*20_000_000, i*.02)
        actual = insertion.step(actual, .02)
    assert insertion.phase == "inserting"
    assert insertion.pause_count == insertion.alignment_count == 0
    assert -actual[2, 3] > .9*insertion.s.insert_speed_m_s*150*.02
    json.dumps(insertion.status(), allow_nan=False)


@pytest.mark.parametrize("changes", [
    {"target_wrench": (5., 0., 0., 0., 0., 0.)},
    {"target_wrench": (0., 0., -5., 0., 0., 0.)},
    {"response_signs": (1., 1., 1., 1., 1., 1.)},
    {"response_signs": (1., 0., -1., 1., 1., 1.)},
    {"depth_m": float("nan")}, {"min_depth_m": .045},
    {"resume_force_n": 5.}, {"pause_force_n": 6.},
    {"force_confirm_sec": 10.}, {"verify_timeout_sec": 120.},
    {"error_deadband": (-1., 0., 0., 0., 0., 0.)},
    {"alignment_timeout_sec": 120.}, {"lateral_force_tolerance_n": .2},
    {"lateral_force_tolerance_n": 5.}, {"torque_tolerance_nm": .02},
    {"torque_tolerance_nm": .8},
    {"lateral_force_tolerance_by_axis_n": (.6,)},
    {"lateral_force_tolerance_by_axis_n": (.6, 0.)},
    {"lateral_force_tolerance_by_axis_n": (.6, .2)},
    {"lateral_force_tolerance_by_axis_n": (.6, 1.)},
    {"torque_tolerance_by_axis_nm": (.06, .07, .1)},
    {"alignment_enter_force_by_axis_n": (.9, .5)},
    {"alignment_enter_torque_by_axis_nm": (.1, .1, .8)},
    {"alignment_enter_force_n": .5}, {"alignment_enter_force_n": 5.},
    {"alignment_enter_torque_nm": .05}, {"alignment_enter_torque_nm": .8},
    {"switch_confirm_sec": 0.}, {"switch_confirm_sec": 3.},
])
def test_invalid_task_settings_are_rejected(changes):
    with pytest.raises(ValueError):
        replace(InsertionSettings(), **changes)


def test_offline_force_model_completes_inside_stroke_window():
    import importlib.util
    path = Path(__file__).resolve().parents[3]/"scripts/simulate_peg_insertion.py"
    spec = importlib.util.spec_from_file_location("insertion_simulation", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    result, trace = mod.simulate(legacy_profile())
    assert result["completed"], result
    assert not result["robot_commands_sent"]
    assert 35. <= result["final_depth_mm"] <= 45.
    assert result["status"]["confirmation_elapsed_sec"] == 3.
    assert max(row["target_depth_mm"] for row in trace) <= 45.+1e-9
    aligned_rows = [row for row in trace if row["phase"] == "aligning"]
    assert aligned_rows and aligned_rows[0]["Fz_N"] >= 5.
    assert aligned_rows[0]["depth_mm"] < 35.
    assert result["entrance_cleared"] and result["status"]["resume_count"] >= 1
    assert abs(aligned_rows[-1]["x_mm"]-aligned_rows[0]["x_mm"]) > .5
    assert result["status"]["aligned"]
