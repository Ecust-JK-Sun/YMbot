"""Force insertion, blocked-contact alignment and stopped completion; no ROS I/O."""

from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from .cartesian_force_safety_core import (
    matrix_to_rotvec, pose_matrix, rotvec_to_matrix, validate_workspace,
)
from .x_admittance_core import angle_between, vector


@dataclass(frozen=True)
class InsertionSettings:
    depth_m: float = .045
    min_depth_m: float = .035
    retreat_allowance_m: float = .001
    insert_speed_m_s: float = .002
    lateral_speed_m_s: float = .001
    angular_speed_rad_s: float = math.radians(1.)
    pause_force_n: float = 5.
    resume_force_n: float = 4.
    force_confirm_sec: float = 3.
    verify_timeout_sec: float = 10.
    alignment_timeout_sec: float = 15.
    recovery_startup_sec: float = 2.
    recovery_baseline_window_sec: float = .3
    lateral_force_tolerance_n: float = .5
    torque_tolerance_nm: float = .05
    # Zero arrays use the legacy scalar for every axis in the group.
    lateral_force_tolerance_by_axis_n: tuple = (0., 0.)
    torque_tolerance_by_axis_nm: tuple = (0., 0., 0.)
    alignment_enter_force_n: float = 1.
    alignment_enter_torque_nm: float = .10
    alignment_enter_force_by_axis_n: tuple = (0., 0.)
    alignment_enter_torque_by_axis_nm: tuple = (0., 0., 0.)
    switch_confirm_sec: float = .2
    max_lateral_m: float = .003
    max_rotation_rad: float = math.radians(2.5)
    max_tracking_lead_m: float = .001
    max_tracking_angle_rad: float = math.radians(.5)
    descent_resume_xy_tolerance_m: float = .001
    descent_resume_angle_tolerance_rad: float = math.radians(.5)
    max_axial_force_n: float = 15.
    max_lateral_force_n: float = 5.
    max_sensor_torque_nm: float = .8
    max_input_age_sec: float = .15
    timeout_sec: float = 120.
    stop_timeout_sec: float = 3.
    progress_window_sec: float = 5.
    min_progress_m: float = .0002
    target_wrench: tuple = (0., 0., 5., 0., 0., 0.)
    # Opt-in terminal approach: stop/re-anchor once, then permit only base -Z.
    terminal_lock_enabled: bool = False
    terminal_start_depth_m: float = .040
    terminal_stop_force_n: float = 2.
    terminal_hold_force_n: float = 1.5
    terminal_force_confirm_sec: float = .5
    terminal_lateral_force_limit_n: float = 1.5
    terminal_torque_limit_nm: float = .3
    # Fixed feedback signs must be verified against this assembly's measurements.
    response_signs: tuple = (-1., -1., -1., -1., -1., -1.)
    error_deadband: tuple = (.3, .3, 0., .03, .03, .03)

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            if name == "terminal_lock_enabled":
                if not isinstance(getattr(self, name), bool):
                    raise ValueError(f"insertion_{name} must be a boolean")
            elif name in ("target_wrench", "response_signs", "error_deadband"):
                values = vector(getattr(self, name), 6, name)
                object.__setattr__(self, name, tuple(float(v) for v in values))
            elif name in ("lateral_force_tolerance_by_axis_n", "torque_tolerance_by_axis_nm",
                          "alignment_enter_force_by_axis_n", "alignment_enter_torque_by_axis_nm"):
                size = len(self.__dataclass_fields__[name].default)
                values = vector(getattr(self, name), size, "insertion_" + name)
                if np.any(values) and not np.all(values > 0.):
                    raise ValueError(f"insertion_{name} must be all positive or all zero for scalar fallback")
                object.__setattr__(self, name, tuple(float(v) for v in values))
            else:
                value = getattr(self, name)
                if not math.isfinite(value) or value <= 0:
                    raise ValueError(f"insertion_{name} must be positive and finite")
        if self.target_wrench[2] <= 0 or any(self.target_wrench[i] for i in (0, 1, 3, 4, 5)):
            raise ValueError("insertion target must be [0, 0, +force, 0, 0, 0] in base axes at sensor origin")
        if any(v not in (-1., 1.) for v in self.response_signs):
            raise ValueError("insertion_response_signs must contain six +1/-1 values")
        # Positive base Fz error must drive negative base Z when underloaded.
        if self.response_signs[2] != -1.:
            raise ValueError("-Z travel with positive base Fz requires insertion_response_signs[2]=-1")
        if any(v < 0 for v in self.error_deadband):
            raise ValueError("insertion_error_deadband must be nonnegative")
        if not self.resume_force_n < self.pause_force_n <= self.target_wrench[2] < self.max_axial_force_n:
            raise ValueError("resume force < pause force <= target force < axial force limit is required")
        axial_drive_ceiling = self.target_wrench[2] - self.error_deadband[2]
        if axial_drive_ceiling <= 0.:
            raise ValueError("insertion axial error deadband must be smaller than target force")
        if self.min_depth_m >= self.depth_m:
            raise ValueError("minimum completion depth must be smaller than maximum stroke")
        if self.force_confirm_sec >= self.verify_timeout_sec or self.verify_timeout_sec >= self.timeout_sec:
            raise ValueError("force confirmation < verification timeout < task timeout is required")
        if self.alignment_timeout_sec >= self.timeout_sec:
            raise ValueError("alignment timeout must be smaller than task timeout")
        if not self.recovery_baseline_window_sec <= self.recovery_startup_sec < self.alignment_timeout_sec:
            raise ValueError("recovery baseline window <= startup < alignment timeout is required")
        lateral_tolerances = self.lateral_recovery_tolerances
        torque_tolerances = self.torque_recovery_tolerances
        for axis, deadband, tolerance, entry, hard_limit in zip(
            ("Fx", "Fy", "Mx", "My", "Mz"), self.error_deadband[:2] + self.error_deadband[3:],
            lateral_tolerances + torque_tolerances,
            self.lateral_entry_thresholds + self.torque_entry_thresholds,
            (self.max_lateral_force_n,) * 2 + (self.max_sensor_torque_nm,) * 3,
        ):
            if not deadband <= tolerance < hard_limit:
                raise ValueError(f"insertion {axis} recovery tolerance must cover its deadband and stay below hard limit")
            if not tolerance < entry < hard_limit:
                raise ValueError(f"insertion {axis} entry threshold must exceed its recovery tolerance and stay below hard limit")
        if self.switch_confirm_sec >= min(self.stop_timeout_sec, self.alignment_timeout_sec,
                                          self.verify_timeout_sec):
            raise ValueError("switch confirmation must fit inside stop, alignment and verification deadlines")
        if self.min_progress_m >= self.depth_m or self.progress_window_sec >= self.timeout_sec:
            raise ValueError("invalid insertion progress/timeout settings")
        if (self.descent_resume_xy_tolerance_m > self.max_tracking_lead_m
                or self.descent_resume_angle_tolerance_rad > self.max_tracking_angle_rad):
            raise ValueError("insertion descent resume tolerances must fit inside tracking limits")
        if self.terminal_lock_enabled:
            if self.terminal_start_depth_m >= self.depth_m:
                raise ValueError("terminal start depth must be below maximum stroke")
            if not self.terminal_hold_force_n < self.terminal_stop_force_n <= self.target_wrench[2]:
                raise ValueError("terminal hold force < terminal stop force <= target force is required")
            # step() subtracts the error deadband before applying admittance.
            # Avoid a force equilibrium below either contact trigger: increasing
            # the target or reducing the deadband is required, not a longer timeout.
            if axial_drive_ceiling <= max(self.pause_force_n, self.terminal_stop_force_n):
                raise ValueError("terminal insertion requires target force - axial error deadband "
                                 "> max(pause force, terminal stop force)")
            if self.terminal_force_confirm_sec >= self.verify_timeout_sec:
                raise ValueError("terminal confirmation must fit inside verification timeout")
            if not max(lateral_tolerances) <= self.terminal_lateral_force_limit_n < self.max_lateral_force_n:
                raise ValueError("terminal lateral limit must cover alignment tolerance and stay below hard limit")
            if not max(torque_tolerances) <= self.terminal_torque_limit_nm < self.max_sensor_torque_nm:
                raise ValueError("terminal torque limit must cover alignment tolerance and stay below hard limit")

    @property
    def lateral_recovery_tolerances(self):
        return self._axis_thresholds(self.lateral_force_tolerance_by_axis_n, self.lateral_force_tolerance_n)

    @property
    def torque_recovery_tolerances(self):
        return self._axis_thresholds(self.torque_tolerance_by_axis_nm, self.torque_tolerance_nm)

    @property
    def lateral_entry_thresholds(self):
        return self._axis_thresholds(self.alignment_enter_force_by_axis_n, self.alignment_enter_force_n)

    @property
    def torque_entry_thresholds(self):
        return self._axis_thresholds(self.alignment_enter_torque_by_axis_nm, self.alignment_enter_torque_nm)

    @staticmethod
    def _axis_thresholds(values, scalar):
        return values if values[0] != 0. else (scalar,) * len(values)

    @classmethod
    def from_parameters(cls, parameters):
        # Old configurations and recordings can omit per-axis overrides and descent limits.
        optional = ("descent_resume_xy_tolerance_m", "descent_resume_angle_tolerance_rad",
                    "lateral_force_tolerance_n", "torque_tolerance_nm",
                    "alignment_enter_force_n", "alignment_enter_torque_nm",
                    "lateral_force_tolerance_by_axis_n", "torque_tolerance_by_axis_nm",
                    "alignment_enter_force_by_axis_n", "alignment_enter_torque_by_axis_nm")
        return cls(**{name: parameters["insertion_" + name] for name in cls.__dataclass_fields__
                      if name not in optional or "insertion_" + name in parameters})

    @classmethod
    def defaults(cls):
        settings = cls()
        return {"insertion_" + name: (list(value) if isinstance(value, tuple) else value)
                for name in cls.__dataclass_fields__ for value in (getattr(settings, name),)}


class PegInsertionController:
    """Force-error admittance with depth measured from the actual startup TCP.

    Control wrench axes are base_link; torque stays at the SENSOR origin.
    No sensor-frame contact gate is used. The signs describe the measured
    wrench response to positive Cartesian motion, not the
    free-admittance yielding sign. They must be checked on the actual assembly.
    """

    ACTIVE = ("inserting", "aligning", "recovering", "terminal")
    PAUSED = ("cancelling", "settling", "verifying")
    # A stricter exit threshold prevents repeated stop/resume at the boundary.
    TRACKING_RECOVERY_RESUME_RATIO = .8

    def __init__(self, settings, safety):
        self.s, self.safety = settings, safety
        if settings.depth_m >= safety.max_displacement_m:
            raise ValueError("maximum insertion stroke must fit strictly inside workspace")
        if settings.max_tracking_lead_m > safety.max_command_lead_m:
            raise ValueError("insertion tracking lead must not exceed Cartesian separation guard")
        if settings.max_tracking_angle_rad > safety.max_command_angle_rad:
            raise ValueError("insertion tracking angle must not exceed angular separation guard")
        if settings.max_rotation_rad > safety.max_orientation_displacement_rad:
            raise ValueError("insertion rotation must not exceed orientation workspace")
        if settings.depth_m > safety.max_correction_m:
            raise ValueError("insertion depth must fit inside per-axis correction limit")
        self.reset()

    def reset(self):
        self.phase, self.reason = "idle", "waiting for start"
        self.reference = self.target = self.hold_pose = None
        # Force-integrated XY/orientation, independent of temporary feedback holds.
        self.correction_target = None
        self.velocity = np.zeros(6)
        self.admittance_velocity = np.zeros(6)
        self.wrench = self.error = np.zeros(6)
        self.depth = 0.
        self.started = self.progress_since = self.best_depth = None
        self.last_force_stamp = None
        self.last_force_sample_mono = None
        self._clear_switch_windows()
        self.cancel_requested = False
        self.finish_requested = None
        self.settle_q = self.settle_since = self.settle_stamp = self.settle_mono = None
        self.verify_started = self.verify_last_force_stamp = None
        self.confirm_since = self.confirm_stamp = None
        self.confirm_samples = self.pause_count = self.resume_count = 0
        self.alignment_since = None
        self.alignment_count = 0
        self.stop_destination = None
        self.last_now = 0.
        self.tracking_limited = False
        self.tracking_xy_error_m = self.tracking_angle_error_rad = 0.
        self.recovery_destination = "inserting"
        self.recovery_count = 0
        self.recovery_started = self.recovery_progress_since = self.recovery_best_error = None
        self.recovery_baseline_error = None
        self.recovery_samples = deque()
        self.recovery_sample_stamp = self.recovery_sample_mono = None
        self.terminal_latched = self.terminal_contact_latched = False
        self.terminal_lock_pose = None

    def start(self, reference, now):
        self.reset()
        self.reference = pose_matrix(reference)
        self.target = self.reference.copy()
        self.correction_target = self.reference.copy()
        self.started = self.progress_since = float(now)
        self.best_depth = 0.
        self.last_now = float(now)
        self.phase = "inserting"
        self.reason = "six-axis force-error insertion; no contact gate"

    @staticmethod
    def sensor_wrench_in_base(wrench, sensor):
        raw = vector(wrench, 6, "zeroed sensor wrench")
        rotation = pose_matrix(sensor)[:3, :3]
        # Deliberately no (p_sensor-p_tcp) x F: zero torque refers to the sensor.
        return np.r_[rotation @ raw[:3], rotation @ raw[3:]]

    @property
    def aligned(self):
        """Per-axis residual tolerances at the sensor origin, in base axes."""
        return bool(np.all(np.abs(self.wrench[:2]) <= self.s.lateral_recovery_tolerances)
                    and np.all(np.abs(self.wrench[3:]) <= self.s.torque_recovery_tolerances))

    @property
    def alignment_entry_exceeded(self):
        return bool(np.any(np.abs(self.wrench[:2]) > self.s.lateral_entry_thresholds)
                    or np.any(np.abs(self.wrench[3:]) > self.s.torque_entry_thresholds))

    def _clear_switch_windows(self):
        self.switch_windows = {
            name: dict(since=None, stamp_ns=None, samples=0, elapsed_sec=0., confirmed=False)
            for name in ("enter", "resume", "descent", "lock")}

    def _update_switch_windows(self, force_stamp, now):
        """Qualify force conditions using distinct, continuous acquired samples.

        Both source timestamps and monotonic elapsed time must span the window.
        A callback repeating cached data never advances either confirmation.
        """
        previous = self.last_force_stamp
        fresh = previous is None or force_stamp > previous
        wall_continuous = (self.last_force_sample_mono is not None
                           and 0 <= now-self.last_force_sample_mono <= self.s.max_input_age_sec)
        continuous = (wall_continuous and previous is not None
                      and 0 < (force_stamp-previous)/1e9 <= self.s.max_input_age_sec)
        force_ready = self.wrench[2] < self.s.resume_force_n and self.aligned
        conditions = {"enter": self.alignment_entry_exceeded,
                      "resume": force_ready,
                      "descent": (self.phase in ("settling", "verifying") and force_ready
                                  and self.descent_pose_in_tolerance),
                      "lock": self.aligned}
        for name, condition in conditions.items():
            window = self.switch_windows[name]
            if not condition or not wall_continuous or (fresh and not continuous):
                window.update(since=None, stamp_ns=None, samples=0, elapsed_sec=0., confirmed=False)
            if not condition or not fresh:
                continue
            if window["since"] is None:
                window.update(since=now, stamp_ns=int(force_stamp), samples=1)
            else:
                window["samples"] += 1
                window["elapsed_sec"] = min(now-window["since"],
                                             (force_stamp-window["stamp_ns"])/1e9)
                window["confirmed"] = bool(window["elapsed_sec"] >= self.s.switch_confirm_sec)
        if fresh:
            self.last_force_sample_mono = now

    def _switch_ready(self, name):
        return self.switch_windows[name]["confirmed"]

    @property
    def in_completion_window(self):
        return self.s.min_depth_m - 1e-12 <= self.depth <= self.s.depth_m + 1e-12

    @property
    def completion_ready(self):
        if self.s.terminal_lock_enabled:
            return bool(self.terminal_contact_latched and self.in_terminal_completion_window
                        and self.wrench[2] >= self.s.terminal_stop_force_n)
        return bool(self.in_completion_window and self.aligned
                    and self.wrench[2] >= self.s.pause_force_n)

    @property
    def in_terminal_completion_window(self):
        return bool(max(self.s.min_depth_m, self.s.terminal_start_depth_m) - 1e-12
                    <= self.depth <= self.s.depth_m + 1e-12)

    def _check_terminal_loads(self):
        if np.any(np.abs(self.wrench[:2]) >= self.s.terminal_lateral_force_limit_n):
            raise ValueError("terminal lateral force limit; stopped without correction")
        if np.any(np.abs(self.wrench[3:]) >= self.s.terminal_torque_limit_nm):
            raise ValueError("terminal torque limit; stopped without correction")

    def _observe_terminal(self, current, now):
        target_depth = float(self.reference[2, 3] - self.target[2, 3])
        if not self.terminal_latched:
            # Clamp pre-terminal targets at the boundary. Actual feedback can lag
            # the last validated target, so fence old plans when either reaches it.
            if max(self.depth, target_depth) < self.s.terminal_start_depth_m - 1e-12:
                return
            self.terminal_latched = True
            self._check_terminal_loads()
            self.terminal_contact_latched = bool(self.wrench[2] >= self.s.terminal_stop_force_n)
            self._request_stop(current, now,
                               "verifying" if self.terminal_contact_latched else "terminal",
                               "terminal depth reached; stopping all correction before locked approach")
            return
        if self.wrench[2] >= self.s.terminal_stop_force_n:
            if not self.terminal_contact_latched:
                self.terminal_contact_latched = True
                if self.phase == "terminal":
                    self._request_stop(current, now, "verifying",
                                       "terminal axial contact; stopping all motion for confirmation")
                else:
                    self.stop_destination = "verifying"
            return
        if self.phase == "terminal":
            if self.depth >= self.s.depth_m:
                raise ValueError("terminal maximum stroke reached without contact confirmation")
            if self.depth >= self.best_depth + self.s.min_progress_m:
                self.best_depth, self.progress_since = self.depth, now
            elif now - self.progress_since >= self.s.progress_window_sec:
                raise ValueError("terminal insertion stalled; stopped without correction")

    def _request_stop(self, current, now, destination, reason):
        # Adapter fences ready/in-flight IK and waits for every old action terminal.
        # No new five-axis correction may reuse an old downward trajectory.
        self.phase, self.reason = "cancelling", reason
        self.stop_destination = destination
        self.velocity.fill(0.)
        self.admittance_velocity.fill(0.)
        self.hold_pose = self.target = current.copy()
        self.cancel_requested = True
        self.finish_requested = now
        self.settle_q = self.settle_since = self.settle_stamp = self.settle_mono = None
        self.verify_started = self.verify_last_force_stamp = None
        self.confirm_since = self.confirm_stamp = None
        self.confirm_samples = 0
        self._clear_switch_windows()
        self.tracking_limited = False
        self.pause_count += 1

    def _resume(self, current, now, phase):
        if phase == "inserting":
            if not self.descent_pose_in_tolerance:
                self.recovery_destination, phase = "inserting", "recovering"
            elif not self._switch_ready("descent"):
                return
        elif phase == "aligning" and self.tracking_error_ratio > 1.:
            self.recovery_destination, phase = phase, "recovering"
        self.phase = phase
        self.reason = {"aligning": "blocked contact: correcting XY and orientation; no further -Z drive",
                       "inserting": "unloaded and aligned; resumed -Z insertion",
                       "recovering": "tracking recovery: bounded XY/orientation return; Z held, force integration paused"}[phase]
        self.target = pose_matrix(current)
        # Start commands at the stopped feedback (including a fresh Z), but do
        # not turn its XY/orientation execution error into a new force target.
        # step() returns to the saved target at the existing velocity limits.
        self.hold_pose = None
        self.velocity.fill(0.)
        self.admittance_velocity.fill(0.)
        self.tracking_limited = False
        self.progress_since, self.best_depth = now, self.depth
        self.verify_started = self.verify_last_force_stamp = None
        self.confirm_since = self.confirm_stamp = None
        self.confirm_samples = 0
        self._clear_switch_windows()
        self.stop_destination = None
        if phase == "aligning":
            self.alignment_since = now
            self.alignment_count += 1
        elif phase == "inserting":
            self.alignment_since = None
            self.resume_count += 1
        else:
            self.recovery_count += 1
            self.recovery_started = now
            self.recovery_progress_since = self.recovery_best_error = None
            self.recovery_baseline_error = None
            self.recovery_samples.clear()
            self.recovery_sample_stamp = self.recovery_sample_mono = None

    @property
    def tracking_error_ratio(self):
        return max(self.tracking_xy_error_m/self.s.max_tracking_lead_m,
                   self.tracking_angle_error_rad/self.s.max_tracking_angle_rad)

    @property
    def descent_pose_in_tolerance(self):
        return (self.tracking_xy_error_m <= self.s.descent_resume_xy_tolerance_m
                and self.tracking_angle_error_rad <= self.s.descent_resume_angle_tolerance_rad)

    def _request_recovery(self, current, now):
        self.recovery_destination = self.phase
        self._request_stop(current, now, "recovering",
                           "saved correction target outside tracking window; stopping before bounded recovery")

    def _observe_recovery(self, current, now):
        # A return to force alignment uses the existing tracking hysteresis.
        # A return to descent must first reach the tighter pose window.
        recovered = (self.descent_pose_in_tolerance if self.recovery_destination == "inserting"
                     else self.tracking_error_ratio <= self.TRACKING_RECOVERY_RESUME_RATIO)
        if recovered:
            self._request_stop(current, now, self.recovery_destination,
                               "tracking error reduced; stopping recovery before force control resumes")
            return
        if now-self.recovery_started >= self.s.alignment_timeout_sec:
            raise ValueError("insertion tracking recovery timeout")
        if self.recovery_baseline_error is None:
            self._capture_recovery_baseline(now)
            return
        # Reuse the existing progress window, normalized so rotation-only
        # recovery also needs actual feedback improvement. Do not credit targets.
        improvement = self.s.min_progress_m/self.s.max_tracking_lead_m
        if self.tracking_error_ratio <= self.recovery_best_error-improvement:
            self.recovery_best_error = self.tracking_error_ratio
            self.recovery_progress_since = now
        elif now-self.recovery_progress_since >= self.s.progress_window_sec:
            raise ValueError("insertion tracking recovery stalled: insufficient actual tracking-error reduction")

    def _capture_recovery_baseline(self, now):
        """One fixed baseline after bounded startup; never roll it upward."""
        stamp, previous = self.last_force_stamp, self.recovery_sample_stamp
        fresh = stamp is not None and (previous is None or stamp > previous)
        if fresh:
            continuous = (previous is not None
                          and 0 < (stamp-previous)/1e9 <= self.s.max_input_age_sec
                          and 0 <= now-self.recovery_sample_mono <= self.s.max_input_age_sec)
            if not continuous:
                self.recovery_samples.clear()
            self.recovery_sample_stamp, self.recovery_sample_mono = stamp, now
            self.recovery_samples.append((now, stamp, self.tracking_error_ratio))
            cutoff = now-self.s.recovery_baseline_window_sec
            # Keep one point at/before cutoff for a time-weighted window mean.
            while len(self.recovery_samples) > 1 and self.recovery_samples[1][0] <= cutoff:
                self.recovery_samples.popleft()
            first = self.recovery_samples[0]
            if (now-self.recovery_started >= self.s.recovery_startup_sec
                    and now-first[0] >= self.s.recovery_baseline_window_sec-1e-9
                    and (stamp-first[1])/1e9 >= self.s.recovery_baseline_window_sec-1e-9):
                times = np.array([row[0] for row in self.recovery_samples])
                errors = np.array([row[2] for row in self.recovery_samples])
                inside = times > cutoff
                x = np.r_[cutoff, times[inside]]
                y = np.r_[np.interp(cutoff, times, errors), errors[inside]]
                self.recovery_baseline_error = float(np.trapz(y, x)/self.s.recovery_baseline_window_sec)
                self.recovery_best_error = self.recovery_baseline_error
                self.recovery_progress_since = now
                return
        if now-self.recovery_started >= self.s.recovery_startup_sec+self.s.progress_window_sec:
            raise ValueError("insertion tracking recovery baseline not ready: insufficient fresh feedback")

    def validate_pose(self, pose):
        validate_workspace(pose, self.reference, self.safety)
        delta = pose[:3, 3] - self.reference[:3, 3]
        depth = -float(delta[2])
        if depth > self.s.depth_m + 1e-12:
            raise ValueError("insertion actual/target depth exceeds maximum stroke")
        if depth < -self.s.retreat_allowance_m:
            raise ValueError("insertion retreated past startup allowance")
        if np.linalg.norm(delta[:2]) > self.s.max_lateral_m:
            raise ValueError("insertion lateral travel limit")
        if angle_between(pose[:3, :3], self.reference[:3, :3]) > self.s.max_rotation_rad:
            raise ValueError("insertion orientation travel limit")

    def observe(self, current, wrench, force_stamp, now):
        """Check every control tick, including repeated batches and hold phases."""
        if self.reference is None:
            return
        current = pose_matrix(current)
        self.validate_pose(current)
        self.wrench = vector(wrench, 6, "sensor-origin base wrench")
        self.last_now = float(now)
        self.error = np.asarray(self.s.target_wrench) - self.wrench
        if abs(self.wrench[2]) >= self.s.max_axial_force_n:
            raise ValueError("insertion axial force limit")
        if np.any(np.abs(self.wrench[:2]) >= self.s.max_lateral_force_n):
            raise ValueError("insertion lateral force limit")
        if np.any(np.abs(self.wrench[3:]) >= self.s.max_sensor_torque_nm):
            raise ValueError("insertion sensor-origin torque limit")
        if self.terminal_latched:
            self._check_terminal_loads()
        self.depth = float(self.reference[2, 3] - current[2, 3])
        self.tracking_xy_error_m = float(np.linalg.norm(self.correction_target[:2, 3]-current[:2, 3]))
        self.tracking_angle_error_rad = angle_between(self.correction_target[:3, :3], current[:3, :3])
        if (self.phase in ("cancelling", "settling")
                and now-self.finish_requested >= self.s.stop_timeout_sec):
            if self.terminal_latched and self.phase == "settling" and not self.terminal_contact_latched:
                raise ValueError("terminal entry not stable/aligned; stopped without correction")
            raise ValueError("insertion force-pause stop not confirmed within timeout")
        if self.phase not in self.ACTIVE + self.PAUSED:
            return
        if now - self.started >= self.s.timeout_sec:
            raise ValueError("insertion task timeout")
        if (self.verify_started is not None
                and now-self.verify_started >= self.s.verify_timeout_sec):
            raise ValueError("insertion stopped-force verification timeout")
        if self.last_force_stamp is not None and force_stamp < self.last_force_stamp:
            raise ValueError("insertion force timestamp moved backwards")
        self._update_switch_windows(force_stamp, now)
        self.last_force_stamp = force_stamp
        if self.s.terminal_lock_enabled:
            self._observe_terminal(current, now)
            if self.terminal_latched:
                return
        if self.phase not in self.ACTIVE:
            return
        if self.phase == "recovering":
            self._observe_recovery(current, now)
            return  # Intentional Z hold uses tracking-error progress instead.
        if self.phase == "aligning":
            if self.completion_ready:
                self._request_stop(current, now, "verifying", "stroke and residuals ready; stopping for confirmation")
            elif self._switch_ready("resume"):
                self._request_stop(current, now, "inserting", "contact relieved; stopping correction before -Z resume")
            elif self.tracking_error_ratio > 1.:
                self._request_recovery(current, now)
            elif self.depth >= self.s.depth_m and self.wrench[2] < self.s.pause_force_n:
                raise ValueError("insertion maximum stroke reached before force confirmation")
            elif now - self.alignment_since >= self.s.alignment_timeout_sec:
                raise ValueError("insertion alignment timeout: contact not relieved within deadline")
            return  # Intentional axial hold is not a depth-progress failure.
        if self.wrench[2] >= self.s.pause_force_n or self._switch_ready("enter"):
            destination = "verifying" if self.completion_ready else "aligning"
            self._request_stop(current, now, destination,
                               "contact/residual threshold reached; cancelling old insertion actions")
            return
        if self.depth >= self.s.depth_m:
            raise ValueError("insertion maximum stroke reached before force confirmation")
        if self.tracking_error_ratio > 1.:
            self._request_recovery(current, now)
            return
        if self.depth >= self.best_depth + self.s.min_progress_m:
            self.best_depth, self.progress_since = self.depth, now
        elif now - self.progress_since >= self.s.progress_window_sec:
            raise ValueError("insertion stalled: insufficient actual depth progress")

    def step(self, current, dt):
        if self.phase not in self.ACTIVE:
            return self.target.copy()
        if not math.isfinite(dt) or dt <= 0 or dt > .1:
            raise ValueError("invalid insertion integration interval")
        error = np.sign(self.error) * np.maximum(
            np.abs(self.error) - np.asarray(self.s.error_deadband), 0.)
        inverse = np.array([self.safety.force_inv_mass] * 3 + [self.safety.torque_inv_inertia] * 3)
        damping = np.array([self.safety.force_damping] * 3 + [self.safety.torque_damping] * 3)
        velocity = (self.admittance_velocity + dt * inverse * np.asarray(self.s.response_signs) * error) / (
            1. + dt * damping)
        caps = np.minimum(
            [self.s.lateral_speed_m_s, self.s.lateral_speed_m_s, self.s.insert_speed_m_s]
            + [self.s.angular_speed_rad_s] * 3,
            [self.safety.max_speed_m_s] * 3 + [self.safety.max_angular_speed_rad_s] * 3,
        )
        velocity = np.clip(velocity, -caps, caps)
        recovering = self.phase == "recovering"
        if recovering:
            velocity.fill(0.)  # Recover the saved target without integrating load.
        if self.phase == "aligning":
            # Preserve the user's axial hold: XY and rotations remain active.
            velocity[2] = 0.0
        if self.phase == "terminal":
            velocity[[0, 1, 3, 4, 5]] = 0.
        desired = self.target.copy()
        desired[:2, 3] = self.correction_target[:2, 3]
        desired[:3, :3] = self.correction_target[:3, :3]
        desired[:3, 3] += dt * velocity[:3]
        desired[:3, :3] = rotvec_to_matrix(dt * velocity[3:]) @ desired[:3, :3]
        if self.phase == "terminal":
            desired[:2, 3] = self.terminal_lock_pose[:2, 3]
            desired[:3, :3] = self.terminal_lock_pose[:3, :3]
        elif self.s.terminal_lock_enabled and not self.terminal_latched:
            desired[2, 3] = max(desired[2, 3],
                                self.reference[2, 3] - self.s.terminal_start_depth_m)
        self.validate_pose(desired)
        result = self._advance_target(current, desired, dt, caps, velocity,
                                      check_destination=not recovering)
        if not self.tracking_limited:
            self.correction_target = desired
        return result

    def _advance_target(self, current, desired, dt, caps, velocity, *, check_destination):
        # Recovery and new force-driven motion share one speed budget. Keep
        # admittance velocity separate so recovery cannot feed its own integrator.
        proposed = self.target.copy()
        translation = np.clip(desired[:3, 3]-self.target[:3, 3], -dt*caps[:3], dt*caps[:3])
        rotation = matrix_to_rotvec(desired[:3, :3] @ self.target[:3, :3].T)
        rotation /= max(1., float(np.max(np.abs(rotation)/(dt*caps[3:]))))
        proposed[:3, 3] += translation
        proposed[:3, :3] = rotvec_to_matrix(rotation) @ proposed[:3, :3]
        self.validate_pose(proposed)
        # The distant saved target is a recovery destination, not a command.
        # Still enforce the original lead/angle limits on every bounded command.
        checked = (desired, proposed) if check_destination else (proposed,)
        lead = max(np.linalg.norm(pose[:3, 3] - current[:3, 3]) for pose in checked)
        angle = max(angle_between(pose[:3, :3], current[:3, :3]) for pose in checked)
        # NumPy comparisons can return np.bool_, which JSON cannot encode.
        # Keep this flag native: it also feeds the ROS integration_paused status.
        command_limited = bool(lead > self.s.max_tracking_lead_m
                               or angle > self.s.max_tracking_angle_rad)
        self.tracking_limited = self.phase == "recovering" or command_limited
        if command_limited:
            # Hold the last bounded target; do not build up a long command lead.
            self.velocity.fill(0.)
            self.admittance_velocity.fill(0.)
        else:
            self.admittance_velocity = velocity
            self.velocity = np.r_[translation, rotation]/dt
            self.target = proposed
        return self.target.copy()

    def settle(self, current, joints, stamps, now, *, quiescent, tolerance, duration):
        if self.phase not in self.PAUSED:
            return
        self.last_now = float(now)
        if self.phase == "cancelling":
            if not quiescent:
                return
            self.phase, self.reason = "settling", "old actions terminal; waiting for stable feedback"
            self.settle_stamp, self.settle_mono = tuple(stamps), now
            return
        if not quiescent:
            raise ValueError("insertion old action not terminal during stopped-force verification")
        if not all(a > b for a, b in zip(stamps, self.settle_stamp)):
            return
        continuous = (now - self.settle_mono <= self.s.max_input_age_sec
                      and all((a-b)/1e9 <= self.s.max_input_age_sec
                              for a,b in zip(stamps, self.settle_stamp)))
        self.settle_stamp, self.settle_mono = tuple(stamps), now
        if not continuous:
            self.settle_since = self.settle_q = None
            self.confirm_since = self.confirm_stamp = None
            self.confirm_samples = 0
        q = vector(joints, 7, "left joint feedback")
        if self.settle_q is None or np.max(np.abs(q-self.settle_q)) > tolerance:
            self.settle_q, self.settle_since = q.copy(), now
            self.confirm_since = self.confirm_stamp = None
            self.confirm_samples = 0
            if self.phase == "verifying":
                self.phase, self.reason = "settling", "feedback moved; reconfirming stationary hold"
                self.finish_requested = now
        elif now - self.settle_since >= duration:
            if self.terminal_latched:
                self._settle_terminal(current, now)
                return
            if self.phase == "settling":
                if self.stop_destination == "recovering":
                    self._resume(current, now, "recovering")
                    return
                if not self.aligned:
                    self._resume(current, now, "aligning")
                    return
                if self.wrench[2] < self.s.resume_force_n:
                    if not self._switch_ready("resume"):
                        return
                    self._resume(current, now, "inserting")
                    return
                if (not self.in_completion_window
                        or (self.wrench[2] < self.s.pause_force_n
                            and self.stop_destination != "verifying")):
                    self._resume(current, now, "aligning")
                    return
                self.hold_pose = pose_matrix(current)
                self.target = self.hold_pose.copy()
                self.phase, self.reason = "verifying", "stationary; verifying force, residuals and stroke"
                if self.verify_started is None:
                    self.verify_started = now
                self.verify_last_force_stamp = self.last_force_stamp
                return  # Force samples acquired before stable hold do not count.
            self._verify_force(current, now)

    def _settle_terminal(self, current, now):
        if self.phase == "settling":
            if not self.terminal_contact_latched:
                # Do not rotate after the boundary, even if entry residuals are
                # bad. Wait boundedly for stable unloaded alignment or fault.
                if not self._switch_ready("lock"):
                    return
                self.terminal_lock_pose = pose_matrix(current)
                self.target = self.terminal_lock_pose.copy()
                self.correction_target = self.terminal_lock_pose.copy()
                self.hold_pose = None
                self.velocity.fill(0.)
                self.admittance_velocity.fill(0.)
                self.phase, self.reason = "terminal", "XY and orientation locked; base -Z approach only"
                self.progress_since, self.best_depth = now, self.depth
                self.stop_destination = None
                return
            self.hold_pose = pose_matrix(current)
            self.target = self.hold_pose.copy()
            self.phase, self.reason = "verifying", "terminal contact latched; verifying depth and stable force"
            if self.verify_started is None:
                self.verify_started = now
            self.verify_last_force_stamp = self.last_force_stamp
            return
        stamp, previous = self.last_force_stamp, self.verify_last_force_stamp
        if stamp is None or stamp == previous:
            return
        continuous = (previous is not None and 0 < (stamp-previous)/1e9 <= self.s.max_input_age_sec)
        self.verify_last_force_stamp = stamp
        if not self.in_terminal_completion_window:
            raise ValueError("terminal contact outside completion depth window; stopped without correction")
        if self.wrench[2] < self.s.terminal_hold_force_n:
            self.confirm_since = self.confirm_stamp = None
            self.confirm_samples = 0
            return  # Contact loss never resumes insertion or alignment automatically.
        if not continuous or self.confirm_since is None:
            self.confirm_since, self.confirm_stamp = now, stamp
            self.confirm_samples = 1
            return
        self.confirm_samples += 1
        if (now-self.confirm_since >= self.s.terminal_force_confirm_sec
                and (stamp-self.confirm_stamp)/1e9 >= self.s.terminal_force_confirm_sec):
            self.velocity.fill(0.)
            self.admittance_velocity.fill(0.)
            self.phase, self.reason = "completed", "terminal contact confirmed at rest inside depth window"

    def _verify_force(self, current, now):
        stamp = self.last_force_stamp
        previous = self.verify_last_force_stamp
        if stamp is None or stamp == previous:
            return
        continuous = (previous is not None
                      and 0 < (stamp-previous)/1e9 <= self.s.max_input_age_sec)
        self.verify_last_force_stamp = stamp
        force = float(self.wrench[2])
        if self._switch_ready("enter"):
            self._resume(current, now, "aligning")
            return
        if self._switch_ready("resume"):
            self._resume(current, now, "inserting")
            return
        if not self.in_completion_window:
            self._resume(current, now, "aligning")
            return
        if force < self.s.pause_force_n or not self.aligned:
            self.confirm_since = self.confirm_stamp = None
            self.confirm_samples = 0
            return
        if not continuous or self.confirm_since is None:
            self.confirm_since, self.confirm_stamp = now, stamp
            self.confirm_samples = 1
            return
        self.confirm_samples += 1
        if (now-self.confirm_since >= self.s.force_confirm_sec
                and (stamp-self.confirm_stamp)/1e9 >= self.s.force_confirm_sec):
            depth = float(self.reference[2, 3]-current[2, 3])
            if depth < self.s.min_depth_m - 1e-12:
                self._resume(current, now, "aligning")
                return
            if depth > self.s.depth_m + 1e-12:
                raise ValueError("insertion completion exceeds maximum stroke")
            self.hold_pose = pose_matrix(current)
            self.target = self.hold_pose.copy()
            self.velocity.fill(0.)
            self.admittance_velocity.fill(0.)
            self.phase, self.reason = "completed", "force and residuals confirmed at rest inside stroke window"

    def status(self):
        terminal = self.s.terminal_lock_enabled
        confirm_sec = self.s.terminal_force_confirm_sec if terminal else self.s.force_confirm_sec
        return {
            "phase": self.phase, "reason": self.reason,
            "direction_base": [0., 0., -1.],
            "depth_m": self.depth, "requested_depth_m": self.s.depth_m,
            "min_completion_depth_m": (max(self.s.min_depth_m, self.s.terminal_start_depth_m)
                                       if terminal else self.s.min_depth_m), "max_stroke_m": self.s.depth_m,
            "pause_force_n": self.s.pause_force_n, "resume_force_n": self.s.resume_force_n,
            "force_confirm_sec": confirm_sec,
            "confirmation_elapsed_sec": (0. if self.confirm_since is None else
                                         min(confirm_sec,
                                             max(0., self.last_now-self.confirm_since))),
            "confirmation_samples": self.confirm_samples,
            "pause_count": self.pause_count, "resume_count": self.resume_count,
            "alignment_count": self.alignment_count,
            "alignment_elapsed_sec": (0. if self.alignment_since is None or self.phase != "aligning"
                                      else max(0., self.last_now-self.alignment_since)),
            "alignment_timeout_sec": self.s.alignment_timeout_sec,
            "stop_destination": self.stop_destination,
            "lateral_force_tolerance_n": max(self.s.lateral_recovery_tolerances),
            "torque_tolerance_nm": max(self.s.torque_recovery_tolerances),
            "lateral_force_tolerance_by_axis_n": list(self.s.lateral_recovery_tolerances),
            "torque_tolerance_by_axis_nm": list(self.s.torque_recovery_tolerances),
            "alignment_enter_force_n": max(self.s.lateral_entry_thresholds),
            "alignment_enter_torque_nm": max(self.s.torque_entry_thresholds),
            "alignment_enter_force_by_axis_n": list(self.s.lateral_entry_thresholds),
            "alignment_enter_torque_by_axis_nm": list(self.s.torque_entry_thresholds),
            "alignment_entry_exceeded": self.alignment_entry_exceeded,
            "switch_confirmation": {"required_sec": self.s.switch_confirm_sec,
                                    **{name: {key: window[key] for key in
                                              ("samples", "elapsed_sec", "confirmed")}
                                       for name, window in self.switch_windows.items()}},
            "aligned": self.aligned, "completion_ready": self.completion_ready,
            "axial_hold_active": self.phase in ("aligning", "recovering"),
            "wrench_origin": "sensor", "wrench_axes": "base_link",
            "target_wrench_base_N_Nm": list(self.s.target_wrench),
            "error_deadband_N_Nm": list(self.s.error_deadband),
            "axial_drive_ceiling_n": self.s.target_wrench[2] - self.s.error_deadband[2],
            "sensor_wrench_base_N_Nm": self.wrench.tolist(),
            "force_error_N_Nm": self.error.tolist(),
            "velocity_m_s_rad_s": self.velocity.tolist(),
            "admittance_velocity_m_s_rad_s": self.admittance_velocity.tolist(),
            "correction_target_base_pose": (None if self.correction_target is None
                                             else self.correction_target.tolist()),
            "tracking_limited": self.tracking_limited,
            "tracking_recovery_active": self.phase == "recovering",
            "tracking_recovery_count": self.recovery_count,
            "tracking_recovery_destination": self.recovery_destination if self.phase == "recovering" else None,
            "tracking_error_ratio": self.tracking_error_ratio,
            "tracking_xy_error_m": self.tracking_xy_error_m,
            "tracking_angle_error_rad": self.tracking_angle_error_rad,
            "descent_resume_xy_tolerance_m": self.s.descent_resume_xy_tolerance_m,
            "descent_resume_angle_tolerance_rad": self.s.descent_resume_angle_tolerance_rad,
            "descent_pose_in_tolerance": self.descent_pose_in_tolerance,
            "tracking_recovery_resume_ratio": self.TRACKING_RECOVERY_RESUME_RATIO,
            "tracking_recovery_startup_sec": self.s.recovery_startup_sec,
            "tracking_recovery_baseline_ready": self.recovery_baseline_error is not None,
            "tracking_recovery_baseline_error_ratio": self.recovery_baseline_error,
            "tracking_recovery_best_error_ratio": self.recovery_best_error,
            "tracking_recovery_elapsed_sec": (0. if self.phase != "recovering" else
                                               max(0., self.last_now-self.recovery_started)),
            "completed": self.phase == "completed",
            "force_control_active": self.phase in ("inserting", "aligning", "terminal"),
            "position_hold_active": self.phase == "completed",
            "hold_position_base_m": None if self.hold_pose is None else self.hold_pose[:3, 3].tolist(),
            "terminal_lock_enabled": terminal,
            "terminal_start_depth_m": self.s.terminal_start_depth_m,
            "terminal_latched": self.terminal_latched,
            "terminal_contact_latched": self.terminal_contact_latched,
            "terminal_stop_force_n": self.s.terminal_stop_force_n,
            "terminal_hold_force_n": self.s.terminal_hold_force_n,
            "terminal_lateral_force_limit_n": self.s.terminal_lateral_force_limit_n,
            "terminal_torque_limit_nm": self.s.terminal_torque_limit_nm,
            "terminal_lock_pose_base": (None if self.terminal_lock_pose is None
                                        else self.terminal_lock_pose.tolist()),
        }
