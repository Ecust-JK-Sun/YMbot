"""ROS adapter for bounded peg insertion using the existing IK/Action lifecycle."""

from collections import deque
from pathlib import Path
import time

import numpy as np
from rclpy.time import Time
from tf2_ros import TransformException

from .cartesian_force_safety import CartesianForceSafety
from .cartesian_force_safety_core import matrix_to_rotvec
from .admittance_node import main as run_node, stamp_ns
from .peg_insertion_core import InsertionSettings, PegInsertionController
from .x_admittance_core import angle_between


class PegInsertion(CartesianForceSafety):
    NODE_NAME = "peg_insertion"
    DEFAULT_PARAMETERS = {
        **CartesianForceSafety.DEFAULT_PARAMETERS,
        **InsertionSettings.defaults(),
        "wrench_topic": "/kl6e/wrench_compensated",
        "hold_on_release": False,
        "integrate_while_planning": True,
        "reuse_completed_plans": True,
        "recovery_wait_for_goal_result": False,
        "async_diagnostics": True,
    }
    CONTROL_DESCRIPTION = "Early insertion alignment, depth-triggered locked approach and stopped contact confirmation."
    RUNNING_DESCRIPTION = "ready for bounded -base-Z insertion"
    STATUS_SCHEMA_VERSION = 3
    WAIT_ON_CANCEL_REJECTION = True

    def __init__(self, **kwargs):
        self.insertion = None
        self._logged_insertion_phase = None
        self._last_integration_mono = self._last_integration_phase = None
        self.integration_dt_sec = 0.
        self._integration_gap_feedback = None
        self.integration_gap_count = 0
        self.last_integration_gap_sec = 0.
        self.force_history = deque(maxlen=32)
        self.force_tf_alignment = {}
        super().__init__(**kwargs)
        self.insertion = PegInsertionController(self.insertion_settings, self.config)
        self.instance_info["source_file"] = str(Path(__file__).resolve())
        self.get_logger().info(
            "Insertion task guards remain active: "
            f"input_age<={self.insertion_settings.max_input_age_sec:g}s, "
            f"task<={self.insertion_settings.timeout_sec:g}s, "
            f"force_pause_stop<={self.insertion_settings.stop_timeout_sec:g}s, "
            f"alignment<={self.insertion_settings.alignment_timeout_sec:g}s, "
            f"force_verify<={self.insertion_settings.verify_timeout_sec:g}s")
        if self.insertion_settings.terminal_lock_enabled:
            self.get_logger().info(
                f"Terminal lock at {self.insertion_settings.terminal_start_depth_m*1000:g} mm; "
                f"stop at +base Fz>={self.insertion_settings.terminal_stop_force_n:g} N; "
                f"confirm Fz>={self.insertion_settings.terminal_hold_force_n:g} N for "
                f"{self.insertion_settings.terminal_force_confirm_sec:g} s; no automatic correction/resume")

    def on_force(self, msg):
        with self.lock:
            # The existing callback validates frame, ordering and hard loads
            # before any sample can become eligible for delayed TF pairing.
            super().on_force(msg)
            if self.force is None:
                self.force_history.clear()
            else:
                self.force_history.append(self.force)

    def select_force_sample(self):
        # Select by acquisition time, including gravity-compensated samples.
        # Select the newest acquisition already covered by BOTH sensor rotation
        # and the TCP lever-arm TF. snapshot() still queries each at that exact
        # acquisition time; latest TF is used only to determine coverage.
        coverage = min(stamp_ns(self.tf_buffer.lookup_transform(
            self.p["base_frame"], frame, Time()).header.stamp)
            for frame in (self.p["sensor_frame"], self.p["tcp_frame"]))
        self.force_tf_alignment = {
            "latest_force_stamp_ns": self.force[0],
            "latest_common_tf_stamp_ns": coverage,
            "selected_force_stamp_ns": None,
        }
        for sample in (self.force, *reversed(self.force_history)):
            stamp, arrived, _ = sample
            if stamp > coverage:
                continue
            age = (self.get_clock().now().nanoseconds-stamp)/1e9
            arrival_age = time.monotonic()-arrived
            if (age < -self.p["future_tolerance_sec"]
                    or max(age, arrival_age) > self.insertion_settings.max_input_age_sec):
                raise ValueError(
                    f"insertion force/TF sample expired: age={age:.3f}s, "
                    f"arrival_age={arrival_age:.3f}s")
            self.force_tf_alignment["selected_force_stamp_ns"] = stamp
            return sample
        raise TransformException(
            "waiting for force acquisition covered by sensor and TCP TF; "
            f"latest_force_stamp_ns={self.force[0]}, latest_common_tf_stamp_ns={coverage}")

    def snapshot(self):
        snap = super().snapshot()
        # Mandatory task freshness also applies during start/IK warmup and
        # while retrying a cached force sample; never extend the 150 ms budget.
        self._require_fresh_snapshot(snap)
        self.sample_timing["force_tf_alignment_lag_sec"] = (
            self.force[0]-snap["force_stamp"])/1e9
        return snap

    def _validate_parameters(self):
        super()._validate_parameters()
        if self.p["hold_on_release"] or self.p["use_target_topic"]:
            raise ValueError("insertion requires hold_on_release=false and use_target_topic=false")
        if self.config.force_stiffness or self.config.torque_stiffness:
            raise ValueError("insertion uses force-error admittance with zero stiffness")
        if not self.p["reuse_completed_plans"] or not self.p["integrate_while_planning"]:
            raise ValueError("insertion requires latest-target integration and deferred validated plans")
        self.insertion_settings = InsertionSettings.from_parameters(self.p)
        PegInsertionController(self.insertion_settings, self.config)
        if (self.p["holding_position_tolerance_m"] >= self.insertion_settings.max_tracking_lead_m
                or self.p["holding_orientation_tolerance_rad"] >=
                self.insertion_settings.max_tracking_angle_rad):
            raise ValueError("insertion motion trigger must be smaller than tracking lead bounds")

    def start(self, request, response):
        with self.lock:
            if self.motion:
                # An unloaded free-admittance node may have no active goal yet,
                # but would become another motion source when contact starts.
                names = self.get_node_names()
                if "x_axis_admittance" in names or names.count(self.NODE_NAME) > 1:
                    response.success = False
                    response.message = "exit other admittance/insertion controller processes before insertion"
                    return response
            result = super().start(request, response)
            if result.success:
                self._reset_integration_clock()
                self._integration_gap_feedback = None
                self.integration_gap_count = 0
                self.last_integration_gap_sec = 0.
                self.insertion.reset()
                if self.state == "running":  # No numerical warmup in preview.
                    self.insertion.start(self.reference, time.monotonic())
                else:
                    self.insertion.phase, self.insertion.reason = "arming", "waiting for IK initialization"
                self._logged_insertion_phase = None
            return result

    def _complete_initialization(self, current):
        was_arming = self.state == "arming"
        super()._complete_initialization(current)
        if was_arming and self.state == "running":
            self._reset_integration_clock()
            self.insertion.start(self.reference, time.monotonic())

    def create_planner(self, q):
        return self.build_planner("basic_control.peg_insertion_ik", "PegInsertionPlanner", q)

    def _require_fresh_snapshot(self, snap):
        now = self.get_clock().now().nanoseconds
        stamps = (snap["force_stamp"],) + tuple(snap["joint_stamps"]) + tuple(
            snap.get("feedback_tf_stamps", ()))
        ages = [(now-stamp)/1e9 for stamp in stamps]
        if any(age < -self.p["future_tolerance_sec"]
               or age > self.insertion_settings.max_input_age_sec for age in ages):
            raise ValueError("insertion requires fresh force/joints/TF even in untimed mode")

    def control_override(self, snap, dt):
        self._require_fresh_snapshot(snap)
        current = snap["left"] if self.motion else self.preview_target
        # Keep the input-sensor AND TCP hard-load checks, even though the
        # force controller's torque reference deliberately remains at the sensor.
        _, hard_stop, _ = self.core.update(snap["wrench"], snap["wrench_tcp"],
                                          snap["sensor"], 1./self.p["rate_hz"], integrate=False)
        if hard_stop:
            raise ValueError(self.core.reason)
        measured = self.insertion.sensor_wrench_in_base(snap["wrench"], snap["sensor"])
        self.insertion.observe(
            current, measured, snap["force_stamp"], time.monotonic(),
        )
        if self.insertion.phase in self.insertion.ACTIVE:
            if self._integration_gap_feedback is not None:
                tokens = self._integration_feedback_tokens(snap)
                if (len(tokens) != len(self._integration_gap_feedback)
                        or not all(new > old for new, old in zip(tokens, self._integration_gap_feedback))):
                    return self._hold_integration_target(snap)
                self._integration_gap_feedback = None
                self._reset_integration_clock()
            self._log_phase()
            return None
        self._reset_integration_clock()
        self._integration_gap_feedback = None  # The force-stop lifecycle takes priority.
        cancel = self.insertion.cancel_requested
        self.insertion.cancel_requested = False
        if not cancel:
            self.insertion.settle(current, snap["q"][:7], snap["joint_stamps"][:7],
                                  time.monotonic(),
                                  quiescent=not self.motion or self.transport.quiescent,
                                  tolerance=self.p["stopped_joint_tolerance_rad"],
                                  duration=self.p["stop_settle_sec"])
        self.integration_paused = True
        self.waiting_for_ik = self.insertion.phase in ("cancelling", "settling")
        self._log_phase()
        return self._insertion_output(snap, self.insertion.target, cancel=cancel, suppress=True)

    def control_step(self, snap, dt):
        current = snap["left"] if self.motion else self.preview_target
        if self.transport is not None and self.transport.draining:
            self._reset_integration_clock()
            self.insertion.velocity.fill(0.)
            self.insertion.admittance_velocity.fill(0.)
            self.integration_paused = self.waiting_for_ik = True
            return self._insertion_output(snap, self.insertion.target, suppress=True)
        now, phase = time.monotonic(), self.insertion.phase
        elapsed = (1./self.p["rate_hz"] if self._last_integration_mono is None
                   or phase != self._last_integration_phase else now-self._last_integration_mono)
        # Count actual active time between accepted steps, not callback count.
        # Holds reset this clock. Never catch up a long scheduling/data gap.
        if not np.isfinite(elapsed) or elapsed <= 0:
            self._reset_integration_clock()
            raise ValueError("insertion integration clock gap outside valid interval; no catch-up motion")
        if elapsed > min(.1, self.config.max_dt_sec)+1e-12:
            self._reset_integration_clock()
            self._integration_gap_feedback = self._integration_feedback_tokens(snap)
            self.integration_gap_count += 1
            self.last_integration_gap_sec = float(elapsed)
            self.get_logger().warning(
                f"Integration gap {elapsed*1000:.1f} ms discarded; holding target until fresh feedback")
            return self._hold_integration_target(snap)
        target = self.insertion.step(current, min(elapsed, .1))
        self._last_integration_mono, self._last_integration_phase = now, phase
        self.integration_dt_sec = elapsed
        self.integration_steps += 1
        self.integration_paused = self.insertion.tracking_limited
        self.waiting_for_ik = self.motion and (
            self.ready_plan is not None or self.transport.pending is not None
            or (self.worker is not None and self.worker.is_alive()))
        return self._insertion_output(snap, target)

    def _reset_integration_clock(self):
        self._last_integration_mono = self._last_integration_phase = None
        self.integration_dt_sec = 0.

    def _integration_feedback_tokens(self, snap):
        return self.sample_tokens(snap) + tuple(snap.get("feedback_tf_stamps", ()))

    def _hold_integration_target(self, snap):
        # Preserve the bounded command and saved correction; discard inertia
        # from before the gap. No IK/action handoff on this control tick.
        self.insertion.velocity.fill(0.)
        self.insertion.admittance_velocity.fill(0.)
        self.integration_paused = True
        self.waiting_for_ik = False
        return self._insertion_output(snap, self.insertion.target, suppress=True)

    def _insertion_output(self, snap, target, *, cancel=False, suppress=False):
        waiting_for_goal_result = (
            self.p["recovery_wait_for_goal_result"]
            and self.insertion.phase == "recovering"
            and self.motion and self.transport is not None
            and not self.transport.quiescent
        )
        suppress = suppress or waiting_for_goal_result
        current = snap["left"] if self.motion else self.preview_target
        self.insertion.validate_pose(target)
        delta = target[:3, 3]-current[:3, 3]
        position_error = float(np.linalg.norm(delta))
        rotation_error = angle_between(target[:3, :3], current[:3, :3])
        if position_error > self.config.max_command_lead_m:
            raise ValueError("insertion Cartesian command/feedback separation exceeded")
        if rotation_error > self.config.max_command_angle_rad:
            raise ValueError("insertion angular command/feedback separation exceeded")
        moving = (position_error > self.p["holding_position_tolerance_m"]
                  or rotation_error > self.p["holding_orientation_tolerance_rad"])
        self.core.offset[:3] = target[:3, 3]-self.reference[:3, 3]
        self.core.offset[3:] = matrix_to_rotvec(target[:3, :3] @ self.reference[:3, :3].T)
        self.core.velocity[:] = self.insertion.velocity
        self.core.state = "following" if moving and not suppress else "holding"
        self.core.reason = self.insertion.reason
        self.preview_target = target.copy()
        tcp_wrench = self.core._wrench_in_base(snap["wrench"], snap["wrench_tcp"], snap["sensor"])
        self.tracking_snapshot = {
            "position_error_m": position_error, "orientation_error_rad": rotation_error,
            "candidate_position_base_m": target[:3, 3].tolist(),
            "actual_position_base_m": current[:3, 3].tolist(),
            "correction_m_rad": self.core.offset.tolist(),
            "sensor_wrench_base_N_Nm": self.insertion.wrench.tolist(),
            "tcp_wrench_base_N_Nm": tcp_wrench.tolist(),
            "recovery_waiting_for_goal_result": waiting_for_goal_result,
            "motion_required": bool(moving and not suppress),
        }
        return {
            "position": target[:3, 3].copy(), "rotation": target[:3, :3].copy(),
            "correction_m_rad": self.core.offset.tolist(),
            "sensor_wrench_base_N_Nm": self.insertion.wrench.tolist(),
            "tcp_wrench_base_N_Nm": tcp_wrench.tolist(),
            "command_position_error_m": position_error,
            "command_orientation_error_rad": rotation_error,
            "entered_holding": cancel, "release_stop": cancel, "suppress_planning": suppress,
        }

    def _log_phase(self):
        if self.insertion.phase != self._logged_insertion_phase:
            self.get_logger().info(
                f"insertion={self.insertion.phase}; depth={self.insertion.depth*1000:.3f} mm; "
                f"{self.insertion.reason}")
            self._logged_insertion_phase = self.insertion.phase

    def watchdog(self):
        super().watchdog()
        with self.lock:
            if self.state == "stopping" and self.transport is not None and self.transport.draining:
                cancelled_at = getattr(self.transport, "cancelled_at", None)
                if (cancelled_at is not None
                        and time.monotonic()-cancelled_at >= self.insertion_settings.stop_timeout_sec):
                    self.fault("insertion stop requested but trajectory result did not arrive within timeout")
                return
            if self.state != "running" or self.insertion is None:
                return
            try:
                # A failed snapshot/TF lookup must not leave an autonomous task
                # silently running on its previous target indefinitely.
                now = time.monotonic()
                if (self.last_force_received is None
                        or now-self.last_force_received[1] > self.insertion_settings.max_input_age_sec
                        or self.last_snapshot_mono is None
                        or now-self.last_snapshot_mono > self.insertion_settings.max_input_age_sec):
                    force_age = None if self.last_force_received is None else now-self.last_force_received[1]
                    snapshot_age = None if self.last_snapshot_mono is None else now-self.last_snapshot_mono
                    raise ValueError(
                        "insertion input/feedback watchdog timeout; "
                        f"force_arrival_age_sec={force_age}; snapshot_age_sec={snapshot_age}; "
                        f"last_observation_error={self.last_observation_error}")
                for name in self.joints:
                    if now-self.joints[name][2] > self.insertion_settings.max_input_age_sec:
                        raise ValueError("insertion joint feedback watchdog timeout")
            except Exception as exc:
                self.fault(exc)

    def stop(self, request, response):
        with self.lock:
            result = super().stop(request, response)
            self._reset_integration_clock()
            self._integration_gap_feedback = None
            if self.insertion is not None and self.state != "fault":
                self.insertion.phase, self.insertion.reason = "stopped", "operator stop requested"
                self.insertion.velocity.fill(0.)
                self.insertion.admittance_velocity.fill(0.)
            return result

    def reset(self, request, response):
        with self.lock:
            result = super().reset(request, response)
            if result.success:
                self._reset_integration_clock()
                self._integration_gap_feedback = None
                self.integration_gap_count = 0
                self.last_integration_gap_sec = 0.
                self.insertion.reset()
            return result

    def fault(self, reason):
        self._reset_integration_clock()
        self._integration_gap_feedback = None
        if self.insertion is not None:
            self.insertion.phase, self.insertion.reason = "fault", str(reason)
            self.insertion.velocity.fill(0.)
            self.insertion.admittance_velocity.fill(0.)
        super().fault(reason)

    def control_status(self):
        return {
            **super().control_status(),
            "control_mode": "peg_insertion",
            "control_wrench_origin": "sensor",
            "force_tf_alignment": self.force_tf_alignment.copy(),
            "insertion": None if self.insertion is None else {
                **self.insertion.status(),
                "completion_force_frame": self.p["base_frame"],
                "integration_dt_sec": self.integration_dt_sec,
                "integration_gap_waiting_for_feedback": self._integration_gap_feedback is not None,
                "integration_gap_count": self.integration_gap_count,
                "last_integration_gap_sec": self.last_integration_gap_sec,
                "depth_source": "actual TCP feedback" if self.motion else "virtual preview TCP",
            },
        }


def main(args=None):
    run_node(args, node_type=PegInsertion)
