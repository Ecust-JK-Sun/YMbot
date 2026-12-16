#!/usr/bin/env python3
"""KL6E six-axis force guard for the left TCP; read-only preview by default."""

from pathlib import Path
import sys
import time

import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.time import Time

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from basic_control.cartesian_force_safety_core import (  # noqa: E402
    CartesianForceSafetyController, CartesianSafetyConfig, matrix_to_quaternion, matrix_to_rotvec,
    rotvec_to_matrix,
    validate_workspace,
)
from basic_control.x_admittance_core import angle_between, rotation_xyzw, vector  # noqa: E402
from basic_control.admittance_node import (  # noqa: E402
    DEFAULTS, AdmittanceNode, main as run_node, stamp_ns,
)


class CartesianForceSafety(AdmittanceNode):
    """Use the existing feedback/watchdog/IK/action cancellation lifecycle.

    Without use_target_topic, the nominal pose is the TCP captured by start.
    With it, fresh base_link PoseStamped targets are required throughout the run.
    No arm action client or IK is created unless enable_motion is explicitly true.
    """

    # Keep the existing services, parameter-file node key and monitoring topics.
    NODE_NAME = "x_axis_admittance"
    DEFAULT_PARAMETERS = {
        **DEFAULTS,
        "enable_motion": False,
        "use_target_topic": False,
        "target_topic": "~/input_tcp",
        "max_target_age_sec": .15,
        "holding_position_tolerance_m": .0002,
        "holding_orientation_tolerance_rad": .0017453292519943296,
        "integrate_while_planning": False,
        "feedback_relative_targets": True,
        "hold_on_release": False,
        "release_confirm_sec": .06,
        "release_min_samples": 3,
        "release_threshold_ratio": .75,
        "release_max_sample_gap_sec": .1,
    }
    CONFIG_TYPE = CartesianSafetyConfig
    CORE_TYPE = CartesianForceSafetyController
    STATUS_SCHEMA_VERSION = 3
    CONTROL_DESCRIPTION = "six-axis correction in base axes at TCP; no extra sensor axis flip."
    RUNNING_DESCRIPTION = "ready for six-axis compliant target correction"

    def __init__(self, **kwargs):
        self.nominal_target = self.preview_target = None
        self.waiting_for_ik = False
        self.integration_steps = 0
        self.integration_paused = False
        self.tracking_snapshot = None
        super().__init__(**kwargs)
        self.core.dt = 1. / self.p["rate_hz"]
        self.instance_info["source_file"] = str(Path(__file__).resolve())
        self._reset_release_hold()
        if self.p["use_target_topic"]:
            if self.resolve_topic_name(self.p["target_topic"]) == self.resolve_topic_name("~/target_tcp"):
                raise ValueError("target_topic must differ from the diagnostic target_tcp output")
            self.create_subscription(PoseStamped, self.p["target_topic"], self.on_target, 1)

    def _validate_parameters(self):
        super()._validate_parameters()
        if not isinstance(self.p["hold_on_release"], bool):
            raise ValueError("hold_on_release must be boolean")
        if (not isinstance(self.p["release_min_samples"], int)
                or isinstance(self.p["release_min_samples"], bool)
                or self.p["release_min_samples"] < 2):
            raise ValueError("release_min_samples must be an integer >= 2")
        if self.p["release_threshold_ratio"] >= 1.:
            raise ValueError("release_threshold_ratio must be between 0 and 1")
        if self.p["hold_on_release"] and (
                self.p["use_target_topic"] or self.config.force_stiffness != 0.
                or self.config.torque_stiffness != 0.):
            raise ValueError("hold_on_release requires zero stiffness and use_target_topic=false")
        if self.motion and (
                self.p["ik_position_tolerance_m"] >= self.config.max_command_lead_m
                or self.p["ik_orientation_tolerance_rad"] >= self.config.max_command_angle_rad):
            raise ValueError(
                "IK/holding tolerances must be smaller than Cartesian command/feedback separation limits")
        if self.motion and (
                self.p["holding_position_tolerance_m"] >= self.config.max_command_lead_m
                or self.p["holding_orientation_tolerance_rad"] >= self.config.max_command_angle_rad):
            raise ValueError("holding tolerances must be smaller than Cartesian separation limits")

    def on_target(self, msg):
        with self.lock:
            try:
                if msg.header.frame_id != self.p["base_frame"]:
                    raise ValueError("target pose must be expressed in base_frame")
                stamp = stamp_ns(msg.header.stamp)
                self.validate_stamp(stamp, "nominal TCP target")
                if self.nominal_target is not None and stamp <= self.nominal_target[0]:
                    raise ValueError("target timestamp did not advance")
                p, q = msg.pose.position, msg.pose.orientation
                target = np.eye(4)
                target[:3, 3] = vector([p.x, p.y, p.z], 3, "target position")
                target[:3, :3] = rotation_xyzw([q.x, q.y, q.z, q.w])
                self.nominal_target = (stamp, time.monotonic(), target)
            except (ValueError, TypeError) as exc:
                self.nominal_target = None
                self.bad_input(exc)

    def target_snapshot(self):
        if self.nominal_target is None:
            raise ValueError("waiting for a valid nominal TCP target")
        stamp, arrived, target = self.nominal_target
        self.validate_stamp(stamp, "nominal TCP target")
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if (self.timing_limits_enabled
                and max(age, time.monotonic() - arrived) > self.p["max_target_age_sec"]):
            raise ValueError("nominal TCP target watchdog timeout")
        return target.copy()

    def observation_frames(self, force_stamp, feedback_stamp=None):
        # Use the TCP lever arm at the FORCE timestamp, including in virtual
        # preview. A current/virtual pose must not shift an older measured torque.
        return super().observation_frames(force_stamp, feedback_stamp) + (
            ("wrench_tcp_tf", self.p["tcp_frame"], Time(nanoseconds=force_stamp)),
        )

    def snapshot(self):
        snap = super().snapshot()
        snap["wrench_tcp"] = snap["transforms"]["wrench_tcp_tf"]
        if self.p["use_target_topic"]:
            snap["nominal_target"] = self.target_snapshot()
        return snap

    def start(self, request, response):
        with self.lock:
            result = super().start(request, response)
            if result.success:
                self.preview_target = self.reference.copy()
                self.waiting_for_ik = False
                self.tracking_snapshot = None
                self.integration_steps = 0
                self._reset_release_hold(self.reference)
            return result

    def reset(self, request, response):
        with self.lock:
            result = super().reset(request, response)
            if result.success:
                self.waiting_for_ik = False
                self.tracking_snapshot = None
                self._reset_release_hold()
            return result

    def create_planner(self, q):
        return self.build_planner(
            "basic_control.cartesian_force_safety_ik", "CartesianTcpPlanner", q)

    def _complete_initialization(self, current):
        was_arming = self.state == "arming"
        super()._complete_initialization(current)
        if was_arming and self.state == "running":
            self._reset_release_hold(self.reference)

    def planning_direction(self):
        return None

    def _reset_release_hold(self, pose=None):
        self.release_phase = "holding" if self.p["hold_on_release"] else "disabled"
        self.release_pose = None if pose is None else pose.copy()
        self.release_count = 0
        self.release_last_force_stamp = None
        self.release_last_force_mono = None
        self.release_quiet_since = None
        self.release_quiet_samples = 0
        self.release_requested_mono = None
        self.release_settle_since = self.release_settle_q = None
        self.release_feedback_token = None
        self.release_feedback_mono = None

    def _release_feedback_fresh(self, snap):
        now = self.get_clock().now().nanoseconds
        stamps = tuple(snap["joint_stamps"][:7]) + tuple(snap.get("feedback_tf_stamps", ()))
        return all(-self.p["future_tolerance_sec"] <= (now - stamp) / 1e9
                   <= self.p["release_max_sample_gap_sec"] for stamp in stamps)

    def _clear_release_confirmation(self):
        self.release_quiet_since = None
        self.release_quiet_samples = 0

    def _capture_release_pose(self, pose):
        # Keep the original start reference and its workspace envelope. Offset
        # is rebased to feedback, not cleared back to the start position.
        self.release_pose = pose.copy()
        self.core.offset[:3] = pose[:3, 3] - self.reference[:3, 3]
        self.core.offset[3:] = matrix_to_rotvec(pose[:3, :3] @ self.reference[:3, :3].T)
        self.core.velocity.fill(0.)

    def _release_pose_errors(self, current, target):
        position = float(np.linalg.norm(target[:3, 3] - current[:3, 3]))
        rotation = angle_between(target[:3, :3], current[:3, :3])
        if position > self.config.max_command_lead_m or rotation > self.config.max_command_angle_rad:
            raise ValueError(
                "release hold target/feedback separation exceeded: "
                f"position_error={position * 1000:.6g} mm "
                f"(limit {self.config.max_command_lead_m * 1000:g} mm), "
                f"orientation_error={rotation:.6g} rad "
                f"(limit {self.config.max_command_angle_rad:g} rad)")
        return position, rotation

    def _release_output(self, snap, wrench, *, cancel=False):
        target = self.release_pose
        current = snap["left"] if self.motion else self.preview_target
        validate_workspace(target, self.reference, self.config)
        position_error, rotation_error = self._release_pose_errors(current, target)
        self.core.velocity.fill(0.)
        self.core.state, self.core.reason = "holding", "unloaded feedback hold"
        self.integration_paused = True
        self.waiting_for_ik = self.release_phase in ("cancelling", "settling")
        self.preview_target = target.copy()
        self.tracking_snapshot = {
            "force_stamp_ns": snap["force_stamp"],
            "position_error_m": position_error,
            "position_limit_m": self.config.max_command_lead_m,
            "position_delta_base_m": (target[:3, 3] - current[:3, 3]).tolist(),
            "candidate_position_base_m": target[:3, 3].tolist(),
            "actual_position_base_m": current[:3, 3].tolist(),
            "orientation_error_rad": rotation_error,
            "orientation_limit_rad": self.config.max_command_angle_rad,
            "correction_m_rad": self.core.offset.tolist(),
            "tcp_wrench_base_N_Nm": wrench.tolist(),
            "waiting_for_ik": self.waiting_for_ik,
            "motion_position_tolerance_m": self.p["holding_position_tolerance_m"],
            "motion_orientation_tolerance_rad": self.p["holding_orientation_tolerance_rad"],
            "motion_required": False,
        }
        return {
            "position": target[:3, 3].copy(), "rotation": target[:3, :3].copy(),
            "correction_m_rad": self.core.offset.tolist(),
            "tcp_wrench_base_N_Nm": wrench.tolist(),
            "command_position_error_m": position_error,
            "command_orientation_error_rad": rotation_error,
            "entered_holding": cancel, "release_stop": cancel,
            "suppress_planning": True,
        }

    def control_override(self, snap, dt):
        if not self.p["hold_on_release"]:
            return None
        current = snap["left"] if self.motion else self.preview_target
        validate_workspace(snap["left"], self.reference, self.config)
        validate_workspace(current, self.reference, self.config)
        # Evaluate raw and TCP load limits even while held, draining or using a
        # repeated input batch; the release logic never bypasses load checks.
        _, hard_stop, wrench = self.core.update(
            snap["wrench"], snap["wrench_tcp"], snap["sensor"],
            1. / self.p["rate_hz"], integrate=False)
        if hard_stop:
            raise ValueError(self.core.reason)
        if self.release_phase in ("holding", "cancelling", "settling") and self.release_pose is not None:
            # Re-anchoring on a press or on settled feedback must not hide a
            # displacement that already violated the held command's guards.
            self._release_pose_errors(current, self.release_pose)
        now, stamp = time.monotonic(), snap["force_stamp"]
        new_force = self.release_last_force_stamp is None or stamp > self.release_last_force_stamp
        fresh_force = False
        active = bool(np.any(np.abs(wrench) > self.core.threshold + self.core.deadband))
        if new_force:
            gap = self.p["release_max_sample_gap_sec"]
            age = (self.get_clock().now().nanoseconds - stamp) / 1e9
            fresh_force = -self.p["future_tolerance_sec"] <= age <= gap
            continuous = (self.release_last_force_stamp is not None
                          and (stamp - self.release_last_force_stamp) / 1e9 <= gap
                          and now - self.release_last_force_mono <= gap)
            self.release_last_force_stamp, self.release_last_force_mono = stamp, now
            if not continuous or not fresh_force:
                self._clear_release_confirmation()

        if self.release_phase == "holding":
            if self.release_pose is None:
                self._capture_release_pose(current)
            if (fresh_force and active and self._release_feedback_fresh(snap)
                    and self.samples_advanced(snap, self.last_integrated_samples)):
                self._capture_release_pose(current)
                # Never hide a feedback excursion by clipping the rebased pose
                # toward the start when integrating the next loaded step.
                if np.any(np.abs(self.core.offset) > self.core.max_correction + 1e-12):
                    raise ValueError("release resume feedback exceeds per-axis correction envelope; stop/reset")
                self.release_phase = "tracking"
                self._clear_release_confirmation()
                self.get_logger().info("release_hold=tracking; fresh load resumes from current feedback")
                return None
            return self._release_output(snap, wrench)

        if self.release_phase in ("tracking", "confirming"):
            if new_force:
                quiet = bool(np.all(np.abs(wrench) <= self.p["release_threshold_ratio"] * (
                    self.core.threshold + self.core.deadband)))
                if not quiet or not fresh_force:
                    self._clear_release_confirmation()
                    self.release_phase = "tracking"
                else:
                    if self.release_quiet_since is None:
                        self.release_quiet_since = now
                    self.release_quiet_samples += 1
                    self.release_phase = "confirming"
                    if (self.release_quiet_samples >= self.p["release_min_samples"]
                            and now - self.release_quiet_since >= self.p["release_confirm_sec"]):
                        prior = self.reference.copy()
                        prior[:3, 3] += self.core.offset[:3]
                        prior[:3, :3] = rotvec_to_matrix(self.core.offset[3:]) @ prior[:3, :3]
                        validate_workspace(prior, self.reference, self.config)
                        self._release_pose_errors(current, prior)
                        self.release_count += 1
                        self.release_phase = "cancelling"
                        self.release_requested_mono = now
                        self.release_feedback_token = tuple(snap["joint_stamps"][:7])
                        self._capture_release_pose(current)
                        self.get_logger().info("release_hold=cancelling; zero velocity and discard old IK/goal")
                        # The shared tick fences generation, drops ready_plan
                        # and cancels exactly once while still holding the lock.
                        return self._release_output(snap, wrench, cancel=True)
            return None

        # No new motion is submitted until both a late acceptance and all
        # terminal results have drained. A new press cannot bypass this fence.
        if self.release_phase == "cancelling":
            if self.motion and not self.transport.quiescent:
                return self._release_output(snap, wrench)
            self.release_phase = "settling"
            self.release_settle_since = self.release_settle_q = None
            self.release_feedback_token = tuple(snap["joint_stamps"][:7])
            self.release_feedback_mono = now

        token = tuple(snap["joint_stamps"][:7])
        if all(new > old for new, old in zip(token, self.release_feedback_token)):
            continuous = (now - self.release_feedback_mono <= self.p["release_max_sample_gap_sec"]
                          and all((new - old) / 1e9 <= self.p["release_max_sample_gap_sec"]
                                  for new, old in zip(token, self.release_feedback_token)))
            if not continuous or not self._release_feedback_fresh(snap):
                self.release_settle_since = self.release_settle_q = None
            self.release_feedback_token = token
            self.release_feedback_mono = now
            if not self._release_feedback_fresh(snap):
                return self._release_output(snap, wrench)
            q = snap["q"][:7]
            if (self.release_settle_q is None or np.max(np.abs(q - self.release_settle_q))
                    > self.p["stopped_joint_tolerance_rad"]):
                self.release_settle_q, self.release_settle_since = q.copy(), now
            elif now - self.release_settle_since >= self.p["stop_settle_sec"]:
                self._capture_release_pose(current)
                self.release_phase = "holding"
                self.get_logger().info("release_hold=holding; cancelled goals terminal and feedback settled")
        return self._release_output(snap, wrench)

    def control_step(self, snap, dt):
        current = snap["left"] if self.motion else self.preview_target
        nominal = snap["nominal_target"] if self.p["use_target_topic"] else self.reference
        validate_workspace(snap["left"], self.reference, self.config)
        validate_workspace(current, self.reference, self.config)
        was_following = self.core.state == "following"
        self.waiting_for_ik = self.motion and (
            (self.worker is not None and self.worker.is_alive())
            or self.ready_plan is not None
            or getattr(self.transport, "pending", None) is not None
            or bool(getattr(self.transport, "draining", False)))
        draining = self.motion and bool(getattr(self.transport, "draining", False))
        self.integration_paused = draining or (
            self.waiting_for_ik and not self.p["integrate_while_planning"])
        target, hard_stop, correction, wrench = self.core.correct_target(
            current, nominal, snap["wrench"], snap["sensor"], dt,
            wrench_tcp=snap["wrench_tcp"], integrate=not self.integration_paused,
        )
        if hard_stop:
            raise ValueError(self.core.reason)
        if not self.integration_paused:
            self.integration_steps += 1
        validate_workspace(target, self.reference, self.config)
        position_delta = target[:3, 3] - current[:3, 3]
        position_error = float(np.linalg.norm(position_delta))
        rotation_error = angle_between(target[:3, :3], current[:3, :3])
        # Motion sensitivity is independent of IK residual and FK/TF checks.
        position_tolerance = self.p["holding_position_tolerance_m"] if self.motion else 1e-7
        orientation_tolerance = self.p["holding_orientation_tolerance_rad"] if self.motion else 1e-6
        moving = (position_error > position_tolerance or rotation_error > orientation_tolerance)
        if not self.motion:
            moving |= bool(np.any(np.abs(self.core.velocity) > 1e-9))
        # Save the candidate BEFORE the fault clears the core's correction.
        # Last successful output alone does not describe the triggering frame.
        self.tracking_snapshot = {
            "force_stamp_ns": snap["force_stamp"],
            "position_error_m": position_error,
            "position_limit_m": self.config.max_command_lead_m,
            "position_delta_base_m": position_delta.tolist(),
            "candidate_position_base_m": target[:3, 3].tolist(),
            "actual_position_base_m": current[:3, 3].tolist(),
            "orientation_error_rad": rotation_error,
            "orientation_limit_rad": self.config.max_command_angle_rad,
            "correction_m_rad": correction.tolist(),
            "tcp_wrench_base_N_Nm": wrench.tolist(),
            "waiting_for_ik": self.waiting_for_ik,
            "motion_position_tolerance_m": position_tolerance,
            "motion_orientation_tolerance_rad": orientation_tolerance,
            "motion_required": bool(moving),
        }
        self.last_output.update(
            command_position_error_m=position_error,
            command_orientation_error_rad=rotation_error,
        )
        if position_error > self.config.max_command_lead_m:
            raise ValueError(
                "Cartesian command/feedback separation exceeded: "
                f"position_error={position_error * 1000:.6g} mm "
                f"(limit {self.config.max_command_lead_m * 1000:g} mm); "
                f"delta_base_mm={(position_delta * 1000).tolist()}, "
                f"waiting_for_ik={self.waiting_for_ik}")
        if rotation_error > self.config.max_command_angle_rad:
            raise ValueError(
                "Cartesian angular command/feedback separation exceeded: "
                f"orientation_error={rotation_error:.6g} rad "
                f"(limit {self.config.max_command_angle_rad:g} rad); "
                f"waiting_for_ik={self.waiting_for_ik}")
        self.core.state = "following" if moving else "holding"
        self.preview_target = target.copy()
        return {
            "position": target[:3, 3].copy(), "rotation": target[:3, :3].copy(),
            "correction_m_rad": correction.tolist(),
            "tcp_wrench_base_N_Nm": wrench.tolist(),
            "command_position_error_m": position_error,
            "command_orientation_error_rad": rotation_error,
            # Holding is a tracking tolerance, not an operator stop or a force
            # release. Let the validated short trajectory finish normally;
            # cancelling here can strand the controller in CANCELING and stop
            # all later compliance updates. Spring return also needs that loop.
            "entered_holding": was_following and not moving,
            "release_stop": False,
        }

    def control_while_draining(self, snap, dt):
        # A pending cancellation may block submissions, never load/spatial
        # checks. control_step sees draining and freezes integration above.
        output = self.control_step(snap, dt)
        self.last_output = {name: value for name, value in output.items()
                            if name not in ("position", "rotation")}

    def pending_target_valid(self, snap, planned, latest):
        """Do not execute an old correction after its requested direction changed."""
        current = snap["left"]
        validate_workspace(planned, self.reference, self.config)
        delta = planned[:3, 3] - current[:3, 3]
        rotation = matrix_to_rotvec(planned[:3, :3] @ current[:3, :3].T)
        if (np.linalg.norm(delta) > self.config.max_command_lead_m
                or np.linalg.norm(rotation) > self.config.max_command_angle_rad):
            return False
        latest_delta = latest[:3, 3] - current[:3, 3]
        latest_rotation = matrix_to_rotvec(latest[:3, :3] @ current[:3, :3].T)
        pt, rt = self.p["holding_position_tolerance_m"], self.p["holding_orientation_tolerance_rad"]
        if np.linalg.norm(latest_delta) <= pt and np.linalg.norm(latest_rotation) <= rt:
            return False
        # Test each component group separately; a force reversal must not be
        # masked by a large, unrelated rotational correction (or vice versa).
        for old, new, tolerance in ((delta, latest_delta, pt), (rotation, latest_rotation, rt)):
            if np.linalg.norm(old) > tolerance and np.dot(old, new) < 0.:
                return False
        return True

    def publish_target(self, target):
        msg = PoseStamped()
        msg.header.frame_id = self.p["base_frame"]
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, target[:3, 3])
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = map(float, matrix_to_quaternion(target[:3, :3]))
        self.target_pub.publish(msg)

    def watchdog(self):
        super().watchdog()
        with self.lock:
            if not self.closed and self.state in ("running", "arming") and self.p["use_target_topic"]:
                try:
                    self.target_snapshot()
                except ValueError as exc:
                    self.fault(exc)

    def control_status(self):
        return {
            "axes": "six base axes at TCP",
            "torque_origin": "sensor",
            "tcp_wrench_origin": self.p["tcp_frame"],
            "wrench_frame": self.p["sensor_frame"],
            "correction_frame": self.p["base_frame"],
            "nominal_target_source": self.p["target_topic"] if self.p["use_target_topic"] else "startup TCP",
            "correction_m_rad": self.core.offset.tolist(),
            "velocity_m_s_rad_s": self.core.velocity.tolist(),
            "force_response_sign": self.config.force_response_sign,
            "torque_response_sign": self.config.torque_response_sign,
            "waiting_for_ik": self.state == "running" and self.waiting_for_ik,
            "integration_steps": self.integration_steps,
            "integration_paused": self.integration_paused,
            "integrate_while_planning": self.p["integrate_while_planning"],
            "holding_position_tolerance_m": self.p["holding_position_tolerance_m"],
            "holding_orientation_tolerance_rad": self.p["holding_orientation_tolerance_rad"],
            "tracking_snapshot": self.tracking_snapshot,
            "release_hold": {
                "enabled": self.p["hold_on_release"], "phase": self.release_phase,
                "count": self.release_count,
                "confirmation_samples": self.release_quiet_samples,
                "confirm_sec": self.p["release_confirm_sec"],
                "threshold_ratio": self.p["release_threshold_ratio"],
                "elapsed_since_request_sec": (None if self.release_requested_mono is None else
                                               time.monotonic() - self.release_requested_mono),
                "hold_position_base_m": (None if self.release_pose is None else
                                         self.release_pose[:3, 3].tolist()),
            },
        }

    def feedback_status(self):
        return {
            "actual_displacement_m": float(np.linalg.norm(
                self.last_snapshot["left"][:3, 3] - self.reference[:3, 3])),
            "actual_orientation_displacement_rad": angle_between(
                self.last_snapshot["left"][:3, :3], self.reference[:3, :3]),
        }


def main(args=None):
    run_node(args, node_type=CartesianForceSafety)


if __name__ == "__main__":
    main()
