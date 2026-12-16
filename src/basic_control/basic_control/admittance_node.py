#!/usr/bin/env python3
"""Shared feedback, watchdog, IK and action lifecycle for left TCP controllers."""

from collections import deque
from copy import deepcopy
from dataclasses import fields
import json
import math
import os
from pathlib import Path
import signal
import sys
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, WrenchStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformException

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from basic_control.x_admittance_core import (  # noqa: E402
    AdmittanceConfig, AxisAdmittance, JOINTS, rotation_xyzw, vector,
)
from basic_control.x_admittance_tf import DedicatedTFReceiver  # noqa: E402
from basic_control.x_admittance_timing import CallbackTimings  # noqa: E402
from basic_control.x_admittance_executor import (  # noqa: E402
    ManagedMultiThreadedExecutor as MultiThreadedExecutor,
)
from ft_sensor_calibration.runtime_metrics import RuntimeMetrics  # noqa: E402


DEFAULTS = {
    "enable_motion": True,
    "wrench_topic": "/kl6e/wrench_compensated_zeroed",
    "sensor_frame": "sensor_frame",
    "base_frame": "base_link",
    "tcp_frame": "left_gripper_link",
    "right_tcp_frame": "right_gripper_link",
    "joint_state_topic": "/joint_states",
    "action_name": "/left_arm_controller/follow_joint_trajectory",
    "trajectory_topic": "/left_arm_controller/joint_trajectory",
    "rate_hz": 50.,
    "max_data_age_sec": .15,
    "max_sync_error_sec": .06,
    "future_tolerance_sec": .02,
    "trajectory_horizon_sec": .06,
    "action_timeout_sec": .3,
    "ik_timeout_sec": .08,
    "initialization_timeout_sec": 120.,
    "held_joint_tolerance_rad": .01,
    "stopped_joint_tolerance_rad": .0001,
    "stop_settle_sec": .2,
    "ik_position_tolerance_m": .0005,
    "ik_orientation_tolerance_rad": .005,
    "max_joint_step_rad": .01,
    "max_joint_speed_rad_s": .15,
    "joint_action_tolerance_rad": .02,
    "min_jacobian_singular_value": .005,
    "ik_max_iterations": 50,
    "ik_backend": "casadi",
    "collision_check_enabled": True,
    "pybullet_max_iterations": 800,
    "pybullet_residual_threshold": 1e-6,
    "performance_log_enabled": False,
    "performance_log_each_sample": True,
    "performance_log_period_sec": 1.,
    "path_samples": 9,
    "planner_process_enabled": True,
    "reuse_completed_plans": False,
    "ready_plan_max_age_sec": .15,
    "async_diagnostics": False,
    "feedback_relative_targets": False,
}

IK_EXECUTION_DEFAULTS = {
    "last_outcome": "not_started", "submitted": 0,
    "discarded_no_new_samples": 0, "discarded_tf_unavailable": 0,
    "discarded_feedback_moved": 0, "last_feedback_motion": None,
    "completed_waiting_for_input": 0, "submitted_completed": 0,
    "expired_completed": 0, "discarded_superseded_target": 0,
    "discarded_no_joint_progress": 0,
}


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def sample_span(stamps):
    oldest, newest = min(stamps, key=stamps.get), max(stamps, key=stamps.get)
    return {
        "skew_sec": (stamps[newest] - stamps[oldest]) / 1e9,
        "oldest_source": oldest,
        "newest_source": newest,
    }


def shutdown_executor(executor):
    # Spin has stopped. Older Jazzy executors do not join their worker pool in
    # shutdown(); drain it while the node and executor guards are still alive.
    pool = getattr(executor, "_executor", None)
    if pool is not None:
        pool.shutdown(wait=True)
    executor.shutdown()


def transform_matrix(transform):
    t, q = transform.transform.translation, transform.transform.rotation
    result = np.eye(4)
    result[:3, :3] = rotation_xyzw([q.x, q.y, q.z, q.w])
    result[:3, 3] = vector([t.x, t.y, t.z], 3, "TF translation")
    return result


class AdmittanceNode(Node):
    NODE_NAME = "x_axis_admittance"
    DEFAULT_PARAMETERS = DEFAULTS
    CONFIG_TYPE = AdmittanceConfig
    CORE_TYPE = AxisAdmittance
    STATUS_SCHEMA_VERSION = 2
    WAIT_ON_CANCEL_REJECTION = False
    CONTROL_DESCRIPTION = "axis is startup sensor +X, then fixed in base_link. No extra X/Z flip."
    RUNNING_DESCRIPTION = "ready for force along startup sensor +X"

    def __init__(self, **kwargs):
        super().__init__(self.NODE_NAME, **kwargs)
        readonly = ParameterDescriptor(read_only=True)
        defaults = dict(self.DEFAULT_PARAMETERS)
        for field in fields(self.CONFIG_TYPE):
            value = getattr(self.CONFIG_TYPE(), field.name)
            defaults[field.name] = list(value) if isinstance(value, tuple) else value
        for name, value in defaults.items():
            self.declare_parameter(name, value, readonly)
        self.p = {name: self.get_parameter(name).value for name in defaults}
        values = {field.name: self.p[field.name] for field in fields(self.CONFIG_TYPE)}
        for name in ("force_limits_n", "torque_limits_nm"):
            values[name] = tuple(values[name])
        self.config = self.CONFIG_TYPE(**values)
        self.core = self.CORE_TYPE(self.config)
        self.motion = bool(self.p["enable_motion"])
        self._validate_parameters()
        if self.motion:
            from basic_control.x_admittance_ik import check_ik_dependencies
            if self.p["ik_backend"] == "casadi" and self.p["collision_check_enabled"]:
                check_ik_dependencies()
            else:
                check_ik_dependencies(backend=self.p["ik_backend"],
                                      collision_check_enabled=self.p["collision_check_enabled"])
        self.lock = threading.RLock()
        self.timings = CallbackTimings()
        self.performance = RuntimeMetrics(
            enabled=self.p["performance_log_enabled"],
            each_sample=self.p["performance_log_each_sample"],
            period_sec=self.p["performance_log_period_sec"],
        )
        self.performance.register("admittance", "ik", "joint_goal_submit", "joint_goal_accepted")
        self.state, self.reason = "observing", "call ~/start to establish a reference"
        self.generation = 0
        self.closed = False
        self.force = None
        self.last_force_received = None
        self.last_received_wrench = None
        self.fault_wrench_input = None
        self.last_force_error = "no zeroed wrench message received"
        self.instance_info = {
            "pid": os.getpid(),
            "python_executable": sys.executable,
            "started_at_ros_ns": self.get_clock().now().nanoseconds,
            "source_file": str(Path(__file__).resolve()),
            "status_schema_version": self.STATUS_SCHEMA_VERSION,
        }
        self.joints = {}
        self.joint_history = deque(maxlen=100)
        self.last_joint_stamp = 0
        self.worker = self.planner = self.transport = None
        self.ready_plan = self.latest_target = None
        self.target_sequence = self.published_target_sequence = 0
        self._planner_process = None
        self.initialization_pending = self.initialization_samples = None
        self.initialization_motion = None
        self.job_started = self.last_tick = self.last_snapshot_mono = None
        self.reference = self.fixed_joints = self.last_snapshot = None
        self.preview_position = self.reference_quaternion = None
        self.last_output = {}
        self.last_ik_duration_sec = None
        self.ik_execution = IK_EXECUTION_DEFAULTS.copy()
        self.last_observation_error = "waiting for wrench, joint feedback and TF"
        self.sample_timing = {}
        self.stop_anchor = None
        self.stop_quiet_since = None
        self.stop_sample_token = None
        self.stop_confirmed = True
        self.external_action = False
        self.external_action_goals = []
        self.last_integrated_samples = None
        self.waiting_for_new_samples = False
        # Serialize watchdog invocations instead of piling up lock waiters.
        self.guard_group = MutuallyExclusiveCallbackGroup()
        self.control_group = MutuallyExclusiveCallbackGroup()
        self.diagnostics_group = MutuallyExclusiveCallbackGroup()
        self.action_group = ReentrantCallbackGroup()
        self.tf_receiver = DedicatedTFReceiver(self)
        self.tf_buffer = self.tf_receiver.buffer
        self.tf_listener = self.tf_receiver.listener
        diagnostic_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.status_pub = self.create_publisher(String, "~/status", diagnostic_qos)
        self.target_pub = self.create_publisher(PoseStamped, "~/target_tcp", diagnostic_qos)
        self.create_subscription(WrenchStamped, self.p["wrench_topic"], self.on_force,
                                 qos_profile_sensor_data)
        self.create_subscription(JointState, self.p["joint_state_topic"], self.on_joints,
                                 qos_profile_sensor_data)
        if self.motion:
            from basic_control.x_admittance_action import ActionStream
            self.transport = ActionStream(
                self, self.p["action_name"], self.lock, self.fault,
                self.action_group, self.p["trajectory_horizon_sec"],
                self.p["joint_action_tolerance_rad"],
                enforce_timing_limits=self.timing_limits_enabled,
                metrics=self.performance,
                wait_on_cancel_rejection=self.WAIT_ON_CANCEL_REJECTION,
            )
            self.create_subscription(
                GoalStatusArray, self.p["action_name"] + "/_action/status", self.on_action_status,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                callback_group=self.action_group,
            )
        for name, callback in (("start", self.start), ("stop", self.stop), ("reset", self.reset)):
            self.create_service(Trigger, "~/" + name, callback)
        self.create_timer(1. / self.p["rate_hz"], self.tick, callback_group=self.control_group)
        # Separate callback group: IK is always outside the executor and this lock.
        self.create_timer(.01, self.watchdog, callback_group=self.guard_group)
        self.create_timer(.1, self.publish_status, callback_group=self.diagnostics_group)
        if self.p["performance_log_enabled"]:
            self.create_timer(.1, self.log_performance, callback_group=self.diagnostics_group)
        if self.p["async_diagnostics"]:
            self.create_timer(1. / self.p["rate_hz"], self.publish_diagnostic_target,
                              callback_group=self.diagnostics_group)
        self.get_logger().info(
            f'{"MOTION enabled; waiting for start" if self.motion else "READ-ONLY PREVIEW"}; '
            f'pid={self.instance_info["pid"]}, '
            f'python={self.instance_info["python_executable"]}, '
            f'status_schema_version={self.instance_info["status_schema_version"]}; '
            f'{self.p["wrench_topic"]} in {self.p["sensor_frame"]}; '
            f'{self.CONTROL_DESCRIPTION}')
        self.get_logger().info(
            f'IK backend={self.p["ik_backend"]}; '
            f'collision_check_enabled={self.p["collision_check_enabled"]}; '
            f'performance_log_enabled={self.p["performance_log_enabled"]}')
        if not self.timing_limits_enabled:
            self.get_logger().warning(
                'Timing limits disabled: no age/skew/IK/action watchdog faults; '
                'new wrench and joint samples are required for each nominal integration step.')

    @property
    def timing_limits_enabled(self):
        return getattr(self.config, "enforce_timing_limits", True)

    def _validate_parameters(self):
        if self.p["ik_backend"] not in ("casadi", "pybullet"):
            raise ValueError("ik_backend must be casadi or pybullet")
        for name, default in self.DEFAULT_PARAMETERS.items():
            value = self.p[name]
            if isinstance(default, str) and not value.strip():
                raise ValueError(f"{name} must not be empty")
            if isinstance(default, (int, float)) and not isinstance(default, bool):
                if not math.isfinite(value) or value <= 0:
                    raise ValueError(f"{name} must be finite and positive")
        if self.get_parameter("use_sim_time").value:
            raise ValueError("host PDO timestamps require use_sim_time=false")
        if self.p["rate_hz"] > 50.:
            raise ValueError("first version uses at most 50 Hz control")
        if self.p["path_samples"] < 3:
            raise ValueError("path_samples must be at least 3")
        if self.p["trajectory_horizon_sec"] < 1. / self.p["rate_hz"]:
            raise ValueError("trajectory horizon must cover at least one control period")
        if self.motion and not self.config.limits_configured:
            raise ValueError("motion requires positive force_limits_n AND torque_limits_nm")
        if self.motion and (
                self.p["base_frame"], self.p["tcp_frame"], self.p["right_tcp_frame"]
        ) != ("base_link", "left_gripper_link", "right_gripper_link"):
            raise ValueError("motion IK requires base_link and the two gripper_link frames")

    def validate_stamp(self, value, source="ROS sample"):
        age = (self.get_clock().now().nanoseconds - value) / 1e9
        if value <= 0 or (self.timing_limits_enabled and not
                         -self.p["future_tolerance_sec"] <= age <= self.p["max_data_age_sec"]):
            raise ValueError(
                f"{source}: zero, future or stale ROS acquisition timestamp; "
                f"age={age:.3f} s, allowed="
                f'[-{self.p["future_tolerance_sec"]:.3f}, '
                f'{self.p["max_data_age_sec"]:.3f}] s')

    def on_force(self, msg):
        with self.lock:
            stamp = stamp_ns(msg.header.stamp)
            arrived = time.monotonic()
            self.last_force_received = (stamp, arrived)
            f, t = msg.wrench.force, msg.wrench.torque
            raw_wrench = [f.x, f.y, f.z, t.x, t.y, t.z]
            self.last_received_wrench = (raw_wrench if all(math.isfinite(v) for v in raw_wrench)
                                        else None)
            try:
                if msg.header.frame_id != self.p["sensor_frame"]:
                    raise ValueError("wrench frame does not match sensor_frame")
                self.validate_stamp(stamp, "zeroed wrench")
                if self.force is not None and stamp <= self.force[0]:
                    raise ValueError("force timestamp is not strictly increasing")
                wrench = self.core.guard_wrench(raw_wrench)
                self.force = (stamp, arrived, wrench)
                self.last_force_error = ""
            except (ValueError, TypeError) as exc:
                self.force = None
                self.last_force_error = str(exc)
                if self.state in ("running", "arming") and self.fault_wrench_input is None:
                    self.fault_wrench_input = {
                        "stamp_ns": stamp, "frame_id": msg.header.frame_id,
                        "value_N_Nm": self.last_received_wrench, "reason": str(exc),
                    }
                self.bad_input(exc)

    def on_joints(self, msg):
        with self.lock:
            try:
                stamp = stamp_ns(msg.header.stamp)
                self.validate_stamp(stamp, "joint feedback")
                if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
                    raise ValueError("joint names/positions malformed")
                values = dict(zip(msg.name, msg.position))
                relevant = {name: value for name, value in values.items() if name in JOINTS}
                if not relevant:
                    return
                now = time.monotonic()
                for name, value in relevant.items():
                    if not math.isfinite(value):
                        raise ValueError(f"nonfinite joint feedback: {name}")
                    if name in self.joints and stamp <= self.joints[name][1]:
                        raise ValueError(f"joint timestamp did not advance: {name}")
                for name, value in relevant.items():
                    self.joints[name] = (float(value), stamp, now)
                self.last_joint_stamp = max(stamp, self.last_joint_stamp)
                if all(name in self.joints for name in JOINTS):
                    self.joint_history.append(self.joints.copy())
            except (ValueError, TypeError) as exc:
                self.joints.clear()
                self.joint_history.clear()
                self.bad_input(exc)

    def bad_input(self, reason):
        self.last_observation_error = str(reason)
        if self.state in ("running", "arming"):
            self.fault(reason)

    def on_action_status(self, msg):
        with self.lock:
            active = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                      GoalStatus.STATUS_CANCELING)
            self.external_action_goals = [
                {"id": bytes(item.goal_info.goal_id.uuid).hex(), "status": int(item.status)}
                for item in msg.status_list if item.status in active
                and bytes(item.goal_info.goal_id.uuid) not in self.transport.owned_ids]
            self.external_action = bool(self.external_action_goals)
            if self.external_action and self.state in ("running", "arming"):
                self.fault(f"another action client controls the left arm: {self.external_action_goals}")

    def command_conflict(self, publisher_count=None):
        """Describe graph ownership conflicts; the mutex is never time based."""
        if publisher_count is None:
            with self.timings.measure("ownership_query"):
                publisher_count = self.count_publishers(self.p["trajectory_topic"])
        count = publisher_count
        if not count and not self.external_action:
            return None
        details = []
        if count:
            try:
                endpoints = self.get_publishers_info_by_topic(self.p["trajectory_topic"])
                names = sorted({
                    item.node_namespace.rstrip("/") + "/" + item.node_name for item in endpoints})
            except Exception:
                names = []
            details.append(f'trajectory topic {self.p["trajectory_topic"]}: '
                           f'{count} publisher(s), nodes={names or "unavailable"}')
        if self.external_action:
            details.append(f'external action goals={self.external_action_goals or "active"}; '
                           f'see {self.p["action_name"]}/_action/status')
        return "remove other left trajectory publishers/action goals; " + "; ".join(details)

    def joint_snapshot(self, sample=None):
        sample = self.joints if sample is None else sample
        now = time.monotonic()
        if any(name not in sample for name in JOINTS):
            raise ValueError("waiting for all 20 named joints")
        if self.timing_limits_enabled and any(
                now - sample[name][2] > self.p["max_data_age_sec"] for name in JOINTS):
            raise ValueError("joint arrival watchdog timeout")
        stamps = [sample[name][1] for name in JOINTS]
        for value in (min(stamps), max(stamps)):
            self.validate_stamp(value, "joint feedback")
        skew = (max(stamps) - min(stamps)) / 1e9
        if self.timing_limits_enabled and skew > self.p["max_sync_error_sec"]:
            oldest = JOINTS[stamps.index(min(stamps))]
            newest = JOINTS[stamps.index(max(stamps))]
            raise ValueError(
                f"joint feedback sample skew too large: {skew * 1000:.1f} ms > "
                f'{self.p["max_sync_error_sec"] * 1000:.1f} ms; '
                f"oldest={oldest}, newest={newest}")
        return np.array([sample[name][0] for name in JOINTS]), max(stamps)

    def joint_sample_at_or_before(self, tf_stamp):
        # A newly received JointState often precedes its robot_state_publisher
        # TF. Pick the newest batch already covered by BOTH arm TF chains.
        if max(self.joints[name][1] for name in JOINTS) <= tf_stamp:
            return self.joints
        for sample in reversed(self.joint_history):
            if max(sample[name][1] for name in JOINTS) <= tf_stamp:
                return sample
        raise TransformException(
            "waiting for joint feedback covered by both TCP TF chains; "
            f"latest_joint_stamp_ns={self.last_joint_stamp}, "
            f"latest_common_tcp_tf_stamp_ns={tf_stamp}")

    def select_force_sample(self):
        """Use the latest force unless a task requires TF-covered input history."""
        return self.force

    def snapshot(self):
        self.sample_timing = {}
        if self.force is None:
            raise ValueError(f"waiting for valid zeroed wrench: {self.last_force_error}")
        force_stamp, arrived, wrench = self.select_force_sample()
        self.validate_stamp(force_stamp, "zeroed wrench")
        if self.timing_limits_enabled and time.monotonic() - arrived > self.p["max_data_age_sec"]:
            raise ValueError("force arrival watchdog timeout")
        q, joint_stamp = self.joint_snapshot()
        latest_joint_stamp = joint_stamp
        joint_sample = self.joints
        latest_feedback = {}
        if self.motion:
            for source, frame in (("left_tcp_tf", self.p["tcp_frame"]),
                                  ("right_tcp_tf", self.p["right_tcp_frame"])):
                tf = self.tf_buffer.lookup_transform(self.p["base_frame"], frame, Time())
                self.validate_stamp(stamp_ns(tf.header.stamp), f"TF {frame}")
                latest_feedback[source] = tf
            common_stamp = min(stamp_ns(tf.header.stamp) for tf in latest_feedback.values())
            joint_sample = self.joint_sample_at_or_before(common_stamp)
            q, joint_stamp = self.joint_snapshot(joint_sample)
        matrices, quaternions = [], []
        stamps = {"force": force_stamp, "joints": joint_stamp}
        # Force rotation uses its own acquisition timestamp; no latest-TF fallback.
        queries = self.observation_frames(force_stamp, joint_stamp if self.motion else None)
        for source, frame, point in queries:
            tf = latest_feedback.get(source)
            if tf is None or stamp_ns(tf.header.stamp) != point.nanoseconds:
                tf = self.tf_buffer.lookup_transform(self.p["base_frame"], frame, point)
            value = stamp_ns(tf.header.stamp)
            self.validate_stamp(value, f"TF {frame}")
            stamps[source] = value
            matrices.append(transform_matrix(tf))
            rotation = tf.transform.rotation
            quaternions.append([rotation.x, rotation.y, rotation.z, rotation.w])
        spans = {
            "all_sources": sample_span(stamps),
            "force_frame": sample_span({name: stamps[name] for name in ("force",) + tuple(
                source for source, _, _ in queries
                if source not in ("left_tcp_tf", "right_tcp_tf"))}),
            "feedback": sample_span({name: stamps[name] for name in (
                "joints", "left_tcp_tf", "right_tcp_tf")}),
        }
        limit = self.p["max_sync_error_sec"]
        motion_timing_ok = spans["all_sources"]["skew_sec"] <= limit
        preview_timing_ok = all(spans[name]["skew_sec"] <= limit
                                for name in ("force_frame", "feedback"))
        now = self.get_clock().now().nanoseconds
        self.sample_timing = {
            "age_sec": {name: (now - stamp) / 1e9 for name, stamp in stamps.items()},
            "joint_tf_alignment_lag_sec": (latest_joint_stamp - joint_stamp) / 1e9,
            **spans["all_sources"],
            "max_sync_error_sec": limit,
            "groups": {name: spans[name] for name in ("force_frame", "feedback")},
            "limits_enforced": self.timing_limits_enabled,
            "policy": ("disabled" if not self.timing_limits_enabled else
                       "all_sources" if self.motion else "preview_groups"),
            "motion_timing_ok": motion_timing_ok,
            "preview_timing_ok": preview_timing_ok,
        }
        # Preview integrates virtual feedback and sends no motion. Account for
        # compensation latency separately from alignment within each group.
        # Live execution retains the original strict check across ALL sources.
        checks = (("force/joints/TF", spans["all_sources"]),) if self.motion else (
            ("force/sensor TF", spans["force_frame"]), ("joints/TCP TF", spans["feedback"]),
        )
        for label, span in checks:
            if self.timing_limits_enabled and span["skew_sec"] > limit:
                raise ValueError(
                    f'{label} sample skew too large: {span["skew_sec"] * 1000:.1f} ms > '
                    f'{limit * 1000:.1f} ms; oldest={span["oldest_source"]}, '
                    f'newest={span["newest_source"]}')
        self.last_observation_error = ""
        return {"q": q, "wrench": wrench.copy(), "sensor": matrices[0],
                "left": matrices[1], "right": matrices[2],
                "quaternion": quaternions[1], "force_stamp": force_stamp,
                "joint_stamps": tuple(joint_sample[name][1] for name in JOINTS),
                "feedback_tf_stamps": (stamps["left_tcp_tf"], stamps["right_tcp_tf"]),
                "transforms": {query[0]: matrix for query, matrix in zip(queries, matrices)}}

    @staticmethod
    def sample_tokens(snap):
        return (snap["force_stamp"],) + tuple(snap["joint_stamps"])

    def samples_advanced(self, snap, previous):
        return previous is None or all(
            new > old for new, old in zip(self.sample_tokens(snap), previous))

    def observation_frames(self, force_stamp, feedback_stamp=None):
        feedback_time = Time() if feedback_stamp is None else Time(nanoseconds=feedback_stamp)
        return (
            ("sensor_tf", self.p["sensor_frame"], Time(nanoseconds=force_stamp)),
            ("left_tcp_tf", self.p["tcp_frame"], feedback_time),
            ("right_tcp_tf", self.p["right_tcp_frame"], feedback_time),
        )

    def start(self, _, response):
        with self.lock:
            establishing_reference = False
            try:
                if self.state != "observing" or self.closed or not self.stop_confirmed:
                    raise ValueError("stop/reset first; await confirmed stop")
                if self.worker is not None and self.worker.is_alive():
                    raise ValueError("previous IK job has not finished")
                snap = self.snapshot()
                if self.motion:
                    if not self.transport.quiescent or not self.transport.client.server_is_ready():
                        raise ValueError("action server unavailable or previous goals not terminal")
                    conflict = self.command_conflict()
                    if conflict:
                        raise ValueError(conflict)
                try:
                    self.core.start(snap["left"][:3, 3], snap["left"][:3, :3],
                                    snap["sensor"][:3, :3], snap["wrench"])
                except ValueError as exc:
                    raise ValueError(f"start request: {exc}") from exc
                establishing_reference = True
                self.last_output = {}
                self.fault_wrench_input = None
                self.last_ik_duration_sec = None
                self.ik_execution = IK_EXECUTION_DEFAULTS.copy()
                self.ready_plan = self.latest_target = None
                if self.planner is not None:
                    self.planner.last_diagnostics = None
                self.reference = snap["left"].copy()
                self.reference_quaternion = snap["quaternion"]
                self.fixed_joints = snap["q"][7:].copy()
                self.preview_position = snap["left"][:3, 3].copy()
                self.generation += 1
                self.stop_confirmed = False
                self.last_tick = self.last_snapshot_mono = time.monotonic()
                self.last_snapshot = snap
                self.last_integrated_samples = (None if self.timing_limits_enabled
                                                else self.sample_tokens(snap))
                self.waiting_for_new_samples = False
                self.initialization_pending = self.initialization_samples = None
                self.initialization_motion = None
                if self.motion:
                    self.state, self.reason = "arming", "initializing IK; no motion commands"
                    self.get_logger().info(f"state=arming; {self.reason}")
                    self._initialize(snap, self.generation)
                else:
                    self.state, self.reason = "running", "virtual-feedback preview"
                    self.get_logger().info(f"state=running; {self.reason}")
                response.success, response.message = True, self.reason
            except Exception as exc:
                if establishing_reference and self.state in ("running", "arming"):
                    self.fault(f"start failed: {exc}")
                response.success, response.message = False, str(exc)
            return response

    def _initialize(self, snap, generation):
        self.job_started = time.monotonic()

        def work():
            try:
                planner = self.planner
                if (planner is None or not getattr(planner, "is_available", lambda: True)()
                        or np.max(np.abs(
                        planner.locked_body_neck - snap["q"][14:]))
                        > self.p["stopped_joint_tolerance_rad"]):
                    planner = self.create_planner(snap["q"])
                planner.verify_model_feedback(snap)
                if planner.checker._perform_collision_check(snap["q"]):
                    raise ValueError("self-collision at starting feedback pose")
                # Load/expand the numerical solver before entering the timed
                # control loop. This stationary warmup never sends a goal.
                planner.plan(snap, snap["left"], snap["left"], snap["sensor"][:3, 0])
                with self.lock:
                    if self.closed or generation != self.generation or self.state != "arming":
                        return
                    # Native IK setup can delay Python/DDS callbacks. Leave the
                    # final TF lookup to tick(), which retries unavailable
                    # acquisition-time transforms while the watchdog stays live.
                    # Cache the warmed planner so a later input fault does not
                    # unnecessarily repeat model loading on the next start.
                    self.planner = planner
                    self.initialization_pending = (planner, snap)
                    self.initialization_samples = None
                    self.waiting_for_new_samples = True
                    self.reason = "IK ready; waiting for new wrench/joint feedback and matching TF"
            except Exception as exc:
                with self.lock:
                    if generation == self.generation and not self.closed:
                        self.fault(f"IK initialization: {exc}")

        self.worker = threading.Thread(target=work, daemon=True, name="x-admittance-ik-init")
        self.worker.start()

    def _complete_initialization(self, current):
        """Commit warmed IK only after valid post-warmup feedback advances."""
        if self.initialization_pending is None or self.worker.is_alive():
            return
        planner, initial = self.initialization_pending
        delta = current["q"] - initial["q"]
        absolute = np.abs(delta)
        index = int(np.argmax(absolute))
        limit = self.p["stopped_joint_tolerance_rad"]
        # Retain the measured start/end pair after fault() clears pending IK.
        # This criterion can be exceeded by very small feedback changes; the
        # diagnostics alone cannot distinguish encoder variation from motion.
        self.initialization_motion = {
            "joint": JOINTS[index],
            "delta_rad": float(delta[index]),
            "abs_delta_rad": float(absolute[index]),
            "tolerance_rad": limit,
            "initial_position_rad": float(initial["q"][index]),
            "current_position_rad": float(current["q"][index]),
            "initial_joint_stamp_ns": initial["joint_stamps"][index],
            "current_joint_stamp_ns": current["joint_stamps"][index],
            "elapsed_sec": time.monotonic() - self.job_started,
            "exceeded_joints": [name for name, change in zip(JOINTS, absolute) if change > limit],
        }
        if absolute[index] > limit:
            raise ValueError(
                f"robot moved during IK initialization: {JOINTS[index]} "
                f"|dq|={absolute[index]:.6g} rad ({math.degrees(absolute[index]):.6g} deg), "
                f"limit={limit:g} rad; establish a new reference")
        # Require another complete input batch after the first valid post-warmup
        # snapshot. Repeated cached feedback must never finish initialization.
        if self.initialization_samples is None:
            self.initialization_samples = self.sample_tokens(current)
            return
        if not self.samples_advanced(current, self.initialization_samples):
            return
        try:
            self.core.start(current["left"][:3, 3], current["left"][:3, :3],
                            current["sensor"][:3, :3], current["wrench"])
        except ValueError as exc:
            raise ValueError(f"IK initialization readiness: {exc}") from exc
        self.reference = current["left"].copy()
        self.reference_quaternion = current["quaternion"]
        self.fixed_joints = current["q"][7:].copy()
        self.planner = planner
        self.initialization_pending = self.initialization_samples = None
        self.waiting_for_new_samples = False
        self.last_integrated_samples = (None if self.timing_limits_enabled
                                        else self.sample_tokens(current))
        self.state, self.reason = "running", self.RUNNING_DESCRIPTION
        self.last_tick = self.last_snapshot_mono = time.monotonic()
        self.get_logger().info(f"state=running; {self.reason}")

    def create_planner(self, q):
        return self.build_planner("basic_control.x_admittance_ik", "LeftTcpPlanner", q)

    def build_planner(self, module_name, class_name, q):
        if not self.p["planner_process_enabled"]:
            from importlib import import_module
            planner = getattr(import_module(module_name), class_name)(self, q, self.p, self.config)
            planner.timing_callback = self.record_planner_timing
            return planner
        from basic_control.x_admittance_planner_process import ProcessPlanner
        with self.lock:
            if self.closed:
                raise RuntimeError("controller is closing")
            previous = self._planner_process
            planner = ProcessPlanner(module_name, class_name, q, self.p, self.config)
            planner.timing_callback = self.record_planner_timing
            self._planner_process = planner
        if previous is not None:
            previous.close()
        try:
            planner.initialize()
        except Exception:
            planner.close()
            raise
        return planner

    def planning_direction(self):
        return self.core.direction.copy()

    def control_step(self, snap, dt):
        position = snap["left"][:3, 3] if self.motion else self.preview_position
        rotation = snap["left"][:3, :3] if self.motion else self.reference[:3, :3]
        return self.core.step(snap["wrench"], snap["sensor"][:3, :3], position, rotation, dt)

    def control_while_draining(self, snap, dt):
        # Keep raw hard-load protection even when no new segment can be sent.
        self.core.guard_wrench(snap["wrench"])

    def control_override(self, snap, dt):
        """Optional lifecycle processing before integration/fresh-batch gating."""
        return None

    def validate_session(self, snap, publisher_count=None):
        if np.max(np.abs(snap["q"][7:] - self.fixed_joints)) > self.p["held_joint_tolerance_rad"]:
            raise ValueError("right arm/body/neck moved from the holding reference")
        if self.motion:
            conflict = self.command_conflict(publisher_count)
            if conflict:
                raise ValueError(conflict)

    def tick(self):
        with self.timings.measure("control_callback"):
            self._tick()

    def _tick(self):
        if self.state not in ("running", "arming") or self.closed:
            return
        # DDS graph inspection may block. Do it before acquiring the control
        # mutex, retaining the fresh ownership check on every control tick.
        publisher_count = None
        if self.motion:
            try:
                with self.timings.measure("ownership_query"):
                    publisher_count = self.count_publishers(self.p["trajectory_topic"])
            except Exception as exc:
                with self.lock:
                    self.fault(exc)
                return
        target = None
        with self.timings.measure("control_lock_wait"):
            self.lock.acquire()
        try:
            if self.state not in ("running", "arming") or self.closed:
                return
            try:
                with self.timings.measure("snapshot"):
                    snap = self.snapshot()
                with self.timings.measure("session_validation"):
                    self.validate_session(snap, publisher_count)
                self.last_snapshot, self.last_snapshot_mono = snap, time.monotonic()
                if self.state == "arming":
                    self._complete_initialization(snap)
                    return
                now = time.monotonic()
                dt, self.last_tick = now - self.last_tick, now
                output = self.control_override(snap, dt)
                if output is None and self.transport is not None and self.transport.draining:
                    self.control_while_draining(snap, dt)
                    return
                if output is None and not self.timing_limits_enabled:
                    self.waiting_for_new_samples = not self.samples_advanced(
                        snap, self.last_integrated_samples)
                    if self.waiting_for_new_samples:
                        return
                    self.last_integrated_samples = self.sample_tokens(snap)
                    dt = 1. / self.p["rate_hz"]
                if output is None:
                    with self.timings.measure("admittance"):
                        admittance_started = time.monotonic()
                        try:
                            output = self.control_step(snap, dt)
                        finally:
                            self.performance.record("admittance", time.monotonic()-admittance_started)
                else:
                    # Lifecycle holds consume the observed batch without
                    # integrating or replaying it when compliance resumes.
                    self.last_integrated_samples = self.sample_tokens(snap)
                    self.waiting_for_new_samples = False
                self.last_output = {name: value for name, value in output.items()
                                    if name not in ("position", "rotation")}
                self.preview_position = output["position"].copy()
                target = self.reference.copy()
                target[:3, 3] = output["position"]
                target[:3, :3] = output["rotation"]
                self.latest_target = target.copy()
                self.target_sequence += 1
                if self.motion and output["release_stop"]:
                    self.generation += 1  # Fence off any IK result computed before release.
                    self.ready_plan = None
                    self.transport.cancel()
                elif self.motion and not output.get("suppress_planning", False):
                    with self.timings.measure("plan_handoff"):
                        self._try_completed_plan(snap, target, publisher_count)
                    if self.core.state == "following":
                        self._plan(snap, target, self.generation)
            except Exception as exc:
                # A missing just-arriving TF may be retried within the same
                # freshness budget, while the independent watchdog remains live.
                if isinstance(exc, TransformException):
                    self.last_observation_error = str(exc)
                else:
                    self.fault(exc)
        finally:
            self.lock.release()
        if target is not None and not self.closed and not self.p["async_diagnostics"]:
            # These poses are diagnostics, not motion commands. Neither DDS
            # backpressure nor serialization may hold the control mutex.
            with self.timings.measure("target_publish"):
                self.publish_target(target)

    def publish_diagnostic_target(self):
        with self.lock:
            if (self.closed or self.latest_target is None
                    or self.published_target_sequence == self.target_sequence):
                return
            target = self.latest_target.copy()
            self.published_target_sequence = self.target_sequence
        with self.timings.measure("target_publish"):
            self.publish_target(target)

    def _plan(self, snap, target, generation):
        if self.ready_plan is not None:
            return  # One validated result, never a FIFO of old commands.
        if self.worker is not None and self.worker.is_alive():
            return
        if self.transport.pending is not None:
            return
        self.job_started = time.monotonic()
        reference, direction = self.reference.copy(), self.planning_direction()
        started = self.job_started
        self.ik_execution["last_outcome"] = "planning"

        def work():
            try:
                goal = self.planner.plan(snap, target, reference, direction)
                with self.lock:
                    if self.closed or self.state != "running" or generation != self.generation:
                        return
                    self.last_ik_duration_sec = time.monotonic() - started
                    if (self.timing_limits_enabled
                            and time.monotonic() - started > self.p["ik_timeout_sec"]):
                        raise ValueError("IK/path validation deadline exceeded")
                    if self.p["reuse_completed_plans"]:
                        diagnostics = getattr(self.planner, "last_diagnostics", None) or {}
                        # A joint-limit retry can solve an intermediate target.
                        # Compare the actual validated goal pose with the latest
                        # request, so an old intermediate point cannot pull back.
                        validated_pose = np.asarray(
                            diagnostics.get("goal_left_feedback_aligned_pose",
                                            diagnostics.get("goal_left_base_pose", target)), dtype=float)
                        self.ready_plan = {
                            "goal": goal.copy(), "snapshot": snap,
                            "target": validated_pose.copy(), "generation": generation,
                            "completed_mono": time.monotonic(),
                        }
                        self.ik_execution["completed_waiting_for_input"] += 1
                        self.ik_execution["last_outcome"] = "completed_waiting_for_input"
                        return
                    current = self.snapshot()
                    self.validate_session(current)
                    self._submit_validated_plan(goal, snap, current)
                    self.last_ik_duration_sec = time.monotonic() - started
            except TransformException as exc:
                # Discard this legacy result if the final acquisition-time TF
                # is unavailable. Deferred results retry from tick instead.
                with self.lock:
                    if generation == self.generation and not self.closed:
                        self.last_ik_duration_sec = time.monotonic() - started
                        self.ik_execution["last_outcome"] = "discarded_tf_unavailable"
                        self.ik_execution["discarded_tf_unavailable"] += 1
                        self.last_observation_error = str(exc)
            except Exception as exc:
                with self.lock:
                    if generation == self.generation and not self.closed:
                        self.last_ik_duration_sec = time.monotonic() - started
                        self.ik_execution["last_outcome"] = "failed"
                        self.fault(f"IK/execution: {exc}")

        self.worker = threading.Thread(target=work, daemon=True, name="x-admittance-ik")
        self.worker.start()

    def _submit_validated_plan(self, goal, snap, current):
        """Final feedback guards, shared by legacy and deferred submission."""
        if not self.timing_limits_enabled and not self.samples_advanced(
                current, self.sample_tokens(snap)):
            self.waiting_for_new_samples = True
            self.ik_execution["last_outcome"] = "discarded_no_new_samples"
            self.ik_execution["discarded_no_new_samples"] += 1
            return False
        joint_delta = current["q"][:7] - snap["q"][:7]
        moved_joint = int(np.argmax(np.abs(joint_delta)))
        movement = float(abs(joint_delta[moved_joint]))
        movement_limit = self.p["max_joint_step_rad"] * .25
        current_goal_step = float(np.max(np.abs(goal - current["q"][:7])))
        if movement > movement_limit or current_goal_step > self.p["max_joint_step_rad"]:
            self.ik_execution["last_outcome"] = "discarded_feedback_moved"
            self.ik_execution["discarded_feedback_moved"] += 1
            self.ik_execution["last_feedback_motion"] = {
                "joint": JOINTS[moved_joint], "delta_rad": float(joint_delta[moved_joint]),
                "abs_delta_rad": movement, "limit_rad": movement_limit,
                "goal_step_rad": current_goal_step,
                "goal_step_limit_rad": self.p["max_joint_step_rad"],
                "planning_position_rad": float(snap["q"][moved_joint]),
                "current_position_rad": float(current["q"][moved_joint]),
                "planning_joint_stamp_ns": max(snap.get("joint_stamps", (0,))),
                "current_joint_stamp_ns": max(current.get("joint_stamps", (0,))),
                "elapsed_sec": time.monotonic() - self.job_started,
            }
            return False
        if current_goal_step / self.p["trajectory_horizon_sec"] > self.p["max_joint_speed_rad_s"]:
            raise ValueError("joint speed changed during planning")
        submitted = self.transport.submit(goal)
        self.ik_execution["last_outcome"] = "submitted" if submitted else "not_submitted"
        if submitted:
            self.ik_execution["submitted"] += 1
        return bool(submitted)

    def pending_target_valid(self, snap, planned, latest):
        return True

    def _expire_completed_plan(self, now):
        if (self.ready_plan is not None and
                now - self.ready_plan["completed_mono"] > self.p["ready_plan_max_age_sec"]):
            self.ready_plan = None
            self.ik_execution["expired_completed"] += 1
            self.ik_execution["last_outcome"] = "expired_completed"
            return True
        return False

    def _try_completed_plan(self, snap, latest, publisher_count=None):
        plan = self.ready_plan
        if plan is None:
            return
        if self.closed or self.state != "running" or plan["generation"] != self.generation:
            self.ready_plan = None
            return
        if self._expire_completed_plan(time.monotonic()):
            return
        if (self.transport.pending is not None or getattr(self.transport, "draining", False)
                or not self.samples_advanced(snap, self.sample_tokens(plan["snapshot"]))):
            return  # Retain one result, require fresh complete feedback before send.
        self.ready_plan = None
        if np.max(np.abs(plan["goal"] - snap["q"][:7])) < 1e-9:
            self.ik_execution["discarded_no_joint_progress"] += 1
            self.ik_execution["last_outcome"] = "discarded_no_joint_progress"
            return
        if not self.pending_target_valid(snap, plan["target"], latest):
            self.ik_execution["discarded_superseded_target"] += 1
            self.ik_execution["last_outcome"] = "discarded_superseded_target"
            return
        # tick already checked the current acquisition-time TF, session and
        # hard/spatial limits; reuse its snapshot instead of a second TF query.
        if self._submit_validated_plan(plan["goal"], plan["snapshot"], snap):
            self.ik_execution["submitted_completed"] += 1

    def publish_target(self, target):
        msg = PoseStamped()
        msg.header.frame_id = self.p["base_frame"]
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, target[:3, 3])
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = map(float, self.reference_quaternion)
        self.target_pub.publish(msg)

    def begin_stop(self):
        self.generation += 1
        self.ready_plan = self.latest_target = None
        self.initialization_pending = self.initialization_samples = None
        self.waiting_for_new_samples = False
        self.stop_confirmed = False
        self.stop_anchor = None
        self.stop_quiet_since = None
        self.stop_sample_token = None
        if self.transport is not None:
            self.transport.cancel()
        elif not self.motion:
            self.stop_confirmed = True  # Only the virtual preview was executing.
            if self.state == "stopping":
                self.state, self.reason = "observing", "virtual preview stopped"

    def fault(self, reason):
        if self.state == "fault" or self.closed:
            return
        self.state, self.reason = "fault", str(reason)
        self.core.fault(reason)
        self.get_logger().error("Latched fault: " + str(reason))
        self.begin_stop()

    def stop(self, _, response):
        with self.lock:
            if self.state != "fault":
                self.state, self.reason = "stopping", "operator stop requested"
                self.core.stop()
            self.begin_stop()
            response.success = True
            response.message = "stop requested; check stop_confirmed in status"
            return response

    def reset(self, _, response):
        with self.lock:
            try:
                if self.state in ("running", "arming") or not self.stop_confirmed:
                    raise ValueError("stop first and await stop confirmation")
                if self.worker is not None and self.worker.is_alive():
                    raise ValueError("wait for the fenced-off IK worker to finish")
                self.snapshot()
                self.core.reset()
                self.state, self.reason = "observing", "reset; start will capture a new reference"
                self.reference = self.fixed_joints = None
                self.last_integrated_samples = None
                self.waiting_for_new_samples = False
                self.last_output = {}
                self.initialization_motion = None
                self.fault_wrench_input = None
                self.last_ik_duration_sec = None
                self.ik_execution = IK_EXECUTION_DEFAULTS.copy()
                self.ready_plan = self.latest_target = None
                if self.planner is not None:
                    self.planner.last_diagnostics = None
                response.success, response.message = True, self.reason
            except Exception as exc:
                response.success, response.message = False, str(exc)
            return response

    def watchdog(self):
        with self.lock:
            if self.closed:
                return
            now = time.monotonic()
            try:
                self._expire_completed_plan(now)
                process = getattr(self, "_planner_process", None)
                if (self.state in ("running", "arming") and process is not None
                        and not process.is_alive()):
                    raise ValueError("numerical planner process unavailable")
                if self.transport is not None and self.timing_limits_enabled:
                    self.transport.check_deadlines(now, self.p["action_timeout_sec"])
                if self.state in ("running", "arming") and self.timing_limits_enabled:
                    if self.force is None or now - self.force[1] > self.p["max_data_age_sec"]:
                        raise ValueError("force watchdog timeout")
                    self.validate_stamp(self.force[0], "zeroed wrench (watchdog)")
                    self.joint_snapshot()
                    if now - self.last_snapshot_mono > self.p["max_data_age_sec"]:
                        raise ValueError("TF/control observation watchdog timeout")
                    limit = (self.p["initialization_timeout_sec"] if self.state == "arming"
                             else self.p["ik_timeout_sec"])
                    if (self.worker is not None and self.worker.is_alive()
                            and now - self.job_started > limit):
                        raise ValueError("IK worker deadline exceeded")
                    if self.state == "running" and now - self.last_tick > self.config.max_dt_sec:
                        raise ValueError("control executor watchdog timeout")
                elif self.state in ("stopping", "fault") and not self.stop_confirmed:
                    if self.transport is not None and not self.transport.quiescent:
                        return
                    q, _ = self.joint_snapshot()
                    if not self.timing_limits_enabled:
                        token = tuple(self.joints[name][1] for name in JOINTS[:7])
                        if self.stop_sample_token is not None and not all(
                                new > old for new, old in zip(token, self.stop_sample_token)):
                            return
                        self.stop_sample_token = token
                    if (self.stop_anchor is None or np.max(np.abs(q[:7] - self.stop_anchor))
                            > self.p["stopped_joint_tolerance_rad"]):
                        self.stop_anchor, self.stop_quiet_since = q[:7].copy(), now
                    elif now - self.stop_quiet_since >= self.p["stop_settle_sec"]:
                        self.stop_confirmed = True
                        if self.state == "stopping":
                            self.state = "observing"
                            self.reason = "stop confirmed from joint feedback"
            except Exception as exc:
                self.last_observation_error = str(exc)
                self.fault(exc)

    def publish_status(self):
        with self.timings.measure("status_snapshot"):
            value = self._status_snapshot()
        with self.timings.measure("status_encode"):
            encoded = json.dumps(value, ensure_ascii=False, allow_nan=False)
        with self.timings.measure("status_publish"):
            self.status_pub.publish(String(data=encoded))

    def record_planner_timing(self, event):
        value = dict(event)
        stage, duration = value.pop("stage"), value.pop("duration_sec")
        value["solver_sequence"] = value.pop("sequence")
        self.performance.record(stage, duration, **value)

    def log_performance(self):
        # Formatting and terminal/file IO never hold the control mutex.
        for line in self.performance.log_lines():
            self.get_logger().info(line)

    def _status_snapshot(self):
        with self.lock:
            if self.state == "observing":
                try:
                    self.last_snapshot = self.snapshot()
                except Exception as exc:
                    self.last_observation_error = str(exc)
            now_ros, now_mono = self.get_clock().now().nanoseconds, time.monotonic()
            received = self.last_force_received
            value = {
                "instance": self.instance_info,
                "mode": "motion" if self.motion else "read_only_preview",
                "state": self.state, "core_state": self.core.state, "reason": self.reason,
                "stop_confirmed": self.stop_confirmed,
                "enforce_timing_limits": self.timing_limits_enabled,
                "waiting_for_new_samples": self.waiting_for_new_samples,
                "ik_initialization": ("waiting_for_feedback" if self.initialization_pending is not None
                                      else "building_and_warming" if self.state == "arming" else None),
                "ik_initialization_motion": self.initialization_motion,
                "external_action_goals": self.external_action_goals,
                "wrench_frame": self.p["sensor_frame"], "torque_origin": "sensor",
                "fault_wrench_input": self.fault_wrench_input,
                "wrench_N_Nm": None if self.force is None else self.force[2].tolist(),
                "force_age_sec": None if self.force is None else
                (now_ros - self.force[0]) / 1e9,
                "wrench_input": {
                    "received": received is not None,
                    "last_message_stamp_ns": None if received is None else received[0],
                    "last_value_N_Nm": self.last_received_wrench,
                    "last_message_age_sec": None if received is None else
                    (now_ros - received[0]) / 1e9,
                    "last_arrival_age_sec": None if received is None else
                    now_mono - received[1],
                    "last_error": self.last_force_error,
                },
                "force_limits_configured": self.config.limits_configured,
                "feedback_source": ("robot TF" if self.motion
                                    else "virtual target (not robot feedback)"),
                "motion_goal_count": 0 if self.transport is None else self.transport.sent,
                "last_observation_error": self.last_observation_error,
                "sample_timing": self.sample_timing,
                **self.last_output,
                "last_ik_duration_sec": self.last_ik_duration_sec,
                "ik_backend": self.p["ik_backend"],
                "collision_check_enabled": self.p["collision_check_enabled"],
                "ik_diagnostics": getattr(self.planner, "last_diagnostics", None),
                "planner_execution": self.planner_execution_status(),
                "ik_execution": self.ik_execution.copy(),
                "action_execution": self.action_execution_status(now_mono),
                "completed_plan": {
                    "pending": self.ready_plan is not None,
                    "age_sec": (None if self.ready_plan is None else
                                now_mono - self.ready_plan["completed_mono"]),
                    "max_age_sec": self.p["ready_plan_max_age_sec"],
                },
                "async_diagnostics": self.p["async_diagnostics"],
                "target_sequence": self.target_sequence,
                **self.control_status(),
            }
            if self.last_snapshot is not None and self.reference is not None:
                value["actual_tcp_position_base_m"] = self.last_snapshot["left"][:3, 3].tolist()
                value.update(self.feedback_status())
            value = deepcopy(value)
        value["tf_receive"] = self.tf_receiver.status()
        value["callback_timing"] = self.timings.snapshot()
        value["performance"] = self.performance.snapshot()
        executor = getattr(self, "executor", None)
        if executor is not None and hasattr(executor, "scheduling_status"):
            value["executor_scheduling"] = executor.scheduling_status()
        return value

    def planner_execution_status(self):
        process = getattr(self, "_planner_process", None)
        if process is not None:
            return process.status()
        return {"backend": "local_thread" if self.motion else "disabled_preview"}

    def destroy_node(self):
        self.closed = True
        self.generation += 1
        self.ready_plan = None
        process = getattr(self, "_planner_process", None)
        if process is not None:
            process.close()
        elif self.planner is not None:
            close = getattr(self.planner, "close", None)
            if close is not None:
                close()
        receiver = getattr(self, "tf_receiver", None)
        if receiver is not None:
            receiver.close()
        return super().destroy_node()

    def action_execution_status(self, now_mono):
        if self.transport is None:
            return None
        handles = getattr(self.transport, "handles", {})
        cancelled_at = getattr(self.transport, "cancelled_at", None)
        draining = bool(getattr(self.transport, "draining", False))
        return {
            "pending_acceptance": getattr(self.transport, "pending", None) is not None,
            "active_goal_count": len(handles) if isinstance(handles, dict) else None,
            "cancellation_draining": draining,
            "cancellation_age_sec": (max(0., now_mono - cancelled_at)
                                     if draining and isinstance(cancelled_at, (float, int)) else None),
            "quiescent": bool(getattr(self.transport, "quiescent", False)),
        }

    def control_status(self):
        return {
            "axis": "startup sensor +X, frozen in base_link",
            "direction_base": None if self.core.direction is None else self.core.direction.tolist(),
            "speed_m_s": self.core.speed,
            "s_cmd_m": self.core.displacement,
        }

    def feedback_status(self):
        return {"actual_s_measured_m": float(self.core.direction @ (
            self.last_snapshot["left"][:3, 3] - self.reference[:3, 3]))}


def main(args=None, *, node_type):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)

    def terminate(_number, _frame):
        raise KeyboardInterrupt

    previous_sigterm = signal.signal(signal.SIGTERM, terminate)
    try:
        node = node_type()
        executor.add_node(node)
        node.get_logger().info(
            "Callback executor: managed_multithreaded; workers=4; "
            "bounded dispatch with completion notifications")
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            with node.lock:
                node.state = "stopping" if node.state != "fault" else "fault"
                node.core.stop()
                node.begin_stop()
            # Keep action callbacks alive while cancellation/late acceptance drains.
            deadline = time.monotonic() + 1.
            while rclpy.ok() and time.monotonic() < deadline and not node.stop_confirmed:
                executor.spin_once(timeout_sec=.02)
            with node.lock:
                if not node.stop_confirmed:
                    node.get_logger().error(
                        "Exit: stop not confirmed; inspect the controller/hardware")
                node.closed = True
                node.generation += 1
            executor.remove_node(node)
        shutdown_executor(executor)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        signal.signal(signal.SIGTERM, previous_sigterm)


