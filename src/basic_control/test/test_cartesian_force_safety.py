"""Mocked ROS adapter checks: no ROS context, DDS or hardware commands."""

from dataclasses import replace
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import threading
from unittest.mock import Mock

import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped, TransformStamped, WrenchStamped
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import TransformException

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from basic_control import cartesian_force_safety as module  # noqa: E402
from basic_control import admittance_node as base  # noqa: E402
from basic_control import x_admittance_action as actions  # noqa: E402
from basic_control import x_admittance_ik as ik  # noqa: E402
from basic_control import x_axis_admittance as entry  # noqa: E402
from basic_control.cartesian_force_safety_core import (  # noqa: E402
    CartesianForceSafetyController, CartesianSafetyConfig, rotvec_to_matrix,
)
from basic_control.cartesian_force_safety_ik import CartesianTcpPlanner  # noqa: E402


@pytest.fixture
def preview(monkeypatch):
    values, publishers, subscriptions = {"use_sim_time": False}, {}, []
    now = [100.]
    monkeypatch.setattr(base.Node, "__init__", lambda *a, **k: None)
    monkeypatch.setattr(base.Node, "declare_parameter",
                        lambda self, name, value, *a: values.setdefault(name, value))
    monkeypatch.setattr(base.Node, "get_parameter",
                        lambda self, name: SimpleNamespace(value=values[name]))
    monkeypatch.setattr(base.Node, "get_logger", lambda self: Mock())
    monkeypatch.setattr(base.Node, "get_clock", lambda self: SimpleNamespace(
        now=lambda: Time(seconds=now[0])))
    monkeypatch.setattr(base.Node, "create_subscription",
                        lambda self, kind, topic, *a, **k: subscriptions.append(topic))
    monkeypatch.setattr(base.Node, "create_service", Mock())
    monkeypatch.setattr(base.Node, "create_timer", Mock())
    monkeypatch.setattr(base.Node, "count_publishers", lambda *a: 0)
    monkeypatch.setattr(base.Node, "resolve_topic_name", lambda self, name: name)

    def publisher(self, kind, name, *args):
        publishers[name] = Mock()
        return publishers[name]

    monkeypatch.setattr(base.Node, "create_publisher", publisher)
    receiver = SimpleNamespace(buffer=Mock(), listener=Mock(), close=Mock(),
                               status=lambda: {"executor": "test_receiver"})
    monkeypatch.setattr(base, "DedicatedTFReceiver", Mock(return_value=receiver))
    clock = SimpleNamespace(monotonic=lambda: now[0])
    monkeypatch.setattr(base, "time", clock)
    monkeypatch.setattr(module, "time", clock)
    node = module.CartesianForceSafety()
    snap = {"q": np.zeros(20), "wrench": np.zeros(6), "sensor": np.eye(4),
            "left": np.eye(4), "right": np.eye(4), "wrench_tcp": np.eye(4),
            "quaternion": [0., 0., 0., 1.], "force_stamp": 100_000_000_000,
            "joint_stamps": (100_000_000_000,) * 20}
    node.snapshot = Mock(side_effect=lambda: {
        name: value.copy() if hasattr(value, "copy") else value for name, value in snap.items()})
    return node, now, snap, publishers, subscriptions, values


def start(node):
    response = node.start(None, SimpleNamespace())
    assert response.success, response.message


def test_existing_x_axis_entry_now_selects_six_axis_with_existing_node_name(monkeypatch):
    runner = Mock()
    monkeypatch.setattr(entry, "run_node", runner)
    entry.main(["--ros-args"])
    runner.assert_called_once_with(["--ros-args"], node_type=module.CartesianForceSafety)
    assert entry.XAxisAdmittance.NODE_NAME == "x_axis_admittance"
    assert entry.DEFAULTS["enable_motion"] is False


def test_preview_defaults_to_no_motion_and_returns_both_position_and_orientation(preview):
    node, now, snap, publishers, subscriptions, _ = preview
    assert not node.motion and node.transport is None and node.planner is None
    assert set(publishers) == {"~/status", "~/target_tcp"}
    assert subscriptions == ["/kl6e/wrench_compensated_zeroed", "/joint_states"]
    start(node)
    snap["wrench"][:] = [4., 0., 0., 0., 0., .4]
    for _ in range(100):
        now[0] += .02
        node.tick()
    assert node.state == "running" and node.core.offset[0] < 0. and node.core.offset[5] < 0.
    target = publishers["~/target_tcp"].publish.call_args.args[0]
    assert target.pose.position.x < 0. and target.pose.orientation.z < 0.
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    assert status["mode"] == "read_only_preview" and status["motion_goal_count"] == 0
    assert len(status["correction_m_rad"]) == 6 and len(status["tcp_wrench_base_N_Nm"]) == 6
    assert status["tcp_wrench_origin"] == "left_gripper_link"
    assert status["instance"]["source_file"].endswith("cartesian_force_safety.py")
    assert status["instance"]["status_schema_version"] == 3
    assert status["tf_receive"]["executor"] == "test_receiver"
    assert status["planner_execution"]["backend"] == "disabled_preview"
    assert node.transport is None and node.planner is None


def test_numerical_worker_death_faults_even_without_timing_watchdogs(preview):
    node, *_ = preview
    start(node)
    node.config = replace(node.config, enforce_timing_limits=False)
    node._planner_process = SimpleNamespace(is_alive=lambda: False)
    node.watchdog()
    assert node.state == "fault"
    assert "numerical planner process unavailable" in node.reason


def test_stop_and_restart_recapture_current_pose_without_returning_home(preview):
    node, now, snap, publishers, _, _ = preview
    start(node)
    node.stop(None, SimpleNamespace())
    assert node.stop_confirmed and node.state == "observing"
    snap["left"][:3, 3] = [.2, .1, .3]
    start(node)
    np.testing.assert_array_equal(node.reference[:3, 3], [.2, .1, .3])
    now[0] += .02
    node.tick()
    target = publishers["~/target_tcp"].publish.call_args.args[0]
    assert target.pose.position.x == .2


def test_motion_requires_explicit_hard_force_and_torque_limits(preview):
    node, *_ = preview
    node.motion = True
    with pytest.raises(ValueError, match="force_limits_n AND torque_limits_nm"):
        node._validate_parameters()


@pytest.mark.parametrize("failed_module,error", [
    ("pinocchio", ModuleNotFoundError("No module named 'pinocchio'")),
    ("ik_solver_pkg.robot_control.ymbot_ikf_waypoint_gripper",
     ImportError("cannot import name 'casadi' from 'pinocchio'")),
    ("pinocchio", OSError("libpinocchio.so: cannot open shared object file")),
])
def test_ik_import_failure_identifies_interpreter_and_environment_recovery(
        monkeypatch, failed_module, error):
    def importer(name):
        if name == failed_module:
            raise error
        return Mock()

    monkeypatch.setattr(ik, "import_module", importer)
    with pytest.raises(RuntimeError) as caught:
        ik.check_ik_dependencies()
    message = str(caught.value)
    assert failed_module in message and str(error) in message
    assert sys.executable in message and "conda activate lerobot" in message
    assert "source /opt/ros/jazzy/setup.bash" in message
    assert "install/setup.bash" in message
    assert caught.value.__cause__ is error


def test_preview_skips_ik_dependency_check(preview, monkeypatch):
    check = Mock(side_effect=RuntimeError("IK unavailable"))
    monkeypatch.setattr(ik, "check_ik_dependencies", check)
    node = module.CartesianForceSafety()
    check.assert_not_called()
    assert not node.motion and node.transport is None and node.planner is None


@pytest.mark.parametrize("dependencies_available", [False, True])
def test_motion_checks_dependencies_before_creating_control_endpoints(
        preview, monkeypatch, dependencies_available):
    *_, values = preview
    values.update(enable_motion=True, force_limits_n=[10.] * 3, torque_limits_nm=[1.] * 3)
    stream = Mock()
    monkeypatch.setattr(actions, "ActionStream", stream)
    base.DedicatedTFReceiver.reset_mock()
    base.Node.create_service.reset_mock()

    def check():
        stream.assert_not_called()
        base.DedicatedTFReceiver.assert_not_called()
        base.Node.create_service.assert_not_called()
        if not dependencies_available:
            raise RuntimeError("IK unavailable")

    check_mock = Mock(side_effect=check)
    monkeypatch.setattr(ik, "check_ik_dependencies", check_mock)
    if dependencies_available:
        node = module.CartesianForceSafety()
        assert node.motion and node.planner is None
        stream.assert_called_once()
        assert base.Node.create_service.call_count == 3
    else:
        with pytest.raises(RuntimeError, match="IK unavailable"):
            module.CartesianForceSafety()
        stream.assert_not_called()
        base.DedicatedTFReceiver.assert_not_called()
        base.Node.create_service.assert_not_called()
    check_mock.assert_called_once_with()


@pytest.mark.parametrize("tolerance, value, separation, limit", [
    ("ik_position_tolerance_m", .001, "max_command_lead_m", .001),
    ("ik_position_tolerance_m", .002, "max_command_lead_m", .001),
    ("ik_orientation_tolerance_rad", .006, "max_command_angle_rad", .006),
    ("ik_orientation_tolerance_rad", .007, "max_command_angle_rad", .006),
])
def test_motion_rejects_holding_tolerance_at_or_beyond_separation_limit(
        preview, monkeypatch, tolerance, value, separation, limit):
    *_, values = preview
    values.update(enable_motion=True, force_limits_n=[10.] * 3, torque_limits_nm=[1.] * 3)
    values.update({tolerance: value, separation: limit})
    dependency_check = Mock()
    monkeypatch.setattr(ik, "check_ik_dependencies", dependency_check)
    base.Node.create_service.reset_mock()
    with pytest.raises(ValueError, match="IK/holding tolerances must be smaller"):
        module.CartesianForceSafety()
    dependency_check.assert_not_called()
    base.Node.create_service.assert_not_called()


def test_hard_stop_latches_cancels_arm_and_emits_no_new_target(preview):
    node, now, snap, publishers, _, _ = preview
    node.config = replace(node.config, force_limits_n=(10.,) * 3, torque_limits_nm=(1.,) * 3)
    node.core = CartesianForceSafetyController(node.config)
    start(node)
    snap["wrench"][0] = 4.
    now[0] += .02
    node.tick()
    assert node.core.offset[0] < 0.
    emitted = publishers["~/target_tcp"].publish.call_count
    node.motion = True
    node.transport = SimpleNamespace(draining=False, cancel=Mock(), submit=Mock())
    snap["wrench"][0] = 10.
    now[0] += .02
    node.tick()
    assert node.state == "fault"
    np.testing.assert_array_equal(node.core.offset, np.zeros(6))
    node.transport.cancel.assert_called_once()
    node.transport.submit.assert_not_called()
    assert publishers["~/target_tcp"].publish.call_count == emitted
    snap["wrench"][:] = 0.
    now[0] += .02
    node.tick()
    assert node.state == "fault"


def test_sensor_hard_limit_in_callback_cancels_without_waiting_for_control_tick(preview):
    node, _, _, _, _, _ = preview
    node.core = CartesianForceSafetyController(replace(
        node.config, force_limits_n=(10.,) * 3, torque_limits_nm=(1.,) * 3))
    start(node)
    msg = WrenchStamped()
    msg.header.frame_id = "sensor_frame"
    msg.header.stamp = Time(seconds=100.).to_msg()
    msg.wrench.torque.z = 1.
    node.on_force(msg)
    assert node.state == "fault" and node.force is None


def test_tcp_lever_arm_uses_force_acquisition_time_even_with_newer_feedback(preview):
    node, now, _, _, _, _ = preview
    force_stamp = 99_910_000_000
    node.force = (force_stamp, now[0], np.zeros(6))
    node.joints = {name: (0., 100_000_000_000, now[0]) for name in base.JOINTS}

    def lookup(parent, frame, point):
        tf = TransformStamped()
        tf.header.stamp = Time(nanoseconds=point.nanoseconds or 100_000_000_000).to_msg()
        tf.transform.rotation.w = 1.
        if frame == "left_gripper_link":
            tf.transform.translation.z = .1 if point.nanoseconds else .12
        return tf

    node.tf_buffer.lookup_transform.side_effect = lookup
    snap = module.CartesianForceSafety.snapshot(node)
    assert snap["left"][2, 3] == .12 and snap["wrench_tcp"][2, 3] == .1
    calls = node.tf_buffer.lookup_transform.call_args_list
    assert calls[-1].args[1] == "left_gripper_link"
    assert calls[-1].args[2].nanoseconds == force_stamp
    assert node.sample_timing["preview_timing_ok"] and not node.sample_timing["motion_timing_ok"]


@pytest.mark.parametrize("timing_limits", [False, True])
def test_motion_pairs_joint_history_with_both_tcp_tf_chains(preview, timing_limits):
    node, now, _, _, _, _ = preview
    node.motion = True
    node.config = replace(node.config, enforce_timing_limits=timing_limits)
    origin = 99_920_000_000
    for step in range(4):
        msg = JointState()
        msg.header.stamp = Time(nanoseconds=origin + step * 20_000_000).to_msg()
        msg.name = list(base.JOINTS)
        msg.position = [0.] * 20
        msg.position[0], msg.position[7] = step * .001, -step * .001
        node.on_joints(msg)
    force_stamp = origin + 10_000_000
    node.force = (force_stamp, now[0], np.zeros(6))
    available = {"left_gripper_link": origin + 40_000_000,
                 "right_gripper_link": origin + 20_000_000}

    def lookup(parent, frame, point):
        stamp = point.nanoseconds or available[frame]
        tf = TransformStamped()
        tf.header.stamp = Time(nanoseconds=stamp).to_msg()
        tf.transform.rotation.w = 1.
        if frame in available:
            if stamp > available[frame]:
                raise TransformException("future TF")
            direction = 1. if frame == "left_gripper_link" else -1.
            tf.transform.translation.x = direction * (stamp - origin) / 20_000_000 * .001
        return tf

    node.tf_buffer.lookup_transform.side_effect = lookup
    snapshot = module.CartesianForceSafety.snapshot(node)
    selected = origin + 20_000_000
    assert snapshot["joint_stamps"] == (selected,) * 20
    assert snapshot["feedback_tf_stamps"] == (selected, selected)
    assert snapshot["q"][0] == snapshot["left"][0, 3] == .001
    assert snapshot["q"][7] == snapshot["right"][0, 3] == -.001
    assert snapshot["wrench_tcp"][0, 3] == .0005  # Still at FORCE acquisition time.
    assert node.sample_timing["joint_tf_alignment_lag_sec"] == .04
    assert node.sample_timing["groups"]["feedback"]["skew_sec"] == 0.
    assert node.joints[base.JOINTS[0]][0] == .003  # Live feedback is not overwritten.
    available["right_gripper_link"] += 20_000_000
    advanced = module.CartesianForceSafety.snapshot(node)
    assert advanced["q"][0] == advanced["left"][0, 3] == .002
    assert advanced["joint_stamps"][0] > snapshot["joint_stamps"][0]


def test_motion_waits_for_matching_tf_without_substituting_latest_joint_positions(preview):
    node, now, _, _, _, _ = preview
    node.motion = True
    msg = JointState()
    msg.name, msg.position = list(base.JOINTS), [0.] * 20
    msg.header.stamp = Time(seconds=100.).to_msg()
    node.on_joints(msg)
    node.force = (99_980_000_000, now[0], np.zeros(6))
    available = [99_980_000_000]

    def lookup(parent, frame, point):
        tf = TransformStamped()
        tf.header.stamp = Time(nanoseconds=point.nanoseconds or available[0]).to_msg()
        tf.transform.rotation.w = 1.
        return tf

    node.tf_buffer.lookup_transform.side_effect = lookup
    with pytest.raises(TransformException, match="covered by both TCP TF chains"):
        module.CartesianForceSafety.snapshot(node)
    available[0] = 100_000_000_000
    snapshot = module.CartesianForceSafety.snapshot(node)
    assert snapshot["feedback_tf_stamps"] == (100_000_000_000,) * 2
    assert snapshot["joint_stamps"] == (100_000_000_000,) * 20


@pytest.mark.parametrize("side", [0, 1])
@pytest.mark.parametrize("failure", ["position", "orientation"])
def test_model_mismatch_still_rejects_and_identifies_arm_error_and_stamps(side, failure):
    planner = object.__new__(CartesianTcpPlanner)
    planner.p = {"ik_position_tolerance_m": .0002, "ik_orientation_tolerance_rad": .001}
    planner.forward = Mock(return_value=(np.eye(4), np.eye(4)))
    snapshot = {"q": np.zeros(20), "left": np.eye(4), "right": np.eye(4),
                "joint_stamps": (100_000_000_000,) * 20,
                "feedback_tf_stamps": (100_000_000_000,) * 2}
    planner.verify_model_feedback(snapshot)
    if failure == "position":
        snapshot[("left", "right")[side]][0, 3] = .0003
    else:
        snapshot[("left", "right")[side]][:3, :3] = rotvec_to_matrix([.002, 0., 0.])
    with pytest.raises(ValueError) as caught:
        planner.verify_model_feedback(snapshot)
    message = str(caught.value)
    assert f"arm={('left', 'right')[side]}" in message
    assert "limit 0.2 mm" in message and "limit 0.001 rad" in message
    assert "joint_stamp_ns=100000000000" in message
    assert "tcp_tf_stamp_ns=100000000000" in message


@pytest.mark.parametrize("motion", [False, True])
def test_tcp_lever_arm_tf_is_included_in_the_full_motion_time_span(preview, motion):
    node, now, _, _, _, _ = preview
    node.motion = motion
    node.force = (99_950_000_000, now[0], np.zeros(6))
    node.joints = {name: (0., 99_900_000_000, now[0]) for name in base.JOINTS}

    def lookup(parent, frame, point):
        tf = TransformStamped()
        stamp = 99_900_000_000
        if frame == "sensor_frame":
            stamp = 99_950_000_000
        elif frame == "left_gripper_link" and point.nanoseconds:
            stamp = 100_000_000_000
        tf.header.stamp = Time(nanoseconds=stamp).to_msg()
        tf.transform.rotation.w = 1.
        return tf

    node.tf_buffer.lookup_transform.side_effect = lookup
    if motion:
        with pytest.raises(ValueError, match="sample skew too large"):
            module.CartesianForceSafety.snapshot(node)
    else:
        module.CartesianForceSafety.snapshot(node)
    assert node.sample_timing["skew_sec"] == pytest.approx(.1)
    assert node.sample_timing["newest_source"] == "wrench_tcp_tf"
    assert not node.sample_timing["motion_timing_ok"]


def test_external_target_drives_nominal_pose_and_expiration_latches_fault(preview):
    node, now, snap, _, _, _ = preview
    node.p["use_target_topic"] = True
    msg = PoseStamped()
    msg.header.frame_id = "base_link"
    msg.header.stamp = Time(seconds=now[0]).to_msg()
    msg.pose.orientation.w = 1.
    msg.pose.position.y = .0001
    node.on_target(msg)
    snap["nominal_target"] = node.target_snapshot()
    start(node)
    now[0] += .02
    node.tick()
    assert node.preview_target[1, 3] == .0001 and node.core.state == "following"
    # Independent target check must still stop if the ordinary input watchdog is
    # blocked from observing another tick (its conditions are replaced here).
    node.force = (100_000_000_000, now[0], np.zeros(6))
    node.joint_snapshot = Mock(return_value=(np.zeros(20), 100_000_000_000))
    node.validate_stamp = Mock()
    node.p["max_data_age_sec"] = 1.
    node.config = replace(node.config, max_dt_sec=1.)
    now[0] += .2
    node.watchdog()
    assert node.state == "fault" and "target watchdog timeout" in node.reason


@pytest.mark.parametrize("failure", ["frame", "quaternion", "position", "repeated_stamp"])
def test_invalid_external_target_stops_active_run(preview, failure):
    node, _, _, _, _, _ = preview
    start(node)
    msg = PoseStamped()
    msg.header.frame_id = "base_link"
    msg.header.stamp = Time(seconds=100.).to_msg()
    msg.pose.orientation.w = 1.
    if failure == "frame":
        msg.header.frame_id = "sensor_frame"
    elif failure == "quaternion":
        msg.pose.orientation.w = 0.
    elif failure == "position":
        msg.pose.position.x = float("nan")
    else:
        node.on_target(msg)
    node.on_target(msg)
    assert node.state == "fault" and node.nominal_target is None


@pytest.mark.parametrize("failure", ["position_lead", "angle_lead", "workspace"])
def test_cartesian_target_feedback_limits_stop_before_planning(preview, failure):
    node, now, snap, _, _, _ = preview
    start(node)
    node.p["use_target_topic"] = True
    snap["nominal_target"] = np.eye(4)
    if failure == "position_lead":
        snap["nominal_target"][0, 3] = .003
    elif failure == "angle_lead":
        snap["nominal_target"][:3, :3] = rotvec_to_matrix([.04, 0., 0.])
    else:
        snap["nominal_target"][0, 3] = .03
    now[0] += .02
    node.tick()
    assert node.state == "fault"


def test_cartesian_planner_allows_pose_correction_and_checks_six_axis_workspace():
    planner = object.__new__(CartesianTcpPlanner)
    planner.config = CartesianSafetyConfig()
    pose = np.eye(4)
    pose[:3, 3] = [.001, .002, .003]
    pose[:3, :3] = rotvec_to_matrix([.04, .02, .01])
    planner.validate_path_pose(pose, np.eye(4), None)
    pose[:3, :3] = rotvec_to_matrix([.2, 0., 0.])
    with pytest.raises(ValueError, match="orientation travel"):
        planner.validate_path_pose(pose, np.eye(4), None)


@pytest.mark.parametrize("failure", ["position", "orientation"])
def test_ik_target_rejection_reports_residuals_and_retains_replay_data(failure):
    planner = object.__new__(CartesianTcpPlanner)
    planner.backend, planner.solve_sequence, planner.timing_callback = "casadi", 0, None
    planner.p = {**base.DEFAULTS, "ik_position_tolerance_m": .0002,
                 "ik_orientation_tolerance_rad": .001, "path_samples": 3}
    planner.config = CartesianSafetyConfig()
    planner.locked_body_neck = np.zeros(6)
    planner.indices = list(range(20))
    planner.model = SimpleNamespace(lowerPositionLimit=-np.ones(20), upperPositionLimit=np.ones(20))
    planner.configuration = lambda q: q.copy()
    planner.forward = lambda q: (np.eye(4), np.eye(4))
    planner.checker = SimpleNamespace(_perform_collision_check=Mock(return_value=False))
    planner.ik = SimpleNamespace(solve_ik=Mock(return_value=(np.zeros(14), np.zeros(14))))
    snapshot = {"q": np.zeros(20), "left": np.eye(4), "right": np.eye(4),
                "force_stamp": 100_000_000_000, "joint_stamps": (100_000_000_000,) * 20}
    target = np.eye(4)
    if failure == "position":
        target[0, 3] = .0003
    else:
        target[:3, :3] = rotvec_to_matrix([.002, 0., 0.])
    with pytest.raises(ValueError, match="IK TCP target error") as caught:
        planner.plan(snapshot, target, np.eye(4), None)
    assert "position_error=" in str(caught.value) and "orientation_error=" in str(caught.value)
    assert "limit 0.2 mm" in str(caught.value) and "limit 0.001 rad" in str(caught.value)
    evidence = planner.last_diagnostics
    assert evidence["outcome"] == "failed" and evidence["stage"] == "tcp_target_validation"
    assert evidence["total_duration_sec"] >= evidence["ik_duration_sec"] >= 0.
    assert evidence["position_error_m"] == pytest.approx(.0003 if failure == "position" else 0.)
    assert evidence["orientation_error_rad"] == pytest.approx(.002 if failure == "orientation" else 0.)
    assert evidence["feedback_q_rad"] == [0.] * 20
    np.testing.assert_array_equal(evidence["target_base_pose"], target)
    json.dumps(evidence, allow_nan=False)


def untimed(node):
    node.config = replace(node.config, enforce_timing_limits=False)
    node.core = CartesianForceSafetyController(node.config, dt=1. / node.p["rate_hz"])


def test_real_motion_does_not_plan_for_unloaded_feedback_noise_inside_ik_tolerance(preview):
    node, now, snap, publishers, _, _ = preview
    untimed(node)
    start(node)
    node.motion = True
    node.p.update(ik_position_tolerance_m=.0002, ik_orientation_tolerance_rad=.001)
    node.transport = SimpleNamespace(draining=False, pending=None, sent=0,
                                     cancel=Mock(), submit=Mock())
    node._plan = Mock()
    for sign in (-1., 1.) * 5:
        snap["left"][:3, 3] = np.array([9.589e-7, 3.3734e-6, -8.2205e-6]) * sign
        snap["left"][:3, :3] = rotvec_to_matrix([0., 0., 2.395e-5 * sign])
        snap["force_stamp"] += 20_000_000
        snap["joint_stamps"] = (snap["force_stamp"],) * 20
        now[0] += .02
        node.tick()
        assert node.state == "running" and node.core.state == "holding"
        np.testing.assert_array_equal(node.core.offset, np.zeros(6))
    node._plan.assert_not_called()
    node.transport.cancel.assert_not_called()
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    assert status["tracking_snapshot"]["motion_required"] is False
    assert status["tracking_snapshot"]["motion_position_tolerance_m"] == .0002


def test_loaded_motion_integrates_below_tolerance_and_plans_after_crossing_it(preview):
    node, now, snap, _, _, _ = preview
    untimed(node)
    start(node)
    node.motion = True
    node.p.update(ik_position_tolerance_m=.0002, ik_orientation_tolerance_rad=.001)
    node.transport = SimpleNamespace(draining=False, pending=None, sent=0,
                                     cancel=Mock(), submit=Mock())
    node._plan = Mock()
    snap["wrench"][0] = 4.
    for _ in range(30):
        now[0] += .02
        snap["force_stamp"] += 20_000_000
        snap["joint_stamps"] = (snap["force_stamp"],) * 20
        node.tick()
        if np.linalg.norm(node.core.offset[:3]) <= .0002:
            node._plan.assert_not_called()
            assert node.core.state == "holding"
        else:
            break
    node._plan.assert_called_once()
    assert .0002 < abs(node.core.offset[0]) <= .0002 + node.config.max_speed_m_s * .02

    # When feedback reaches the corrected target, quiet holding must not chase
    # the still-decaying velocity or keep scheduling microscopic IK updates.
    snap["left"][:3, 3] = node.reference[:3, 3] + node.core.offset[:3]
    snap["wrench"][:] = 0.
    now[0] += .02
    snap["force_stamp"] += 20_000_000
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    node.tick()
    assert node.core.state == "holding"
    node._plan.assert_called_once()
    node.transport.cancel.assert_not_called()
    assert node.last_output["entered_holding"]
    assert node.last_output["release_stop"] is False


@pytest.mark.parametrize("axis", range(3))
@pytest.mark.parametrize("sign", [-1., 1.])
def test_loaded_holding_keeps_short_goal_and_resumes_each_signed_translation(preview, axis, sign):
    node, now, snap, _, _, _ = preview
    node.config = replace(node.config, enforce_timing_limits=False, force_response_sign=1.,
                          max_speed_m_s=.002, max_correction_m=.01, max_displacement_m=.02,
                          max_command_lead_m=.001)
    node.core = CartesianForceSafetyController(node.config)
    start(node)
    node.motion = True
    node.p.update(ik_position_tolerance_m=.0002, ik_orientation_tolerance_rad=.001)
    node.transport = SimpleNamespace(draining=False, pending=None, sent=1, submit=Mock())
    # Reproduce the cancellation trap: cancelling this otherwise valid short
    # segment would leave the fake controller indefinitely in CANCELING.
    def cancel():
        node.transport.draining = True
    node.transport.cancel = Mock(side_effect=cancel)
    node._plan = Mock()
    node.core.offset[axis] = sign * .001
    node.core.velocity[axis] = sign * .002
    node.core.state = "following"
    snap["left"][:3, 3] = node.core.offset[:3]
    snap["wrench"][axis] = sign * 5.
    for step in range(8):
        now[0] += .02
        snap["force_stamp"] += 20_000_000
        snap["joint_stamps"] = (snap["force_stamp"],) * 20
        node.tick()
        if step == 0:
            assert node.core.state == "holding" and node.last_output["entered_holding"]
        assert node.state == "running" and not node.transport.draining
    node.transport.cancel.assert_not_called()
    assert node._plan.call_count > 0
    assert node.core.offset[axis] * sign > .0012
    np.testing.assert_array_equal(np.delete(node.core.offset[:3], axis), np.zeros(2))


@pytest.mark.parametrize("failure", [None, "position", "orientation", "workspace", "sensor_load", "tcp_load"])
def test_cancellation_drain_freezes_motion_but_keeps_cartesian_and_load_guards(preview, failure):
    node, now, snap, publishers, _, _ = preview
    node.config = replace(node.config, enforce_timing_limits=False, max_command_lead_m=.001,
                          max_displacement_m=.02, max_command_angle_rad=.006,
                          max_orientation_displacement_rad=.01,
                          force_limits_n=(50.,)*3, torque_limits_nm=(1.,)*3)
    node.core = CartesianForceSafetyController(node.config)
    start(node)
    node.motion = True
    node.core.offset[0], node.core.velocity[0] = .0003, .0001
    snap["left"][0, 3] = .0003
    node.transport = SimpleNamespace(draining=True, pending=None, sent=1, quiescent=False,
                                     handles={"old_goal": object()}, cancelled_at=99.,
                                     cancel=Mock(), submit=Mock())
    node._plan = Mock()
    offset, velocity = node.core.offset.copy(), node.core.velocity.copy()
    if failure == "position":
        snap["left"][0, 3] = .002
    elif failure == "orientation":
        snap["left"][:3, :3] = rotvec_to_matrix([.008, 0., 0.])
    elif failure == "workspace":
        snap["left"][0, 3] = .04  # The recorded run escaped the old 20 mm guard.
    elif failure == "sensor_load":
        snap["wrench"][0] = 50.
    elif failure == "tcp_load":
        snap["wrench"][0] = 20.
        snap["wrench_tcp"][2, 3] = .1
    now[0] += .02
    snap["force_stamp"] += 20_000_000
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    node.tick()
    node._plan.assert_not_called()
    node.transport.submit.assert_not_called()
    publishers["~/target_tcp"].publish.assert_not_called()
    if failure is None:
        assert node.state == "running" and node.waiting_for_ik
        np.testing.assert_array_equal(node.core.offset, offset)
        np.testing.assert_array_equal(node.core.velocity, velocity)
        assert node.tracking_snapshot["force_stamp_ns"] == snap["force_stamp"]
        node.publish_status()
        status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
        assert status["action_execution"]["cancellation_draining"] is True
        assert status["action_execution"]["active_goal_count"] == 1
        assert status["action_execution"]["cancellation_age_sec"] == pytest.approx(1.02)
    else:
        assert node.state == "fault"
        node.transport.cancel.assert_called_once()


@pytest.mark.parametrize("axis,value", [(0, -50.06087638508126), (1, -50.30362445974048)])
def test_rejected_hard_load_preserves_exact_input_axis_limit_and_timestamp(preview, axis, value):
    node, now, _, publishers, _, _ = preview
    node.config = replace(node.config, force_limits_n=(50.,)*3, torque_limits_nm=(50.,)*3)
    node.core = CartesianForceSafetyController(node.config)
    start(node)
    msg = WrenchStamped()
    msg.header.frame_id = "sensor_frame"
    msg.header.stamp = Time(seconds=now[0]).to_msg()
    setattr(msg.wrench.force, "xyz"[axis], value)
    node.on_force(msg)
    assert node.state == "fault" and node.force is None
    assert f'F{"xyz"[axis]}={value:.6g} N' in node.reason
    assert "absolute limit 50 N" in node.reason
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    assert status["wrench_input"]["last_value_N_Nm"][axis] == value
    assert status["wrench_input"]["last_message_stamp_ns"] == 100_000_000_000
    assert status["fault_wrench_input"]["value_N_Nm"][axis] == value
    setattr(msg.wrench.force, "xyz"[axis], 0.)
    msg.header.stamp = Time(seconds=100.02).to_msg()
    node.on_force(msg)
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    assert status["wrench_input"]["last_value_N_Nm"][axis] == 0.
    assert status["fault_wrench_input"]["value_N_Nm"][axis] == value
    assert status["fault_wrench_input"]["stamp_ns"] == 100_000_000_000
    assert node.reset(None, SimpleNamespace()).success
    assert node.fault_wrench_input is None


def test_press_below_soft_threshold_still_faults_when_actual_tcp_exceeds_lead_limit(preview):
    node, now, snap, publishers, _, _ = preview
    node.config = replace(node.config, max_command_lead_m=.001)
    node.core = CartesianForceSafetyController(node.config)
    start(node)
    node.motion = True
    node.transport = SimpleNamespace(draining=False, pending=None, sent=0,
                                     cancel=Mock(), submit=Mock())
    snap["left"][:3, 3] = [-.0001189321861, .0005471617993, -.0008980011004]
    snap["wrench"][:] = [-.106846, .80636, -1.40996, -.02224, -.110604, -.08396]
    now[0] += .02
    node.tick()
    assert node.state == "fault" and "position_error=1.05827 mm" in node.reason
    node.transport.cancel.assert_called_once()
    node.transport.submit.assert_not_called()
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    np.testing.assert_array_equal(status["tracking_snapshot"]["correction_m_rad"], np.zeros(6))


@pytest.mark.parametrize("busy_stage", ["ik", "action_acceptance"])
def test_busy_motion_pipeline_pauses_integration_then_resumes_one_nominal_step(
        preview, busy_stage):
    node, now, snap, _, _, _ = preview
    untimed(node)
    start(node)
    node.motion = True
    snap["wrench"][0] = 4.
    for _ in range(40):
        node.control_step(snap, .02)
    correction, velocity = node.core.offset.copy(), node.core.velocity.copy()
    busy = [True]
    node.worker = SimpleNamespace(is_alive=lambda: busy[0] and busy_stage == "ik")
    node.transport = SimpleNamespace(
        draining=False, pending=object() if busy_stage == "action_acceptance" else None,
        cancel=Mock(), submit=Mock())
    # Each timer receives new force AND all joint stamps; input freshness alone
    # must not keep advancing targets while the consumer is still busy.
    for _ in range(30):
        now[0] += .02
        snap["force_stamp"] += 20_000_000
        snap["joint_stamps"] = (snap["force_stamp"],) * 20
        node.tick()
        assert node.state == "running" and node.waiting_for_ik
        np.testing.assert_array_equal(node.core.offset, correction)
        np.testing.assert_array_equal(node.core.velocity, velocity)
    node.transport.submit.assert_not_called()
    busy[0], node.transport.pending = False, None
    node._plan = Mock()
    now[0] += 30.  # Resuming must not integrate the backlog as a huge time step.
    snap["force_stamp"] += 20_000_000
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    node.tick()
    assert node.state == "running" and not node.waiting_for_ik
    assert node.core.offset[0] < correction[0]
    assert np.max(np.abs(node.core.offset - correction)) <= node.config.max_speed_m_s * .02 + 1e-15
    node._plan.assert_called_once()


def test_separation_fault_while_ik_busy_records_trigger_before_clearing_correction(preview):
    node, now, snap, publishers, _, _ = preview
    node.config = replace(node.config, max_command_lead_m=.001)
    node.core = CartesianForceSafetyController(node.config)
    start(node)
    node.motion = True
    snap["wrench"][0] = 4.
    node.control_step(snap, .02)
    correction = node.core.offset.copy()
    node.worker = SimpleNamespace(is_alive=lambda: True)
    node.transport = SimpleNamespace(draining=False, pending=None, sent=0,
                                     cancel=Mock(), submit=Mock())
    snap["left"][0, 3] = .0015
    now[0] += .02
    node.tick()
    assert node.state == "fault" and "limit 1 mm" in node.reason
    node.transport.cancel.assert_called_once()
    node.transport.submit.assert_not_called()
    publishers["~/target_tcp"].publish.assert_not_called()
    np.testing.assert_array_equal(node.core.offset, np.zeros(6))
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    tracking = status["tracking_snapshot"]
    assert tracking["position_error_m"] > .001 and tracking["position_limit_m"] == .001
    assert tracking["actual_position_base_m"] == [.0015, 0., 0.]
    assert tracking["waiting_for_ik"] is True and status["waiting_for_ik"] is False
    assert status["command_position_error_m"] == tracking["position_error_m"]
    np.testing.assert_array_equal(tracking["correction_m_rad"], correction)
    # A later reset clears the old trigger only after the worker/stop fence clears.
    node.worker, node.motion, node.stop_confirmed = None, False, True
    assert node.reset(None, SimpleNamespace()).success
    assert node.tracking_snapshot is None


def test_busy_ik_does_not_defer_transferred_tcp_hard_stop(preview):
    node, now, snap, _, _, _ = preview
    node.config = replace(node.config, force_limits_n=(10.,) * 3, torque_limits_nm=(1.,) * 3)
    node.core = CartesianForceSafetyController(node.config)
    start(node)
    node.motion = True
    node.worker = SimpleNamespace(is_alive=lambda: True)
    node.transport = SimpleNamespace(draining=False, pending=None, cancel=Mock(), submit=Mock())
    snap["wrench"][0] = 4.
    snap["wrench_tcp"][2, 3] = .3
    now[0] += .02
    node.tick()
    assert node.state == "fault" and "hard limit" in node.reason
    node.transport.cancel.assert_called_once()
    node.transport.submit.assert_not_called()


def test_untimed_snapshot_keeps_age_and_skew_diagnostics_without_rejecting(preview):
    node, _, _, _, _, _ = preview
    untimed(node)
    node.motion = True
    node.force = (30_000_000_000, 0., np.zeros(6))
    node.joints = {name: (0., (40 + i) * 1_000_000_000, 0.)
                   for i, name in enumerate(base.JOINTS)}

    def lookup(parent, frame, point):
        tf = TransformStamped()
        tf.header.stamp = Time(nanoseconds=point.nanoseconds or 90_000_000_000).to_msg()
        tf.transform.rotation.w = 1.
        return tf

    node.tf_buffer.lookup_transform.side_effect = lookup
    snapshot = module.CartesianForceSafety.snapshot(node)
    assert snapshot["force_stamp"] == 30_000_000_000
    assert node.sample_timing["age_sec"]["force"] == 70.
    assert node.sample_timing["policy"] == "disabled"
    assert node.sample_timing["limits_enforced"] is False
    assert node.sample_timing["motion_timing_ok"] is False
    with pytest.raises(ValueError):
        node.validate_stamp(0)


def test_untimed_waits_for_new_force_and_all_joint_samples_instead_of_replaying(preview):
    node, now, snap, publishers, _, _ = preview
    untimed(node)
    start(node)
    snap["wrench"][0] = 4.
    now[0] += 30.
    node.tick()
    assert node.state == "running" and node.waiting_for_new_samples
    publishers["~/target_tcp"].publish.assert_not_called()
    snap["force_stamp"] += 20_000_000
    node.tick()
    assert node.waiting_for_new_samples  # New force alone is insufficient.
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    node.tick()
    assert not node.waiting_for_new_samples and node.core.offset[0] < 0.
    assert abs(node.core.offset[0]) <= node.config.max_speed_m_s / node.p["rate_hz"]
    correction = node.core.offset.copy()
    now[0] += 60.
    node.tick()
    np.testing.assert_array_equal(node.core.offset, correction)
    assert node.waiting_for_new_samples and publishers["~/target_tcp"].publish.call_count == 1
    node.worker = SimpleNamespace(is_alive=lambda: True)
    node.transport = SimpleNamespace(check_deadlines=Mock())
    node.watchdog()
    node.transport.check_deadlines.assert_not_called()
    assert node.state == "running"


@pytest.mark.parametrize("new_samples", [False, True])
def test_untimed_slow_ik_requires_advancing_input_before_submitting(preview, new_samples):
    node, now, snap, _, _, _ = preview
    untimed(node)
    start(node)
    initial = node.snapshot()
    node.motion = True
    node.transport = SimpleNamespace(pending=None, cancel=Mock(), submit=Mock())

    def plan(*args):
        now[0] += 30.
        if new_samples:
            snap["force_stamp"] += 20_000_000
            snap["joint_stamps"] = (snap["force_stamp"],) * 20
        return np.zeros(7)

    node.planner = SimpleNamespace(plan=plan)
    node._plan(initial, np.eye(4), node.generation)
    node.worker.join(timeout=2.)
    assert not node.worker.is_alive() and node.state == "running"
    assert node.ik_execution["discarded_tf_unavailable"] == 0
    assert node.ik_execution["discarded_no_new_samples"] == int(not new_samples)
    assert node.ik_execution["submitted"] == int(new_samples)
    assert node.last_ik_duration_sec == pytest.approx(30.)
    assert node.transport.submit.call_count == int(new_samples)


def test_untimed_stop_confirmation_requires_new_feedback(preview):
    node, now, _, _, _, _ = preview
    untimed(node)
    start(node)
    node.motion = True
    node.transport = SimpleNamespace(quiescent=True, cancel=Mock())
    node.joints = {name: (0., 1_000_000_000, 0.) for name in base.JOINTS}
    node.stop(None, SimpleNamespace())
    node.watchdog()
    now[0] += 10.
    node.watchdog()
    assert not node.stop_confirmed  # Repeated cached positions cannot confirm stop.
    node.joints = {name: (0., 2_000_000_000, 0.) for name in base.JOINTS}
    node.watchdog()
    assert node.stop_confirmed and node.state == "observing"


def test_untimed_still_blocks_other_trajectory_publishers_and_names_them(preview):
    node, _, _, _, _, _ = preview
    untimed(node)
    node.motion = True
    node.transport = SimpleNamespace(quiescent=True, client=Mock())
    node.count_publishers = Mock(return_value=1)
    node.get_publishers_info_by_topic = Mock(return_value=[SimpleNamespace(
        node_namespace="/", node_name="ik_servo_node_coll")])
    response = node.start(None, SimpleNamespace())
    assert not response.success and node.state == "observing"
    assert "/ik_servo_node_coll" in response.message
    assert "/left_arm_controller/joint_trajectory" in response.message
    assert node.core.state == "idle"


def test_untimed_still_blocks_external_action_goals_and_reports_uuid(preview):
    node, _, _, _, _, _ = preview
    untimed(node)
    node.motion = True
    node.transport = SimpleNamespace(quiescent=True, client=Mock(), owned_ids=set())
    item = SimpleNamespace(status=base.GoalStatus.STATUS_EXECUTING,
                           goal_info=SimpleNamespace(goal_id=SimpleNamespace(uuid=[7] * 16)))
    node.on_action_status(SimpleNamespace(status_list=[item]))
    response = node.start(None, SimpleNamespace())
    assert not response.success and bytes([7] * 16).hex() in response.message
    assert "external action goals" in response.message


def test_untimed_target_does_not_expire_but_invalid_values_still_stop(preview):
    node, now, _, _, _, _ = preview
    untimed(node)
    msg = PoseStamped()
    msg.header.frame_id = "base_link"
    msg.header.stamp = Time(seconds=1.).to_msg()
    msg.pose.orientation.w = 1.
    node.on_target(msg)
    now[0] += 100.
    np.testing.assert_array_equal(node.target_snapshot(), np.eye(4))
    start(node)
    msg.header.stamp = Time(seconds=2.).to_msg()
    msg.pose.position.x = float("nan")
    node.on_target(msg)
    assert node.state == "fault"


def initialize_ik(node, monkeypatch, plan=None):
    """Warm a substitute planner without action clients or numerical solvers."""
    start(node)
    initial, snapshot = node.snapshot(), node.snapshot.side_effect
    node.motion = True
    node.state = "arming"
    node.transport = SimpleNamespace(
        draining=False, quiescent=True, pending=None, sent=0,
        cancel=Mock(), submit=Mock(), check_deadlines=Mock(),
    )
    planner = SimpleNamespace(
        locked_body_neck=initial["q"][14:].copy(),
        verify_model_feedback=Mock(),
        checker=SimpleNamespace(_perform_collision_check=Mock(return_value=False)),
        plan=Mock(side_effect=plan, return_value=np.zeros(7)),
    )
    monkeypatch.setattr(node, "create_planner", Mock(return_value=planner))
    node.snapshot.side_effect = TransformException("force timestamp is 4.3 s ahead of TF")
    node.snapshot.reset_mock()
    node._initialize(initial, node.generation)
    return planner, initial, snapshot


@pytest.mark.parametrize("timed", [False, True])
def test_ik_warmup_waits_for_tf_and_new_complete_input_before_running(preview, monkeypatch, timed):
    node, now, snap, publishers, _, _ = preview
    if not timed:
        untimed(node)
    planner, _, snapshot = initialize_ik(node, monkeypatch)
    node.worker.join(timeout=2.)
    assert not node.worker.is_alive()
    node.snapshot.assert_not_called()  # The worker no longer performs the racing TF lookup.
    assert node.state == "arming" and node.planner is planner
    for _ in range(3):
        node.tick()
    assert node.state == "arming" and node.waiting_for_new_samples
    assert "4.3 s" in node.last_observation_error
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    assert status["ik_initialization"] == "waiting_for_feedback"

    node.snapshot.side_effect = snapshot
    node.tick()  # First valid observation after warmup establishes a batch token.
    node.tick()  # Repeated cached input cannot finish initialization.
    snap["force_stamp"] += 20_000_000
    node.tick()  # A force update without all joints is insufficient.
    assert node.state == "arming"
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    now[0] += .02
    node.tick()
    assert node.state == "running" and node.initialization_pending is None
    assert not node.waiting_for_new_samples
    if not timed:
        assert node.last_integrated_samples == node.sample_tokens(snap)
        node.tick()
        assert node.waiting_for_new_samples
    node.transport.submit.assert_not_called()
    node.transport.cancel.assert_not_called()
    publishers["~/target_tcp"].publish.assert_not_called()


@pytest.mark.parametrize("failure", ["left_moved", "right_moved", "load_present"])
def test_ik_feedback_resynchronization_keeps_movement_and_unloaded_start_checks(
        preview, monkeypatch, failure):
    node, _, snap, _, _, _ = preview
    _, _, snapshot = initialize_ik(node, monkeypatch)
    node.worker.join(timeout=2.)
    node.snapshot.side_effect = snapshot
    node.tick()
    snap["force_stamp"] += 20_000_000
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    if failure == "left_moved":
        snap["q"][0] = .002
    elif failure == "right_moved":
        snap["q"][7] = .02
    else:
        snap["wrench"][0] = 4.
    node.tick()
    assert node.state == "fault" and node.initialization_pending is None
    node.transport.cancel.assert_called_once()
    node.transport.submit.assert_not_called()


@pytest.mark.parametrize("joint_index, change", [
    (0, .00028762139772853246),  # Observed feedback span, still above the unchanged limit.
    (7, -.00028762139772853246),
    (14, .0002),
    (19, -.0002),
])
def test_initialization_movement_identifies_joint_and_preserves_evidence_until_reset(
        preview, monkeypatch, joint_index, change):
    node, now, snap, publishers, _, _ = preview
    untimed(node)
    _, initial, snapshot = initialize_ik(node, monkeypatch)
    node.worker.join(timeout=2.)
    node.snapshot.side_effect = snapshot
    now[0] += 45.
    snap["force_stamp"] += 45_000_000_000
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    snap["q"][joint_index] = change
    node.tick()

    assert node.state == "fault" and node.initialization_pending is None
    name = base.JOINTS[joint_index]
    assert name in node.reason and "limit=0.0001 rad" in node.reason
    assert "|dq|=" in node.reason
    node.transport.submit.assert_not_called()
    node.transport.cancel.assert_called_once()
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    evidence = status["ik_initialization_motion"]
    assert evidence["joint"] == name and evidence["exceeded_joints"] == [name]
    assert evidence["delta_rad"] == pytest.approx(change)
    assert evidence["abs_delta_rad"] == pytest.approx(abs(change))
    assert evidence["tolerance_rad"] == .0001
    assert evidence["initial_position_rad"] == initial["q"][joint_index]
    assert evidence["current_position_rad"] == snap["q"][joint_index]
    assert evidence["initial_joint_stamp_ns"] == initial["joint_stamps"][joint_index]
    assert evidence["current_joint_stamp_ns"] == snap["joint_stamps"][joint_index]
    assert evidence["elapsed_sec"] == pytest.approx(45.)

    # Later feedback must not erase the triggering pair or clear a latched fault.
    snap["q"][:] = 0.
    node.tick()
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    assert status["state"] == "fault" and status["ik_initialization_motion"] == evidence

    # Reset remains dependent on confirmed stopping and clears the old evidence.
    assert not node.reset(None, SimpleNamespace()).success
    node.joints = {joint: (0., snap["force_stamp"], now[0]) for joint in base.JOINTS}
    node.watchdog()
    now[0] += .21
    node.joints = {joint: (0., snap["force_stamp"] + 210_000_000, now[0])
                   for joint in base.JOINTS}
    node.watchdog()
    assert node.stop_confirmed
    assert node.reset(None, SimpleNamespace()).success
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    assert status["state"] == "observing" and status["ik_initialization_motion"] is None


def test_unloading_after_arming_fault_requires_reset_and_reuses_warmed_planner(preview, monkeypatch):
    node, now, snap, _, _, _ = preview
    untimed(node)
    planner, _, snapshot = initialize_ik(node, monkeypatch)
    node.worker.join(timeout=2.)
    node.snapshot.side_effect = snapshot
    node.tick()
    snap["force_stamp"] += 20_000_000
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    snap["wrench"][0] = .31
    node.tick()
    assert node.state == "fault" and "IK initialization readiness" in node.reason
    fault_reason = node.reason
    assert "|F|=0.31 N (limit 0.3 N)" in fault_reason

    snap["wrench"][:] = 0.
    node.tick()
    assert node.state == "fault" and node.reason == fault_reason
    assert node.planner is planner
    node.transport.submit.assert_not_called()

    # Confirm stopping using distinct stationary feedback, then explicitly reset.
    node.joints = {name: (0., 100_000_000_000, now[0]) for name in base.JOINTS}
    node.watchdog()
    now[0] += .21
    node.joints = {name: (0., 100_210_000_000, now[0]) for name in base.JOINTS}
    node.watchdog()
    assert node.stop_confirmed
    response = node.reset(None, SimpleNamespace())
    assert response.success and node.state == "observing" and node.planner is planner

    node.transport.client = SimpleNamespace(server_is_ready=lambda: True)
    start(node)
    node.worker.join(timeout=2.)
    assert not node.worker.is_alive()
    node.create_planner.assert_called_once()  # The retry keeps the expensive model/solver.
    assert planner.plan.call_count == 2  # Stationary revalidation still runs.
    node.tick()
    snap["force_stamp"] += 20_000_000
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    node.tick()
    assert node.state == "running" and node.planner is planner
    node.transport.submit.assert_not_called()


def test_ik_warmup_solver_error_still_latches_fault(preview, monkeypatch):
    node, _, _, _, _, _ = preview
    initialize_ik(node, monkeypatch, plan=ValueError("self-collision in warmup"))
    node.worker.join(timeout=2.)
    assert node.state == "fault" and "self-collision in warmup" in node.reason
    assert node.initialization_pending is None
    node.transport.cancel.assert_called_once()
    node.transport.submit.assert_not_called()


def test_stop_fences_off_ik_warmup_and_clears_pending_completion(preview, monkeypatch):
    node, _, _, _, _, _ = preview
    entered, proceed = threading.Event(), threading.Event()

    def warmup(*args):
        entered.set()
        assert proceed.wait(2.)
        return np.zeros(7)

    initialize_ik(node, monkeypatch, plan=warmup)
    try:
        assert entered.wait(2.)
        node.stop(None, SimpleNamespace())
    finally:
        proceed.set()
        node.worker.join(timeout=2.)
    assert not node.worker.is_alive() and node.state == "stopping"
    assert node.initialization_pending is None and node.planner is None
    node.transport.submit.assert_not_called()


def test_timed_tf_wait_retains_observation_watchdog(preview, monkeypatch):
    node, now, _, _, _, _ = preview
    initialize_ik(node, monkeypatch)
    node.worker.join(timeout=2.)
    node.tick()
    now[0] += .16
    node.force = (100_160_000_000, now[0], np.zeros(6))
    node.joints = {name: (0., 100_160_000_000, now[0]) for name in base.JOINTS}
    node.watchdog()
    assert node.state == "fault" and "observation watchdog timeout" in node.reason
    assert node.initialization_pending is None
    node.transport.submit.assert_not_called()


def test_plan_discards_result_when_final_tf_is_unavailable_then_can_replan(preview):
    node, _, snap, _, _, _ = preview
    untimed(node)
    start(node)
    initial, snapshot = node.snapshot(), node.snapshot.side_effect
    node.motion = True
    node.transport = SimpleNamespace(pending=None, cancel=Mock(), submit=Mock())
    node.planner = SimpleNamespace(plan=Mock(return_value=np.zeros(7)))
    node.snapshot.side_effect = TransformException("TF has not reached the force timestamp")
    node._plan(initial, np.eye(4), node.generation)
    node.worker.join(timeout=2.)
    assert not node.worker.is_alive() and node.state == "running"
    assert node.ik_execution["discarded_tf_unavailable"] == 1
    assert node.ik_execution["last_outcome"] == "discarded_tf_unavailable"
    node.transport.submit.assert_not_called()
    node.transport.cancel.assert_not_called()
    node.snapshot.side_effect = snapshot
    snap["force_stamp"] += 20_000_000
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    node._plan(initial, np.eye(4), node.generation)
    node.worker.join(timeout=2.)
    assert node.state == "running" and node.transport.submit.call_count == 1
    assert node.ik_execution["submitted"] == 1


@pytest.mark.parametrize("joint_motion", [
    -.004314320965927987, .002588592579556792, .004314320965927987,
])
def test_moving_feedback_discards_old_plan_replans_and_retains_cartesian_guard(preview, joint_motion):
    node, now, snap, _, _, _ = preview
    untimed(node)
    start(node)
    initial = node.snapshot()
    node.motion = True
    node.transport = SimpleNamespace(pending=None, draining=False, cancel=Mock(), submit=Mock())
    node.core.offset[0], node.core.velocity[0] = .0002, .0001
    offset, velocity = node.core.offset.copy(), node.core.velocity.copy()

    def outdated_plan(*_):
        now[0] += .174
        snap["q"][3] += joint_motion
        snap["force_stamp"] += 180_000_000
        snap["joint_stamps"] = (snap["force_stamp"],) * 20
        return np.ones(7) * .001

    node.planner = SimpleNamespace(plan=outdated_plan)
    node._plan(initial, np.eye(4), node.generation)
    node.worker.join(timeout=2.)
    assert not node.worker.is_alive() and node.state == "running"
    node.transport.submit.assert_not_called()
    node.transport.cancel.assert_not_called()
    np.testing.assert_array_equal(node.core.offset, offset)
    np.testing.assert_array_equal(node.core.velocity, velocity)
    assert node.ik_execution["discarded_feedback_moved"] == 1
    assert node.ik_execution["last_outcome"] == "discarded_feedback_moved"
    diagnostic = node.ik_execution["last_feedback_motion"]
    assert diagnostic["joint"] == "Left_Arm_Joint4"
    assert diagnostic["delta_rad"] == pytest.approx(joint_motion)
    assert diagnostic["limit_rad"] == pytest.approx(.0025)
    assert diagnostic["current_joint_stamp_ns"] > diagnostic["planning_joint_stamp_ns"]

    fresh = node.snapshot()
    fresh_goal = fresh["q"][:7].copy()
    fresh_goal[3] += .0002

    def fresh_plan(snapshot, *_):
        np.testing.assert_array_equal(snapshot["q"], fresh["q"])
        snap["force_stamp"] += 20_000_000
        snap["joint_stamps"] = (snap["force_stamp"],) * 20
        return fresh_goal.copy()

    node.planner.plan = fresh_plan
    node._plan(fresh, np.eye(4), node.generation)
    node.worker.join(timeout=2.)
    assert not node.worker.is_alive() and node.state == "running"
    node.transport.submit.assert_called_once()
    np.testing.assert_array_equal(node.transport.submit.call_args.args[0], fresh_goal)
    assert node.ik_execution["submitted"] == 1

    # Discarding a stale segment must not allow an actual Cartesian separation
    # to pass; the next control observation still cancels and latches the fault.
    snap["left"][2, 3] = node.config.max_command_lead_m * 1.5
    snap["force_stamp"] += 20_000_000
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    now[0] += .02
    node.tick()
    assert node.state == "fault" and "Cartesian command/feedback separation" in node.reason
    assert node.transport.submit.call_count == 1
    node.transport.cancel.assert_called_once()


def test_ik_duration_and_diagnostics_survive_subsequent_control_output(preview):
    node, now, snap, publishers, _, _ = preview
    untimed(node)
    start(node)
    initial = node.snapshot()
    node.motion = True
    node.transport = SimpleNamespace(pending=None, draining=False, sent=0, cancel=Mock(), submit=Mock())

    def plan(*_):
        now[0] += .04
        snap["force_stamp"] += 40_000_000
        snap["joint_stamps"] = (snap["force_stamp"],) * 20
        return np.zeros(7)

    node.planner = SimpleNamespace(plan=plan, last_diagnostics={"outcome": "validated"})
    node._plan(initial, np.eye(4), node.generation)
    node.worker.join(timeout=2.)
    node.transport.submit.assert_called_once()
    now[0] += .02
    snap["force_stamp"] += 20_000_000
    snap["joint_stamps"] = (snap["force_stamp"],) * 20
    node.tick()
    assert "last_ik_duration_sec" not in node.last_output
    node.publish_status()
    status = json.loads(publishers["~/status"].publish.call_args.args[0].data)
    assert status["last_ik_duration_sec"] == pytest.approx(.04)
    assert status["ik_diagnostics"]["outcome"] == "validated"


def test_final_joint_step_is_rechecked_after_feedback_moves_during_planning(preview):
    node, now, snap, *_ = preview
    untimed(node)
    start(node)
    initial = node.snapshot()
    node.motion = True
    node.p['max_joint_step_rad'] = .12
    node.p['trajectory_horizon_sec'] = .3
    node.p['max_joint_speed_rad_s'] = 1.
    node.transport = SimpleNamespace(pending=None, draining=False, cancel=Mock(), submit=Mock())

    def plan(*_):
        # Small opposite motion passes the 0.03 rad feedback-motion guard, but
        # the formerly valid 0.115 rad goal is now 0.135 rad from actual feedback.
        snap['q'][3] = -.02
        snap['force_stamp'] += 20_000_000
        snap['joint_stamps'] = (snap['force_stamp'],) * 20
        goal = np.zeros(7)
        goal[3] = .115
        return goal

    node.planner = SimpleNamespace(plan=plan)
    node._plan(initial, np.eye(4), node.generation)
    node.worker.join(timeout=2.)
    assert not node.worker.is_alive() and node.state == 'running'
    node.transport.submit.assert_not_called()
    assert node.ik_execution['last_outcome'] == 'discarded_feedback_moved'
    assert node.ik_execution['last_feedback_motion']['goal_step_rad'] == pytest.approx(.135)
