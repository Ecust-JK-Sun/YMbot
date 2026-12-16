"""Offline tests: no ROS nodes, DDS participants or hardware commands are created."""

import json
from pathlib import Path
from types import SimpleNamespace
import sys
import threading
from unittest.mock import Mock

import numpy as np
import pytest
from rclpy.clock import ClockType
from rclpy.time import Time
from sensor_msgs.msg import JointState

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from basic_control import two_dual_arm_grasp_chajie as grasp  # noqa: E402


@pytest.fixture
def node(monkeypatch):
    # Skip Node.__init__: tests must never connect to a running robot.
    node = object.__new__(grasp.AnydexDualArmGraspOnce)
    node.data_lock = threading.Lock()
    node.get_logger = Mock(return_value=Mock())
    node.stop_event = threading.Event()
    node.stage = "ready"
    node.is_executing = False
    node.motion_active = False
    node.segment_duration = 30.0
    node.final_via_time_ratio = 0.5
    node.start_delay = 0.5
    node.point_num = 50
    node.joint_state_timeout = 1.0
    node.joint_tolerance = 0.03
    node.position_tolerance = 0.01
    node.orientation_tolerance = 0.05
    node.arrival_timeout = 0.2
    node.gripper_timeout = 8.0
    node.gripper_min_wait = 0.3
    node.gripper_tolerance = 0.02
    node.ignore_left_drop_alarm = False
    node.left_close_value = node.right_close_value = 1.0
    node.hand_grasp_topic = "/hand_grasp"
    node.hand_status_topic = "/hand_grasp_status"
    node.hand_status = None
    node.full_joint_value = np.zeros(20)
    node.joint_received_at = np.full(20, -np.inf)
    node.traj_pubs = [Mock(), Mock()]
    node.gripper_pub = Mock()
    for pub in node.traj_pubs + [node.gripper_pub]:
        pub.get_subscription_count.return_value = 1
    node.targets = {
        name: [node.pose_to_matrix(*pose) for pose in arms.values()]
        for name, arms in grasp.TARGETS.items()
    }
    node.get_clock = Mock(return_value=SimpleNamespace(
        now=lambda: Time(seconds=100, clock_type=ClockType.ROS_TIME),
    ))
    monkeypatch.setattr(grasp.rclpy, "ok", lambda: True)
    return node


def fake_time(node, monkeypatch, on_wait=lambda _: None):
    now = [0.0]

    def wait(seconds):
        now[0] += seconds
        on_wait(now[0])

    monkeypatch.setattr(grasp, "time", SimpleNamespace(monotonic=lambda: now[0]))
    node.stop_event = SimpleNamespace(is_set=lambda: False, wait=wait)
    return now


def test_key_order_and_repeated_keys(node, monkeypatch):
    monkeypatch.setattr(grasp.threading, "Thread", Mock())
    node.execute_motion = Mock()
    node.execute_grippers = Mock()
    for key, (required, completed, target) in grasp.STEPS.items():
        assert node.stage == required
        for wrong_key in set(grasp.STEPS) - {key}:
            node.handle_key(wrong_key)
            assert not node.is_executing
        node.handle_key(key)
        assert node.is_executing
        worker = node.worker
        node.handle_key(key)
        assert node.worker is worker
        node.execute_step(completed, target)
        assert node.stage == completed
        assert not node.is_executing
    assert [c.args[0] for c in node.execute_motion.call_args_list] == [
        "initial", "grasp", "final",
    ]
    assert [c.kwargs["close"] for c in node.execute_grippers.call_args_list] == [True, False]
    node.handle_key("q")
    assert node.stage == "done"


def test_joint_feedback_requires_every_joint_and_freshness(node, monkeypatch):
    now = fake_time(node, monkeypatch)
    message = JointState()
    message.name = grasp.JOINT_NAMES_LIST[:14]
    message.position = [0.1] * 14
    node.joint_state_cb(message)
    with pytest.raises(RuntimeError, match="缺失或过期"):
        node.snapshot_joints()
    message.name = grasp.JOINT_NAMES_LIST[14:]
    message.position = [0.2] * 6
    node.joint_state_cb(message)
    np.testing.assert_allclose(node.snapshot_joints(), [0.1] * 14 + [0.2] * 6)
    now[0] = 2.0
    with pytest.raises(RuntimeError, match="缺失或过期"):
        node.snapshot_joints()


def test_tf_clock_types_and_stale_tf(node):
    node.ik_frame = "base_link"
    node.ee_frames = ("left_gripper_link", "right_gripper_link")
    node.lookup_frame_matrix = Mock(return_value=np.eye(4))
    node.tf_buffer = Mock()
    node.tf_buffer.get_latest_common_time.return_value = Time(seconds=100)
    assert len(node.current_targets()) == 2
    node.tf_buffer.get_latest_common_time.return_value = Time(seconds=98)
    with pytest.raises(RuntimeError, match="TF 过期"):
        node.current_targets()


def test_plan_keeps_both_arms_and_has_identical_30s_timing(node):
    node.ensure_planners = Mock()
    node.arm_ik = Mock()
    start = np.arange(20, dtype=float) * 0.01
    goal = start[:14] + 0.2
    node.arm_ik.solve_ik.return_value = (goal, None)
    node.verify_ik = Mock()
    node.check_traj14_collision = Mock()
    messages, actual_goal = node.plan_segment(start, node.targets["initial"], "initial")
    np.testing.assert_allclose(actual_goal, goal)
    checked = node.check_traj14_collision.call_args.args
    np.testing.assert_allclose(checked[0][0], start[:14])
    np.testing.assert_allclose(checked[0][-1], goal)
    np.testing.assert_allclose(checked[1], start[14:])
    assert messages[0].joint_names == grasp.LEFT_JOINT_NAMES
    assert messages[1].joint_names == grasp.RIGHT_JOINT_NAMES
    for left, right in zip(messages[0].points, messages[1].points):
        assert left.time_from_start == right.time_from_start
    for i, msg in enumerate(messages):
        np.testing.assert_allclose(msg.points[-1].positions, goal[i * 7:(i + 1) * 7])
        assert msg.points[0].time_from_start.sec == 0
        assert msg.points[-1].time_from_start.sec == 30
        assert msg.points[-1].time_from_start.nanosec == 0


def test_collision_checks_full_robot_and_stops_before_publish(node):
    checked = []
    checker = Mock()
    node.collision_checker = checker
    checker._perform_collision_check.side_effect = lambda q: checked.append(q.copy()) or False
    node.check_traj14_collision(np.zeros((3, 14)), np.ones(6), "test")
    assert len(checked) == 3
    np.testing.assert_allclose(checked[-1], [0.0] * 14 + [1.0] * 6)
    checker._perform_collision_check.return_value = True
    checker._perform_collision_check.side_effect = None
    checker.robot.collision_model.collisionPairs = []
    with pytest.raises(RuntimeError, match="检测到碰撞"):
        node.check_traj14_collision(np.zeros((3, 14)), np.ones(6), "test")
    for pub in node.traj_pubs:
        pub.publish.assert_not_called()


def test_ik_rejects_bad_orientation_or_nan(node):
    node.arm_ik = Mock()
    node.arm_ik.translational_error.return_value = np.zeros(6)
    node.arm_ik.rotational_error.return_value = [0, 0, 0, 0, 0.2, 0]
    with pytest.raises(RuntimeError, match="右臂 IK"):
        node.verify_ik(node.targets["initial"])
    node.arm_ik.rotational_error.return_value = np.zeros(6)
    node.arm_ik.translational_error.return_value = [np.nan, 0, 0, 0, 0, 0]
    with pytest.raises(RuntimeError, match="左臂 IK"):
        node.verify_ik(node.targets["initial"])


@pytest.mark.parametrize("right_arrives", [True, False])
@pytest.mark.parametrize("target_name", ["initial", "final"])
def test_motion_waits_30s_and_requires_both_arms(node, monkeypatch, right_arrives, target_name):
    now = fake_time(node, monkeypatch)
    target = node.targets[target_name]
    node.current_targets = Mock(return_value=target)
    goal = np.full(14, 0.2)
    node.plan_segment = Mock(return_value=(
        node.trajectory_messages(node.interpolate_q14(np.zeros(14), goal)), goal,
    ))

    def joints():
        actual = np.zeros(20)
        if node.motion_active:
            actual[:7] = goal[:7]
            if right_arrives:
                actual[7:14] = goal[7:]
        return actual

    node.snapshot_joints = joints
    node.hold_arms = Mock()
    next_stage = "at_initial" if target_name == "initial" else "at_final"
    node.execute_step(next_stage, target_name)
    if target_name == "final":
        assert node.plan_segment.call_args.kwargs["via_targets"] is node.targets["final_via"]
    left_msg = node.traj_pubs[0].publish.call_args.args[0]
    right_msg = node.traj_pubs[1].publish.call_args.args[0]
    assert left_msg.header.stamp == right_msg.header.stamp
    assert left_msg.header.stamp.nanosec == 500000000
    assert now[0] >= 30.5
    for pub in node.traj_pubs:
        pub.publish.assert_called_once()
    if right_arrives:
        assert node.stage == next_stage
        node.hold_arms.assert_not_called()
    else:
        assert node.stage == "fault"
        node.hold_arms.assert_called_once()


def test_failed_plan_preserves_stage_and_publishes_nothing(node):
    node.execute_motion = Mock(side_effect=RuntimeError("collision"))
    node.execute_step("at_initial", "initial")
    assert node.stage == "ready"
    assert not node.is_executing
    for pub in node.traj_pubs:
        pub.publish.assert_not_called()


@pytest.mark.parametrize("point_num", [3, 4, 50])
@pytest.mark.parametrize("ratio", [0.3, 0.5, 0.8])
def test_via_curve_includes_exact_knot_and_preserves_total_duration(node, point_num, ratio):
    node.segment_duration = 10.0
    node.point_num = point_num
    node.final_via_time_ratio = ratio
    start = np.linspace(-0.3, 0.3, 14)
    via, goal = start + 0.4, start + 0.7
    positions, times, velocities = node.interpolate_via_q14(start, via, goal)
    assert positions.shape == velocities.shape == (point_num, 14)
    assert times[0] == 0.0 and times[-1] == 10.0
    assert np.all(np.diff(times) > 0.0)
    via_index = np.flatnonzero(times == 10.0 * ratio).item()
    np.testing.assert_allclose(positions[0], start)
    np.testing.assert_allclose(positions[via_index], via)
    np.testing.assert_allclose(positions[-1], goal)
    np.testing.assert_allclose(velocities[[0, -1]], 0.0, atol=1e-12)
    assert np.all(velocities[via_index] > 0.0)
    # Reconstruct what the controller executes from position/velocity samples.
    executed = grasp.CubicHermiteSpline(times, positions, velocities)
    before = executed(times[via_index] - 1e-7, 1)
    after = executed(times[via_index] + 1e-7, 1)
    np.testing.assert_allclose(before, after, atol=1e-7)


def test_via_curve_does_not_overshoot_and_only_reversing_joints_stop(node):
    start = np.zeros(14)
    via = np.full(14, 0.4)
    goal = np.array([0.2, 0.7, 0.4] * 4 + [0.2, 0.7])
    positions, times, velocities = node.interpolate_via_q14(start, via, goal)
    executed = grasp.CubicHermiteSpline(times, positions, velocities)
    dense = executed(np.linspace(0, node.segment_duration, 1001))
    assert np.all(dense >= -1e-12)
    assert np.all(dense <= np.maximum(via, goal) + 1e-12)
    at_via = executed(node.segment_duration * node.final_via_time_ratio, 1)
    np.testing.assert_allclose(at_via[goal <= via], 0.0, atol=1e-12)
    assert np.all(at_via[goal > via] > 0.0)


def test_final_plan_solves_both_knots_and_checks_one_complete_trajectory(node):
    node.ensure_planners = Mock()
    node.verify_ik = Mock()
    node.check_traj14_collision = Mock()
    node.arm_ik = Mock()
    start = np.zeros(20)
    via, goal = np.full(14, 0.2), np.full(14, 0.35)
    node.arm_ik.solve_ik.side_effect = [(via, None), (goal, None)]
    messages, actual_goal = node.plan_segment(
        start, node.targets["final"], "final", via_targets=node.targets["final_via"],
    )
    assert node.arm_ik.solve_ik.call_count == 2
    calls = node.arm_ik.solve_ik.call_args_list
    np.testing.assert_allclose(calls[0].kwargs["current_lr_arm_motor_q"], start[:14])
    np.testing.assert_allclose(calls[1].kwargs["current_lr_arm_motor_q"], via)
    assert node.verify_ik.call_count == 2
    np.testing.assert_allclose(actual_goal, goal)
    node.check_traj14_collision.assert_called_once()
    checked = node.check_traj14_collision.call_args.args[0]
    assert any(np.allclose(q, via) for q in checked)
    for side, message in enumerate(messages):
        assert message.points[-1].time_from_start.sec == 30
        middle = next(p for p in message.points if p.time_from_start.sec == 15
                      and p.time_from_start.nanosec == 0)
        np.testing.assert_allclose(middle.positions, via[side * 7:(side + 1) * 7])
        assert np.all(np.asarray(middle.velocities) > 0.0)
    for left, right in zip(messages[0].points, messages[1].points):
        assert left.time_from_start == right.time_from_start


@pytest.mark.parametrize("failure", ["ik", "collision"])
def test_final_via_failure_does_not_publish_either_arm(node, failure):
    node.stage = "grippers_closed"
    node.snapshot_joints = Mock(return_value=np.zeros(20))
    node.current_targets = Mock(return_value=node.targets["grasp"])
    node.ensure_planners = Mock()
    node.verify_ik = Mock()
    node.check_traj14_collision = Mock()
    node.arm_ik = Mock()
    goal = np.full(14, np.nan if failure == "ik" else 0.35)
    node.arm_ik.solve_ik.side_effect = [(np.full(14, 0.2), None), (goal, None)]
    if failure == "collision":
        node.check_traj14_collision.side_effect = RuntimeError("via collision")
    node.execute_step("at_final", "final")
    assert node.stage == "grippers_closed"
    assert not node.motion_active
    for pub in node.traj_pubs:
        pub.publish.assert_not_called()


def hand_feedback(position, target=1.0, position_reached=False,
                  torque_reached=False, ready=True, command_id=1,
                  valid=True, alarm=0):
    return dict(position=position, target=target, position_reached=position_reached,
                torque_reached=torque_reached, ready=ready, command_id=command_id,
                valid=valid, alarm=alarm, target_force=50)


@pytest.mark.parametrize("left,right,close,success", [
    (hand_feedback(0.4, torque_reached=True),
     hand_feedback(0.6, torque_reached=True), True, True),
    (hand_feedback(1.0, position_reached=True),
     hand_feedback(0.6, torque_reached=True), True, True),
    (hand_feedback(1.0, position_reached=True),
     hand_feedback(1.0, position_reached=True), True, True),
    (hand_feedback(0.4), hand_feedback(0.6), True, False),  # Stable alone is insufficient.
    (hand_feedback(0.4, torque_reached=True), hand_feedback(0.6), True, False),
    (hand_feedback(0.4, torque_reached=True, ready=False),
     hand_feedback(0.6, torque_reached=True), True, False),
    (hand_feedback(0.0, target=0.0, position_reached=True),
     hand_feedback(0.0, target=0.0, position_reached=True), False, True),
    (hand_feedback(0.4, target=0.0, torque_reached=True),
     hand_feedback(0.6, target=0.0, torque_reached=True), False, False),
    (hand_feedback(0.0, position_reached=True),  # Residual open-position flag.
     hand_feedback(0.0, position_reached=True), True, False),
    (hand_feedback(0.4, torque_reached=True, command_id=0),
     hand_feedback(0.6, torque_reached=True, command_id=0), True, False),
    (hand_feedback(0.4, torque_reached=True, target=0.5),
     hand_feedback(0.6, torque_reached=True), True, False),
    (hand_feedback(0.4, torque_reached=True, valid=False),
     hand_feedback(0.6, torque_reached=True), True, False),
])
def test_gripper_hardware_flags(node, monkeypatch, left, right, close, success):
    node.hand_status = (0.0, {
        side: hand_feedback(0.0, command_id=0) for side in ("left", "right")
    })

    def feedback(t):
        node.hand_status_cb(SimpleNamespace(data=json.dumps(dict(left=left, right=right))))

    now = fake_time(node, monkeypatch, feedback)
    if success:
        node.execute_grippers(close)
        assert now[0] >= node.gripper_min_wait
    else:
        with pytest.raises(RuntimeError, match="操作超时"):
            node.execute_grippers(close)
    assert list(node.gripper_pub.publish.call_args.args[0].data) == (
        [1.0, 1.0] if close else [0.0, 0.0]
    )


def test_gripper_status_stale_or_alarm_blocks_next_step(node, monkeypatch):
    fake_time(node, monkeypatch)
    node.hand_status = (0.0, {
        side: hand_feedback(0.0, command_id=0) for side in ("left", "right")
    })
    with pytest.raises(RuntimeError, match="反馈中断"):
        node.execute_grippers(True)

    def alarm(t):
        node.hand_status = (t, {
            side: hand_feedback(0.4, torque_reached=True, alarm=2, valid=False)
            for side in ("left", "right")
        })

    fake_time(node, monkeypatch, alarm)
    with pytest.raises(RuntimeError, match="报警"):
        node.execute_grippers(True)


@pytest.mark.parametrize("enabled,side,alarm,expected", [
    (False, "left", 0x10000000, "报警"),
    (True, "left", 0x10000000, None),
    (True, "left", 0x10000040, "阻断位 0x40"),  # Drop + undervoltage.
    (True, "left", 0x20000000, "报警"),
    (True, "right", 0x10000000, "报警"),
])
def test_drop_alarm_policy_is_local_and_bit_specific(
        node, monkeypatch, enabled, side, alarm, expected):
    node.ignore_left_drop_alarm = enabled
    node.hand_status = (0.0, {
        s: hand_feedback(0.0, command_id=0) for s in ("left", "right")
    })

    def feedback(t):
        status = {s: hand_feedback(0.4, torque_reached=True) for s in ("left", "right")}
        status[side].update(alarm=alarm, valid=False, feedback_valid=True,
                            model="ctag2f90d")
        node.hand_status_cb(SimpleNamespace(data=json.dumps(status)))

    fake_time(node, monkeypatch, feedback)
    if expected:
        with pytest.raises(RuntimeError, match=expected):
            node.execute_grippers(True)
    else:
        node.execute_grippers(True)
        assert node.get_logger().warning.call_count == 1


@pytest.mark.parametrize("change,close,expected", [
    ({"feedback_valid": False}, True, "操作超时"),
    ({"feedback_valid": None}, True, "操作超时"),  # Old driver lacks this field.
    ({"model": "ctag2f120"}, True, "报警"),
    ({"ready": False}, True, "操作超时"),
    ({"torque_reached": False}, True, "操作超时"),
    ({"target": 0.5}, True, "操作超时"),
    ({"command_id": 0}, True, "操作超时"),
    ({}, False, "操作超时"),  # Opening still requires position reached.
    ({"position": 0.0, "position_reached": True}, False, None),
])
def test_ignored_drop_still_requires_valid_command_and_completion(
        node, monkeypatch, change, close, expected):
    node.ignore_left_drop_alarm = True
    node.hand_status = (0.0, {
        s: hand_feedback(0.0, command_id=0) for s in ("left", "right")
    })

    def feedback(t):
        target = 1.0 if close else 0.0
        left = hand_feedback(0.4, target=target, torque_reached=True,
                             alarm=0x10000000, valid=False)
        left.update(feedback_valid=True, model="ctag2f90d")
        left.update(change)
        if left.get("feedback_valid") is None:
            left.pop("feedback_valid", None)
        right = hand_feedback(target, target=target, position_reached=True)
        node.hand_status_cb(SimpleNamespace(data=json.dumps(dict(left=left, right=right))))

    fake_time(node, monkeypatch, feedback)
    if expected:
        with pytest.raises(RuntimeError, match=expected):
            node.execute_grippers(close)
    else:
        node.execute_grippers(close)


@pytest.mark.parametrize("change", [
    {"feedback_valid": "true"}, {"alarm": -1}, {"position": None}, {"target": None},
])
def test_malformed_alarm_feedback_is_ignored(node, change):
    left = hand_feedback(0.4, valid=False, alarm=0x10000000)
    left.update(feedback_valid=True, model="ctag2f90d")
    left.update(change)
    node.hand_status_cb(SimpleNamespace(data=json.dumps(dict(left=left, right=hand_feedback(0.5)))))
    assert node.hand_status is None


@pytest.mark.parametrize("payload", ['{}', 'null', '[]', '{broken'])
def test_invalid_gripper_status_is_ignored(node, payload):
    node.hand_status_cb(SimpleNamespace(data=payload))
    assert node.hand_status is None


def test_failed_gripper_step_cannot_enable_r(node):
    node.stage = "at_grasp"
    node.execute_grippers = Mock(side_effect=RuntimeError("no feedback"))
    node.execute_step("grippers_closed", "close")
    assert node.stage == "at_grasp"
    node.handle_key("r")
    assert not node.is_executing


def test_real_gripper_ik_round_trip_without_ros_nodes(node, monkeypatch):
    """Solve independent reachable targets with the actual URDF and IK backend."""
    import pinocchio as pin

    for name, value in grasp.IK_ENV.items():
        monkeypatch.setenv(name, value)
    start = np.array([
        0.489, 0.227, 0.105, -1.536, 0.0, 0.698, -0.279,
        -0.489, -0.227, -0.105, 1.536, 0.0, 0.698, 0.279,
        0.0, 0.0, 0.0, 0.0, 0.0, -0.96,
    ])
    solver = grasp.YmbotArmIKWaypointGripper(start, Visualization=False)
    node.arm_ik = solver
    model = solver.reduced_robot.model
    data = model.createData()
    target_q = solver.init_data.copy()
    target_q[solver.arm_q_indices[0]] += 0.08
    target_q[solver.arm_q_indices[7]] -= 0.08
    pin.framesForwardKinematics(model, data, target_q)
    targets = [data.oMf[i].homogeneous.copy() for i in (solver.L_hand_id, solver.R_hand_id)]
    assert model.frames[solver.L_hand_id].name == "left_gripper_link"
    assert model.frames[solver.R_hand_id].name == "right_gripper_link"
    solution, _ = solver.solve_ik(*targets, current_lr_arm_motor_q=start[:14])
    node.verify_ik(targets)
    assert np.linalg.norm(solution[:7] - start[:7]) > 0.01
    assert np.linalg.norm(solution[7:] - start[7:14]) > 0.01


