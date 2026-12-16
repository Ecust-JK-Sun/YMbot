#!/usr/bin/env python3
"""Keyboard-stepped dual-arm grasp with a via pose on the final trajectory."""

import json
import os
from pathlib import Path
import select
import sys
import termios
import threading
import time
import tty

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from scipy.interpolate import CubicHermiteSpline, PchipInterpolator
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# Also support running this source file directly in the user's IK environment.
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from basic_control.anydex_left_arm_grasp_once import (  # noqa: E402
    AnydexLeftArmGraspOnce,
    IK_ENV as LEFT_ARM_IK_ENV,
    JOINT_NAMES_LIST,
    LEFT_JOINT_NAMES,
    RIGHT_JOINT_NAMES,
)
from ik_solver_pkg.robot_control.ymbot_collisionchecker import CollisionChecker
from ik_solver_pkg.robot_control.ymbot_ikf_waypoint_gripper import (
    YmbotArmIKWaypointGripper,
)

# Apply the grasp diagnostic's rotation weight only to this dual-arm program.
IK_ENV = {**LEFT_ARM_IK_ENV, "YMBOT_IK_ROTATION_WEIGHT": "20.0"}


# Vendor servo protocol: alarm B (0x0403), bit 12 = workpiece drop.
# The driver combines alarm A | (alarm B << 16).
LEFT_DROP_ALARM = 0x10000000


# Position: metres in base_link; quaternion order: [qx, qy, qz, qw].
# ROS parameters below allow changing each arm's targets independently.
TARGETS = {
    "initial": {
        "left": ([0.390, 0.182, 0.759], [-0.073, -0.672, -0.199, 0.709]),
        "right": ([0.348, -0.201, 0.759], [0.070, -0.666, 0.196, 0.716]),
    },
    "grasp": {
        "left": ([0.395, 0.186, 0.738], [-0.072, -0.689, -0.099, 0.714]),
        "right": ([0.368, -0.201, 0.722], [0.001, -0.684, 0.016, 0.730]),
    },
    "final_via": {
        "left": ([0.319, 0.163, 0.889], [-0.219, -0.683, -0.220, 0.662]),
        "right": ([0.275, -0.341, 0.770], [0.027, -0.708, 0.063, 0.703]),
    },
    "final": {
        "left": ([0.347, 0.006, 0.878], [-0.301, -0.671, -0.291, 0.612]),
        "right": ([0.318, -0.054, 0.745], [0.271, -0.642, 0.303, 0.650]),
    },
}

# key -> (required completed stage, next completed stage, target / command)
STEPS = {
    "q": ("ready", "at_initial", "initial"),
    "w": ("at_initial", "at_grasp", "grasp"),
    "e": ("at_grasp", "grippers_closed", "close"),
    "r": ("grippers_closed", "at_final", "final"),
    "t": ("at_final", "done", "open"),
}
PROMPTS = {
    "ready": "按 q 读取当前双臂 TF 并运动到第一点（初始位置）。",
    "at_initial": "第一点已到位；按 w 运动到第二点（左右抓取点）。",
    "at_grasp": "第二点已到位；按 e 闭合左右夹爪。",
    "grippers_closed": "双夹爪已报告位置/力矩到达；按 r 经中间点连续运动到 final。",
    "at_final": "第三点已到位，运动规划结束；按 t 张开左右夹爪。",
    "done": "双夹爪已张开，全部完成；按 Ctrl+C 退出。",
    "fault": "运动未确认完成，已请求双臂保持；检查机器人后重启脚本。",
}


class AnydexDualArmGraspOnce(Node):
    # Reuse the reference script's exact pose conversion, cubic joint
    # interpolation and full-20-joint URDF/SRDF collision checks.
    pose_to_matrix = staticmethod(AnydexLeftArmGraspOnce.pose_to_matrix)
    lookup_frame_matrix = AnydexLeftArmGraspOnce.lookup_frame_matrix
    interpolate_q14 = AnydexLeftArmGraspOnce.interpolate_q14
    check_traj14_collision = AnydexLeftArmGraspOnce.check_traj14_collision

    def __init__(self):
        super().__init__("anydex_dual_arm_grasp_once")
        defaults = {
            "segment_duration": 5.0,
            "final_via_time_ratio": 0.5,
            "point_num": 50,
            "start_delay": 0.5,
            "joint_state_timeout": 1.0,
            "arrival_timeout": 10.0,
            "joint_tolerance": 0.03,
            "position_tolerance": 0.01,
            "orientation_tolerance": 0.05,
            "gripper_timeout": 60.0,
            "gripper_min_wait": 0.3,
            "gripper_tolerance": 0.02,
            "ignore_left_drop_alarm": True,
            "left_close_value": 1.0,
            "right_close_value": 1.0,
            "left_trajectory_topic": "/left_arm_controller/joint_trajectory",
            "right_trajectory_topic": "/right_arm_controller/joint_trajectory",
            "hand_grasp_topic": "/hand_grasp",
            "hand_status_topic": "/hand_grasp_status",
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
            setattr(self, name, self.get_parameter(name).value)
        for name in (
            "segment_duration", "start_delay", "joint_state_timeout",
            "arrival_timeout", "joint_tolerance", "position_tolerance",
            "orientation_tolerance", "gripper_timeout", "gripper_min_wait",
            "gripper_tolerance",
        ):
            value = float(getattr(self, name))
            if not np.isfinite(value) or value <= 0:
                raise ValueError(f"{name} 必须为有限正数")
        if self.point_num < 3:
            raise ValueError("point_num 必须至少为 3，以包含起点、中间点和终点")
        if (not np.isfinite(self.final_via_time_ratio)
                or not 0.0 < self.final_via_time_ratio < 1.0):
            raise ValueError("final_via_time_ratio 必须在 (0, 1) 内")
        for value in (self.left_close_value, self.right_close_value):
            if not np.isfinite(value) or not 0.0 < value <= 1.0:
                raise ValueError("left/right_close_value 必须在 (0, 1] 内")
        if self.gripper_timeout <= self.gripper_min_wait:
            raise ValueError("gripper_timeout 必须大于最小等待时间")

        self.targets = {}
        for target, arms in TARGETS.items():
            self.targets[target] = []
            for side, (position, quaternion) in arms.items():
                self.declare_parameter(f"{target}.{side}.position", position)
                self.declare_parameter(f"{target}.{side}.quaternion", quaternion)
                pos = np.asarray(self.get_parameter(f"{target}.{side}.position").value)
                quat = np.asarray(self.get_parameter(f"{target}.{side}.quaternion").value)
                if (pos.shape != (3,) or quat.shape != (4,)
                        or not np.isfinite(pos).all() or not np.isfinite(quat).all()
                        or np.linalg.norm(quat) < 1e-9):
                    raise ValueError(f"{target}.{side} 的位置或四元数无效")
                self.targets[target].append(self.pose_to_matrix(pos, quat))

        self.data_lock = threading.Lock()
        self.full_joint_value = np.zeros(20, dtype=float)
        self.joint_received_at = np.full(20, -np.inf)
        self.hand_status = None
        self.arm_ik = None
        self.ik_body_neck = None
        self.collision_checker = None
        self.stage = "ready"
        self.is_executing = False
        self.motion_active = False
        self.stop_event = threading.Event()
        self.worker = None
        self.old_terminal_settings = None
        self.ik_frame = "base_link"
        self.ee_frames = ("left_gripper_link", "right_gripper_link")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.traj_pubs = [
            self.create_publisher(JointTrajectory, topic, 10)
            for topic in (self.left_trajectory_topic, self.right_trajectory_topic)
        ]
        self.gripper_pub = self.create_publisher(
            Float32MultiArray, self.hand_grasp_topic, 10,
        )
        self.create_subscription(JointState, "/joint_states", self.joint_state_cb, 50)
        self.create_subscription(
            String, self.hand_status_topic, self.hand_status_cb, 10,
        )
        if sys.stdin.isatty():
            self.old_terminal_settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
            self.create_timer(0.05, self.keyboard_timer_cb)
        else:
            self.get_logger().warning("stdin 不是 TTY，请在交互终端直接运行本脚本。")
        self.get_logger().info(
            f"每个运动段 {self.segment_duration:.1f}s；"
            "q → w → e → r → t，Ctrl+C 退出。启动时不发送运动或夹爪命令。"
        )
        self.get_logger().info(PROMPTS[self.stage])
        if self.ignore_left_drop_alarm:
            self.get_logger().warning(
                "本脚本已启用 ignore_left_drop_alarm：仅忽略左侧 CTAG2F90-D "
                "掉落报警位 0x10000000；真实工件掉落也不会因此中止当前夹爪步骤。"
            )

    def joint_state_cb(self, msg):
        now = time.monotonic()
        positions = dict(zip(msg.name, msg.position))
        with self.data_lock:
            for i, name in enumerate(JOINT_NAMES_LIST):
                value = positions.get(name)
                if value is not None and np.isfinite(value):
                    self.full_joint_value[i] = value
                    self.joint_received_at[i] = now

    def hand_status_cb(self, msg):
        try:
            status = json.loads(msg.data)
            for side in ("left", "right"):
                hand = status[side]
                if (type(hand["command_id"]) is not int or hand["command_id"] < 0
                        or type(hand["alarm"]) is not int or hand["alarm"] < 0):
                    return
                if ("feedback_valid" in hand
                        and type(hand["feedback_valid"]) is not bool):
                    return
                if any(type(hand[key]) is not bool for key in (
                    "valid", "ready", "position_reached", "torque_reached",
                )):
                    return
                if (hand["valid"] or hand.get("feedback_valid", False)) and not all(
                    isinstance(hand[key], (int, float)) and np.isfinite(hand[key])
                    and 0.0 <= hand[key] <= 1.0 for key in ("target", "position")
                ):
                    return
        except (ValueError, TypeError, KeyError):
            return
        with self.data_lock:
            self.hand_status = (time.monotonic(), status)

    def snapshot_joints(self):
        with self.data_lock:
            ages = time.monotonic() - self.joint_received_at
            if np.any(ages > self.joint_state_timeout):
                missing = [JOINT_NAMES_LIST[i] for i in np.flatnonzero(
                    ages > self.joint_state_timeout
                )]
                raise RuntimeError(f"/joint_states 缺失或过期: {missing}")
            return self.full_joint_value.copy()

    def current_targets(self):
        targets = []
        for frame in self.ee_frames:
            matrix = self.lookup_frame_matrix(self.ik_frame, frame)
            common_time = self.tf_buffer.get_latest_common_time(self.ik_frame, frame)
            # tf2 returns SYSTEM_TIME, while the node clock uses ROS_TIME.
            age = (self.get_clock().now().nanoseconds - common_time.nanoseconds) * 1e-9
            if age > self.joint_state_timeout or age < -self.joint_state_timeout:
                raise RuntimeError(f"{self.ik_frame} -> {frame} TF 过期或时间不同步")
            targets.append(matrix)
        return targets

    def keyboard_timer_cb(self):
        readable, _, _ = select.select([sys.stdin], [], [], 0.0)
        if readable:
            self.handle_key(sys.stdin.read(1).lower())

    def handle_key(self, key):
        if key not in STEPS:
            return
        required, next_stage, target = STEPS[key]
        with self.data_lock:
            if self.is_executing or self.stage != required:
                self.get_logger().warning(
                    f"忽略 {key}：当前阶段 {self.stage}，执行中={self.is_executing}。"
                )
                return
            # Reserve the step before starting a worker: repeated keys cannot race.
            self.is_executing = True
        self.worker = threading.Thread(
            target=self.execute_step, args=(next_stage, target), daemon=True,
        )
        self.worker.start()

    def ensure_planners(self, full_start):
        if self.arm_ik is None or not np.allclose(
            full_start[14:], self.ik_body_neck, atol=0.001, rtol=0,
        ):
            for name, value in IK_ENV.items():
                os.environ[name] = value
            # The solver locks body and neck when building its reduced model.
            self.arm_ik = YmbotArmIKWaypointGripper(
                init_positions=full_start, Visualization=False,
            )
            self.ik_body_neck = full_start[14:].copy()
        if self.collision_checker is None:
            description = get_package_share_directory("ymbot_d_description")
            self.collision_checker = CollisionChecker(
                node=self,
                urdf_path=os.path.join(description, "urdf", "ymbot_d.urdf"),
                srdf_path=os.path.join(description, "srdf", "ymbot_d.srdf"),
                init_positions=full_start,
                check_freq=30,
            )
            # Collision checks run synchronously over the exact planned points,
            # as in the reference; do not feed the checker's background thread.

    def verify_ik(self, targets):
        errors = (
            np.asarray(self.arm_ik.translational_error(
                self.arm_ik.init_data, *targets,
            ), dtype=float).reshape(2, 3),
            np.asarray(self.arm_ik.rotational_error(
                self.arm_ik.init_data, *targets,
            ), dtype=float).reshape(2, 3),
        )
        for i, side in enumerate(("左", "右")):
            pos_error, rot_error = (float(np.linalg.norm(e[i])) for e in errors)
            self.get_logger().info(
                f"{side}臂 IK 误差: {pos_error:.5f}m, {rot_error:.5f}rad"
            )
            if (not np.isfinite([pos_error, rot_error]).all()
                    or pos_error > self.position_tolerance
                    or rot_error > self.orientation_tolerance):
                raise RuntimeError(f"{side}臂 IK 未达到目标位姿容差，不发布轨迹")

    def interpolate_via_q14(self, q0, qvia, qf):
        """One C1 joint curve through the via pose, with zero endpoint velocity.

        PCHIP's interior tangents avoid overshooting joint extrema. A joint
        that continues in the same direction passes the via point without
        stopping; a joint that reverses direction has zero velocity there.
        """
        knot_times = np.array([
            0.0, self.segment_duration * self.final_via_time_ratio, self.segment_duration,
        ])
        knots = np.stack([np.asarray(q, dtype=float).reshape(14) for q in (q0, qvia, qf)])
        derivatives = PchipInterpolator(knot_times, knots, axis=0).derivative()(knot_times)
        derivatives[[0, -1]] = 0.0
        curve = CubicHermiteSpline(knot_times, knots, derivatives, axis=0)
        first_intervals = min(max(
            int(round((self.point_num - 1) * self.final_via_time_ratio)), 1,
        ), self.point_num - 2)
        times = np.concatenate([
            np.linspace(knot_times[0], knot_times[1], first_intervals + 1),
            np.linspace(knot_times[1], knot_times[2], self.point_num - first_intervals)[1:],
        ])
        return curve(times), times, curve(times, 1)

    def plan_segment(self, full_start, targets, name, via_targets=None):
        self.ensure_planners(full_start)
        joint_knots = [full_start[:14].copy()]
        pose_targets = [targets] if via_targets is None else [via_targets, targets]
        for pose in pose_targets:
            qf, _ = self.arm_ik.solve_ik(
                *pose, current_lr_arm_motor_q=joint_knots[-1].copy(),
            )
            qf = np.asarray(qf, dtype=float).reshape(14)
            if not np.isfinite(qf).all():
                raise RuntimeError("IK 结果包含 NaN 或 Inf")
            self.verify_ik(pose)
            joint_knots.append(qf.copy())
        times = velocities = None
        if via_targets is None:
            traj14 = self.interpolate_q14(joint_knots[0], qf)
        else:
            traj14, times, velocities = self.interpolate_via_q14(*joint_knots)
        self.check_traj14_collision(traj14, full_start[14:], name)
        return self.trajectory_messages(traj14, times=times, velocities=velocities), qf

    def trajectory_messages(self, traj14, times=None, velocities=None):
        if times is None:
            times = np.linspace(0.0, self.segment_duration, len(traj14))
        messages = []
        for side, names in enumerate((LEFT_JOINT_NAMES, RIGHT_JOINT_NAMES)):
            msg = JointTrajectory()
            msg.joint_names = names
            for i, q14 in enumerate(traj14):
                point = JointTrajectoryPoint()
                point.positions = q14[side * 7: (side + 1) * 7].tolist()
                if velocities is not None:
                    # Positions + velocities let the controller reproduce the
                    # checked cubic curve rather than linearly joining samples.
                    point.velocities = velocities[i, side * 7: (side + 1) * 7].tolist()
                point.time_from_start = Duration(seconds=float(times[i])).to_msg()
                msg.points.append(point)
            messages.append(msg)
        return messages

    @staticmethod
    def pose_errors(actual, target):
        return (
            float(np.linalg.norm(actual[:3, 3] - target[:3, 3])),
            float(Rotation.from_matrix(
                actual[:3, :3] @ target[:3, :3].T,
            ).magnitude()),
        )

    def require_running(self):
        if self.stop_event.is_set() or not rclpy.ok():
            raise RuntimeError("流程已取消")

    def execute_motion(self, target):
        full_start = self.snapshot_joints()
        current = self.current_targets()
        for side, matrix in zip(("left", "right"), current):
            self.get_logger().info(
                f"当前 base_link -> {side}_gripper_link: "
                f"position={matrix[:3, 3].tolist()}, "
                f"quaternion_xyzw={Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()}"
            )
        if any(pub.get_subscription_count() == 0 for pub in self.traj_pubs):
            raise RuntimeError("左右臂轨迹话题必须均有控制器订阅")
        targets = self.targets[target]
        if target == "final":
            self.get_logger().info(
                "规划当前位置 → final_via → final，一次发布整条双臂轨迹；"
                f"中间点时刻={self.segment_duration * self.final_via_time_ratio:.2f}s，"
                f"总时长={self.segment_duration:.2f}s。"
            )
            messages, qf = self.plan_segment(
                full_start, targets, target, via_targets=self.targets["final_via"],
            )
        else:
            messages, qf = self.plan_segment(full_start, targets, target)
        self.require_running()
        actual_start = self.snapshot_joints()
        if (np.max(np.abs(actual_start[:14] - full_start[:14])) > self.joint_tolerance
                or np.max(np.abs(actual_start[14:] - full_start[14:])) > 0.001):
            raise RuntimeError("规划期间机器人关节发生变化，请重新按当前步骤键")
        stamp = (self.get_clock().now() + Duration(seconds=self.start_delay)).to_msg()
        for msg in messages:
            msg.header.stamp = stamp
        # Mark before publishing so a partial publish failure also requests a hold.
        self.motion_active = True
        for pub, msg in zip(self.traj_pubs, messages):
            pub.publish(msg)
        self.get_logger().info(f"双臂 {target} 轨迹已发布，各 {self.segment_duration:.1f}s。")
        end_time = time.monotonic() + self.start_delay + self.segment_duration
        deadline = end_time + self.arrival_timeout
        last_errors = None
        while time.monotonic() < deadline:
            self.require_running()
            measured = self.snapshot_joints()
            if np.max(np.abs(measured[14:] - full_start[14:])) > 0.01:
                raise RuntimeError("运动期间 Body/Neck 改变，原碰撞检测条件已失效")
            if time.monotonic() >= end_time:
                joint_error = float(np.max(np.abs(measured[:14] - qf)))
                pose_errors = [self.pose_errors(a, b) for a, b in zip(
                    self.current_targets(), targets,
                )]
                last_errors = (joint_error, pose_errors)
                if joint_error <= self.joint_tolerance and all(
                    p <= self.position_tolerance and r <= self.orientation_tolerance
                    for p, r in pose_errors
                ):
                    self.motion_active = False
                    return
            self.stop_event.wait(0.05)
        raise RuntimeError(f"双臂到位超时，最后误差（关节/两侧位姿）: {last_errors}")

    def execute_grippers(self, close):
        if self.gripper_pub.get_subscription_count() == 0:
            raise RuntimeError(f"{self.hand_grasp_topic} 没有夹爪控制器订阅")
        with self.data_lock:
            if (self.hand_status is None or time.monotonic() - self.hand_status[0]
                    > self.joint_state_timeout):
                raise RuntimeError(f"{self.hand_status_topic} 没有新鲜的双夹爪到达状态")
            before_ids = [self.hand_status[1][side]["command_id"] for side in ("left", "right")]
        target = np.array(
            [self.left_close_value, self.right_close_value] if close else [0.0, 0.0],
        )
        command = Float32MultiArray()
        command.data = target.tolist()
        sent_at = time.monotonic()
        self.require_running()
        self.gripper_pub.publish(command)
        self.get_logger().info(f"双夹爪指令已发布: {command.data}，等待硬件位置/力矩到达。")
        warned_drop = False
        while time.monotonic() - sent_at < self.gripper_timeout:
            self.require_running()
            now = time.monotonic()
            with self.data_lock:
                received_at, status = self.hand_status
            if now - received_at > self.joint_state_timeout:
                raise RuntimeError("双夹爪反馈中断；不能确认操作完成")
            if received_at >= sent_at and now - sent_at >= self.gripper_min_wait:
                completed = []
                for i, side in enumerate(("left", "right")):
                    hand = status[side]
                    # An old open/close status cannot acknowledge this command.
                    acknowledged = hand["command_id"] > before_ids[i]
                    ignored_alarm = (
                        hand["alarm"] & LEFT_DROP_ALARM
                        if self.ignore_left_drop_alarm and side == "left"
                        and hand.get("model") == "ctag2f90d" else 0
                    )
                    blocking_alarm = hand["alarm"] & ~ignored_alarm
                    if acknowledged and blocking_alarm:
                        raise RuntimeError(
                            f"{side} 夹爪报警: 0x{hand['alarm']:X}"
                            f"（阻断位 0x{blocking_alarm:X}）"
                        )
                    if acknowledged and ignored_alarm and not warned_drop:
                        self.get_logger().warning(
                            "本次夹爪操作忽略 left 掉落报警位 0x10000000；"
                            "仍等待有效反馈及硬件位置/力矩到达。"
                        )
                        warned_drop = True
                    feedback_valid = hand["valid"] or (
                        ignored_alarm != 0 and hand.get("feedback_valid") is True
                    )
                    if (not acknowledged or not feedback_valid
                            or abs(hand["target"] - target[i]) > 0.0002):
                        completed.append(False)
                        continue
                    at_position = (
                        hand["position_reached"]
                        and abs(hand["position"] - target[i]) <= self.gripper_tolerance
                    )
                    # Closing: hardware position OR torque reached. Opening:
                    # position only, since torque can also mean an obstruction.
                    completed.append(hand["ready"] and (
                        at_position or (close and hand["torque_reached"])
                    ))
                if all(completed):
                    for side in ("left", "right"):
                        hand = status[side]
                        reason = "力矩到达" if close and hand["torque_reached"] else "位置到达"
                        self.get_logger().info(
                            f"{side} 夹爪完成: {reason}, position={hand['position']:.4f}, "
                            f"target_force={hand.get('target_force')}%"
                        )
                    return
            self.stop_event.wait(0.05)
        raise RuntimeError("双夹爪操作超时；检查实际夹持/张开情况后重试当前按键")

    def hold_arms(self):
        try:
            q = self.snapshot_joints()
            for i, pub in enumerate(self.traj_pubs):
                msg = JointTrajectory()
                msg.joint_names = (LEFT_JOINT_NAMES, RIGHT_JOINT_NAMES)[i]
                point = JointTrajectoryPoint()
                point.positions = q[i * 7: (i + 1) * 7].tolist()
                point.time_from_start = Duration(seconds=0.2).to_msg()
                msg.points.append(point)
                pub.publish(msg)
            self.motion_active = False
        except Exception as exc:
            self.get_logger().error(f"无法下发双臂保持指令: {exc}")

    def execute_step(self, next_stage, target):
        try:
            if target in ("close", "open"):
                self.execute_grippers(close=target == "close")
            else:
                self.execute_motion(target)
            self.require_running()
            with self.data_lock:
                self.stage = next_stage
        except Exception as exc:
            if self.motion_active:
                self.hold_arms()
                with self.data_lock:
                    self.stage = "fault"
            self.get_logger().error(f"当前步骤未完成: {exc}")
        finally:
            with self.data_lock:
                self.is_executing = False
                stage = self.stage
            if not self.stop_event.is_set():
                self.get_logger().info(PROMPTS[stage])

    def destroy_node(self):
        self.stop_event.set()
        if self.old_terminal_settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_terminal_settings)
            self.old_terminal_settings = None
        if self.worker is not None:
            self.worker.join()
        if self.motion_active:
            self.hold_arms()
        if self.collision_checker is not None:
            self.collision_checker.shutdown()
        return super().destroy_node()


def main(args=None):
    # Keep publishers alive until destroy_node() has requested an arm hold.
    # Python's normal Ctrl+C raises KeyboardInterrupt in the main thread.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = AnydexDualArmGraspOnce()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
