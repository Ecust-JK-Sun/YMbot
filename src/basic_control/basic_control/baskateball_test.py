#!/usr/bin/env python3
"""Manual dual-arm waypoint IK test using the yolo_lift_drop_box planning path."""

import os
import sys
import threading
import time
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from rclpy.duration import Duration as RclpyDuration
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ik_solver_pkg.robot_control.ymbot_collisionchecker import CollisionChecker
from ik_solver_pkg.robot_control.ymbot_ikf_waypoint import YmbotArmIKWaypoint


# ========================= Manual Edit Area =========================
# Same frame used by control_integration_fusionvision.launch.py stable_pose output.
TARGET_FRAME = "base_link"

# "both": use both manual targets below.
# "left": use the left manual target, keep the right wrist at its current TF pose.
# "right": use the right manual target, keep the left wrist at its current TF pose.
TARGET_SIDE = "both"

# Wrist target pose in TARGET_FRAME. Position unit: m. Quaternion: [qx, qy, qz, qw].
LEFT_TARGET_POSITION = [0.123, 0.165, 0.862]
LEFT_TARGET_ORIENTATION = [-0.282835, -0.686532, -0.014656, 0.669675]

RIGHT_TARGET_POSITION = [0.123, -0.165, 0.863]
RIGHT_TARGET_ORIENTATION = [0.274705, -0.693450, 0.003033, 0.666074]
# Trajectory settings.
DURATION = 10.0
POINT_NUM = 50
START_DELAY = 0.2

# True publishes to /left_arm_controller/joint_trajectory and /right_arm_controller/joint_trajectory.
# False only plans and prints the final joint goals.
EXECUTE_MOTION = True
AUTO_START = False

# yolo_lift_drop_box.py style collision check on every interpolated q14 point.
ENABLE_COLLISION_CHECK = True

# Extra test guard. Set to None to disable.
MAX_JOINT_DELTA_RAD = 1.0

IK_ENV = {
    "YMBOT_IK_ENABLE_AXIS_TR": "0",
    "YMBOT_IK_TRANSLATION_WEIGHT": "500.0",
    "YMBOT_IK_ROTATION_WEIGHT": "5.0",
    "YMBOT_IK_REGULARIZATION_WEIGHT": "0.002",
    "YMBOT_IK_SMOOTH_WEIGHT": "0.0",
    "YMBOT_IK_IPOPT_MAX_ITER": "150",
}
# ====================================================================


LEFT_JOINT_NAMES = [
    "Left_Arm_Joint1",
    "Left_Arm_Joint2",
    "Left_Arm_Joint3",
    "Left_Arm_Joint4",
    "Left_Arm_Joint5",
    "Left_Arm_Joint6",
    "Left_Arm_Joint7",
]

RIGHT_JOINT_NAMES = [
    "Right_Arm_Joint1",
    "Right_Arm_Joint2",
    "Right_Arm_Joint3",
    "Right_Arm_Joint4",
    "Right_Arm_Joint5",
    "Right_Arm_Joint6",
    "Right_Arm_Joint7",
]

BODY_JOINT_NAMES = [
    "Body_Joint1",
    "Body_Joint2",
    "Body_Joint3",
    "Body_Joint4",
]

NECK_JOINT_NAMES = [
    "Neck_Joint1",
    "Neck_Joint2",
]

JOINT_NAMES_LIST = LEFT_JOINT_NAMES + RIGHT_JOINT_NAMES + BODY_JOINT_NAMES + NECK_JOINT_NAMES


class BaskateballIKWaypointTest(Node):
    def __init__(self) -> None:
        super().__init__("baskateball_test")

        self.left_joint_value: Optional[List[float]] = None
        self.right_joint_value: Optional[List[float]] = None
        self.full_joint_value = np.zeros(len(JOINT_NAMES_LIST), dtype=float)

        self.arm_ik: Optional[YmbotArmIKWaypoint] = None
        self.collision_checker: Optional[CollisionChecker] = None

        self.started = AUTO_START
        self.executed = False
        self.running = False
        self.last_wait_log_time = 0.0
        self.lock = threading.Lock()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.target_tf_broadcaster = StaticTransformBroadcaster(self)
        self.publish_target_tfs()

        self.left_pub = self.create_publisher(
            JointTrajectory,
            "/left_arm_controller/joint_trajectory",
            10,
        )
        self.right_pub = self.create_publisher(
            JointTrajectory,
            "/right_arm_controller/joint_trajectory",
            10,
        )

        self.create_subscription(JointState, "/joint_states", self.joint_state_cb, 50)
        self.create_timer(0.1, self.try_start)

        if not AUTO_START:
            threading.Thread(target=self.keyboard_loop, daemon=True).start()

        mode = "publish" if EXECUTE_MOTION else "plan only"
        self.get_logger().info(
            "baskateball waypoint IK test started\n"
            f"  mode={mode}\n"
            f"  target_frame={TARGET_FRAME}\n"
            f"  target_side={TARGET_SIDE}\n"
            "  press s + Enter to run once, q + Enter to quit."
        )

    def destroy_node(self) -> bool:
        if self.collision_checker is not None:
            self.collision_checker.shutdown()
        return super().destroy_node()

    def keyboard_loop(self) -> None:
        while rclpy.ok():
            try:
                cmd = input("\nInput s + Enter to start, q + Enter to quit: ").strip().lower()
            except EOFError:
                self.get_logger().warn("stdin unavailable; cannot start from keyboard")
                return
            except KeyboardInterrupt:
                rclpy.shutdown()
                return

            if cmd in ("q", "quit", "exit"):
                rclpy.shutdown()
                return
            if cmd in ("", "s", "start"):
                with self.lock:
                    self.started = True
                self.get_logger().info("start requested")
                return

            self.get_logger().warn("please input s to start, or q to quit")

    @staticmethod
    def configure_ik_environment() -> None:
        for name, value in IK_ENV.items():
            os.environ[name] = value

    def joint_state_cb(self, msg: JointState) -> None:
        name_to_pos = dict(zip(msg.name, msg.position))
        left_ok = all(name in name_to_pos for name in LEFT_JOINT_NAMES)
        right_ok = all(name in name_to_pos for name in RIGHT_JOINT_NAMES)
        init_positions = None

        with self.lock:
            for i, name in enumerate(JOINT_NAMES_LIST):
                if name in name_to_pos:
                    self.full_joint_value[i] = float(name_to_pos[name])

            if left_ok:
                self.left_joint_value = [float(name_to_pos[name]) for name in LEFT_JOINT_NAMES]
            if right_ok:
                self.right_joint_value = [float(name_to_pos[name]) for name in RIGHT_JOINT_NAMES]

            if left_ok and right_ok and self.arm_ik is None:
                init_positions = self.full_joint_value.copy()

        if init_positions is None:
            return

        self.configure_ik_environment()
        self.get_logger().info("initializing YmbotArmIKWaypoint from /joint_states")
        self.arm_ik = YmbotArmIKWaypoint(
            init_positions=init_positions,
            Visualization=False,
        )

        if not ENABLE_COLLISION_CHECK:
            return

        urdf_path = os.path.join(
            get_package_share_directory("ymbot_d_description"),
            "urdf",
            "ymbot_d.urdf",
        )
        srdf_path = os.path.join(
            get_package_share_directory("ymbot_d_description"),
            "srdf",
            "ymbot_d.srdf",
        )
        self.collision_checker = CollisionChecker(
            node=self,
            urdf_path=urdf_path,
            srdf_path=srdf_path,
            init_positions=init_positions,
            check_freq=30,
        )
        self.get_logger().info("CollisionChecker initialized")

    def try_start(self) -> None:
        with self.lock:
            if self.executed or self.running or not self.started:
                return

            ready = (
                self.arm_ik is not None
                and self.left_joint_value is not None
                and self.right_joint_value is not None
                and (not ENABLE_COLLISION_CHECK or self.collision_checker is not None)
            )
            if not ready:
                now = time.monotonic()
                if now - self.last_wait_log_time > 1.0:
                    self.get_logger().warn("waiting for /joint_states and IK initialization")
                    self.last_wait_log_time = now
                return

            self.executed = True
            self.running = True
            left_start = list(self.left_joint_value)
            right_start = list(self.right_joint_value)

        threading.Thread(target=self.run_test, args=(left_start, right_start), daemon=True).start()

    def run_test(self, left_start: List[float], right_start: List[float]) -> None:
        try:
            self.compute_and_optionally_publish(left_start, right_start)
            self.get_logger().info("test done")
        except Exception as exc:
            self.get_logger().exception(f"test failed: {exc}")
        finally:
            self.running = False
            time.sleep(0.2)
            if rclpy.ok():
                rclpy.shutdown()

    def compute_and_optionally_publish(self, left_start: List[float], right_start: List[float]) -> None:
        left_pos, left_quat, right_pos, right_quat = self.resolve_targets()

        self.get_logger().info(f"left start joints: {self.format_values(left_start)}")
        self.get_logger().info(f"right start joints: {self.format_values(right_start)}")
        self.log_pose("left target", left_pos, left_quat)
        self.log_pose("right target", right_pos, right_quat)

        left_traj, right_traj, goal_q14 = self.plan_dual_arm_segment(
            current_left_joint=left_start,
            current_right_joint=right_start,
            left_pos=left_pos,
            left_quat=left_quat,
            right_pos=right_pos,
            right_quat=right_quat,
        )

        self.get_logger().info(f"left IK goal: {self.format_values(goal_q14[:7])}")
        self.get_logger().info(f"right IK goal: {self.format_values(goal_q14[7:14])}")

        if not EXECUTE_MOTION:
            self.get_logger().info("EXECUTE_MOTION=false; trajectory not published")
            return

        stamp = (self.get_clock().now() + RclpyDuration(seconds=START_DELAY)).to_msg()
        left_traj.header.stamp = stamp
        right_traj.header.stamp = stamp
        left_traj.header.frame_id = TARGET_FRAME
        right_traj.header.frame_id = TARGET_FRAME

        self.left_pub.publish(left_traj)
        self.right_pub.publish(right_traj)
        self.get_logger().info("published left/right JointTrajectory")
    
    def publish_target_tfs(self) -> None:
        transforms = []

        if TARGET_SIDE in ("left", "both"):
            transforms.append(
                self.make_target_tf(
                    child_frame="left_wrist_target",
                    position=LEFT_TARGET_POSITION,
                    orientation=LEFT_TARGET_ORIENTATION,
                )
            )

        if TARGET_SIDE in ("right", "both"):
            transforms.append(
                self.make_target_tf(
                    child_frame="right_wrist_target",
                    position=RIGHT_TARGET_POSITION,
                    orientation=RIGHT_TARGET_ORIENTATION,
                )
            )

        self.target_tf_broadcaster.sendTransform(transforms)
        self.get_logger().info("published manual target TFs")

    def make_target_tf(self, child_frame: str, position, orientation) -> TransformStamped:
        quat = self.normalize_quat(orientation)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = TARGET_FRAME
        tf_msg.child_frame_id = child_frame

        tf_msg.transform.translation.x = float(position[0])
        tf_msg.transform.translation.y = float(position[1])
        tf_msg.transform.translation.z = float(position[2])

        tf_msg.transform.rotation.x = float(quat[0])
        tf_msg.transform.rotation.y = float(quat[1])
        tf_msg.transform.rotation.z = float(quat[2])
        tf_msg.transform.rotation.w = float(quat[3])

        return tf_msg

    def resolve_targets(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        side = TARGET_SIDE.strip().lower()
        if side not in ("left", "right", "both"):
            raise ValueError('TARGET_SIDE must be "left", "right", or "both"')

        if side in ("left", "both"):
            left_pos = np.asarray(LEFT_TARGET_POSITION, dtype=float)
            left_quat = self.normalize_quat(LEFT_TARGET_ORIENTATION)
        else:
            left_pos, left_quat = self.lookup_current_ee_pose("left")

        if side in ("right", "both"):
            right_pos = np.asarray(RIGHT_TARGET_POSITION, dtype=float)
            right_quat = self.normalize_quat(RIGHT_TARGET_ORIENTATION)
        else:
            right_pos, right_quat = self.lookup_current_ee_pose("right")

        return left_pos, left_quat, right_pos, right_quat

    def lookup_current_ee_pose(self, side: str) -> Tuple[np.ndarray, np.ndarray]:
        source_frame = "Left_Arm_Link8" if side == "left" else "Right_Arm_Link8"
        try:
            transform = self.tf_buffer.lookup_transform(
                TARGET_FRAME,
                source_frame,
                Time(),
                timeout=RclpyDuration(seconds=2.0),
            )
        except TransformException as exc:
            raise RuntimeError(f"failed to lookup {TARGET_FRAME}->{source_frame}: {exc}") from exc

        t = transform.transform.translation
        q = transform.transform.rotation
        return (
            np.array([t.x, t.y, t.z], dtype=float),
            self.normalize_quat([q.x, q.y, q.z, q.w]),
        )

    def plan_dual_arm_segment(
        self,
        current_left_joint: List[float],
        current_right_joint: List[float],
        left_pos: np.ndarray,
        left_quat: np.ndarray,
        right_pos: np.ndarray,
        right_quat: np.ndarray,
    ) -> Tuple[JointTrajectory, JointTrajectory, np.ndarray]:
        if self.arm_ik is None:
            raise RuntimeError("YmbotArmIKWaypoint is not initialized")

        q0 = np.array(list(current_left_joint) + list(current_right_joint), dtype=float)
        left_target = self.pose_to_matrix(left_pos, left_quat)
        right_target = self.pose_to_matrix(right_pos, right_quat)

        qf, _ = self.arm_ik.solve_ik(
            left_target,
            right_target,
            current_lr_arm_motor_q=q0,
        )
        qf = np.asarray(qf, dtype=float).reshape(14)

        side = TARGET_SIDE.strip().lower()
        if side == "left":
            qf[7:14] = q0[7:14]
        elif side == "right":
            qf[:7] = q0[:7]

        if MAX_JOINT_DELTA_RAD is not None:
            max_delta = float(np.max(np.abs(qf - q0)))
            if max_delta > float(MAX_JOINT_DELTA_RAD):
                raise RuntimeError(
                    f"joint delta too large: max_delta={max_delta:.4f} rad, "
                    f"limit={float(MAX_JOINT_DELTA_RAD):.4f} rad"
                )

        traj14 = self.interpolate_q14(q0, qf, POINT_NUM)
        if ENABLE_COLLISION_CHECK:
            self.check_traj14_collision(traj14)

        left_msg, right_msg = self.traj14_to_joint_trajectory_msgs(traj14, DURATION)
        return left_msg, right_msg, qf

    def check_traj14_collision(self, traj14: np.ndarray) -> None:
        if self.collision_checker is None:
            raise RuntimeError("CollisionChecker is not initialized")

        with self.lock:
            body_neck_q = self.full_joint_value[14:20].copy()

        for i, q14 in enumerate(traj14):
            q20 = np.concatenate([np.asarray(q14, dtype=float).reshape(14), body_neck_q])
            collision = self.collision_checker._perform_collision_check(q20)
            if not collision:
                continue

            pairs = []
            collision_model = self.collision_checker.robot.collision_model
            collision_data = self.collision_checker.robot.collision_data
            for pair_index, pair in enumerate(collision_model.collisionPairs):
                result = collision_data.collisionResults[pair_index]
                if result.isCollision():
                    geom1 = collision_model.geometryObjects[pair.first].name
                    geom2 = collision_model.geometryObjects[pair.second].name
                    pairs.append(f"{geom1} <-> {geom2}")

            pair_text = "; ".join(pairs) if pairs else "unknown pair"
            raise RuntimeError(
                f"collision at interpolated point {i + 1}/{len(traj14)}: {pair_text}"
            )

        self.get_logger().info(f"collision check passed, checked {len(traj14)} points")

    def traj14_to_joint_trajectory_msgs(
        self,
        traj14: np.ndarray,
        duration: float,
    ) -> Tuple[JointTrajectory, JointTrajectory]:
        left_msg = JointTrajectory()
        right_msg = JointTrajectory()
        left_msg.joint_names = LEFT_JOINT_NAMES
        right_msg.joint_names = RIGHT_JOINT_NAMES

        point_num = traj14.shape[0]
        dt = 0.0 if point_num <= 1 else float(duration) / float(point_num - 1)

        for i, q14 in enumerate(traj14):
            left_point = JointTrajectoryPoint()
            right_point = JointTrajectoryPoint()

            left_point.positions = [float(q) for q in q14[:7]]
            right_point.positions = [float(q) for q in q14[7:14]]

            left_point.velocities = []
            right_point.velocities = []
            left_point.accelerations = []
            right_point.accelerations = []
            left_point.effort = []
            right_point.effort = []

            left_point.time_from_start = self.sec_to_duration_msg(i * dt)
            right_point.time_from_start = self.sec_to_duration_msg(i * dt)

            left_msg.points.append(left_point)
            right_msg.points.append(right_point)

        return left_msg, right_msg

    @staticmethod
    def pose_to_matrix(pos: np.ndarray, quat: np.ndarray) -> np.ndarray:
        transform = np.eye(4)
        transform[:3, :3] = Rotation.from_quat(quat).as_matrix()
        transform[:3, 3] = pos
        return transform

    @staticmethod
    def normalize_quat(quat) -> np.ndarray:
        q = np.asarray(quat, dtype=float).reshape(4)
        norm = np.linalg.norm(q)
        if norm < 1e-9:
            raise ValueError(f"invalid zero quaternion: {quat}")
        return q / norm

    @staticmethod
    def interpolate_q14(q0: np.ndarray, qf: np.ndarray, point_num: int) -> np.ndarray:
        q0 = np.asarray(q0, dtype=float).reshape(14)
        qf = np.asarray(qf, dtype=float).reshape(14)

        if point_num <= 1:
            return qf.reshape(1, 14)

        s = np.linspace(0.0, 1.0, point_num)
        blend = 3.0 * s * s - 2.0 * s * s * s
        return q0[None, :] + blend[:, None] * (qf - q0)[None, :]

    @staticmethod
    def sec_to_duration_msg(t: float) -> Duration:
        duration_msg = Duration()
        duration_msg.sec = int(t)
        duration_msg.nanosec = int((t - int(t)) * 1e9)
        return duration_msg

    def log_pose(self, label: str, pos: np.ndarray, quat: np.ndarray) -> None:
        self.get_logger().info(
            f"{label} in {TARGET_FRAME}: "
            f"pos={self.format_values(pos)} quat={self.format_values(quat)}"
        )

    @staticmethod
    def format_values(values) -> str:
        return "[" + ", ".join(f"{float(v):.4f}" for v in values) + "]"


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BaskateballIKWaypointTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
