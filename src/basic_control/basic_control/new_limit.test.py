#!/usr/bin/env python3
"""左臂夹爪相对初始位姿的单次偏移测试。

运行后按 s：读取此刻夹爪位姿和关节状态，求 IK、检查整条插值轨迹后发布。
按 q 退出（退出节点不会取消已经发布的控制器轨迹）。
x/y/z_offset：base_link 下的位移，单位 m。
roll/pitch/yaw_offset_deg：初始夹爪局部坐标系的姿态偏移，单位度；
目标旋转 R_target = R_initial @ Rotation.from_euler('xyz', offsets)。
直接读取 left_gripper_link，叠加偏移后作为原 IK 求解器的目标。
默认偏移全部为零，此时保持当前关节值，避免 IK 冗余解导致无意运动。
沿用原抓取脚本的 IK、三次平滑关节插值和逐点自碰撞检测；
这不是笛卡尔直线规划，也不包含 MoveIt 场景中的外部障碍物检测。

例：
python3 src/basic_control/basic_control/new_limit.test.py --ros-args \
  -p z_offset:=0.02 -p pitch_offset_deg:=-10.0
"""

import os
import select
import sys
import termios
import threading
import tty
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ik_solver_pkg.robot_control.ymbot_collisionchecker import CollisionChecker
from ik_solver_pkg.robot_control.ymbot_ikf_waypoint_gripper import YmbotArmIKWaypointGripper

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

JOINT_NAMES_LIST = (
    LEFT_JOINT_NAMES
    + RIGHT_JOINT_NAMES
    + BODY_JOINT_NAMES
    + NECK_JOINT_NAMES
)

IK_ENV = {
    "YMBOT_IK_ENABLE_AXIS_TR": "0",
    "YMBOT_IK_TRANSLATION_WEIGHT": "500.0",
    "YMBOT_IK_ROTATION_WEIGHT": "5.0",
    "YMBOT_IK_REGULARIZATION_WEIGHT": "0.002",
    "YMBOT_IK_SMOOTH_WEIGHT": "0.0",
    "YMBOT_IK_IPOPT_MAX_ITER": "150",
}


class LeftArmOffsetTest(Node):
    def __init__(self):
        super().__init__("left_arm_offset_test")
        defaults = {
            "ik_frame": "base_link",
            "left_ee_frame": "left_gripper_link",
            "right_ee_frame": "right_gripper_link",
            "trajectory_topic": "/left_arm_controller/joint_trajectory",
            "segment_duration": 10.0,
            "point_num": 50,
            "x_offset": 0.0,
            "y_offset": 0.0,
            "z_offset": -0.04,
            "roll_offset_deg": 0.0,
            "pitch_offset_deg": 0.0,
            "yaw_offset_deg": 0.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.ik_frame = str(self.get_parameter("ik_frame").value)
        if self.ik_frame != "base_link":
            raise ValueError("原 IK 使用 base_link，ik_frame 必须为 base_link。")
        self.left_ee_frame = str(self.get_parameter("left_ee_frame").value)
        if self.left_ee_frame != "left_gripper_link":
            raise ValueError("原 IK 使用 left_gripper_link，left_ee_frame 必须与其一致。")
        self.right_ee_frame = str(self.get_parameter("right_ee_frame").value)
        self.segment_duration = float(self.get_parameter("segment_duration").value)
        self.point_num = int(self.get_parameter("point_num").value)
        self.offset = np.array([float(self.get_parameter(f"{axis}_offset").value)
                                for axis in ("x", "y", "z")])
        self.rotation_offset_deg = np.array([
            float(self.get_parameter(f"{axis}_offset_deg").value)
            for axis in ("roll", "pitch", "yaw")
        ])
        if not np.isfinite(self.segment_duration) or self.segment_duration <= 0:
            raise ValueError("segment_duration 必须为正有限数。")
        if self.point_num < 2:
            raise ValueError("point_num 必须至少为 2。")
        if not np.isfinite(np.r_[self.offset, self.rotation_offset_deg]).all():
            raise ValueError("位姿偏移必须为有限数。")

        description_dir = get_package_share_directory("ymbot_d_description")
        self.urdf_path = os.path.join(description_dir, "urdf", "ymbot_d.urdf")
        self.srdf_path = os.path.join(description_dir, "srdf", "ymbot_d.srdf")
        urdf = ET.parse(self.urdf_path).getroot()
        self.left_limits = []
        for name in LEFT_JOINT_NAMES:
            limit = urdf.find(f"joint[@name='{name}']/limit")
            self.left_limits.append((float(limit.attrib["lower"]),
                                     float(limit.attrib["upper"])))
        self.data_lock = threading.Lock()
        self.full_joint_value = np.zeros(20, dtype=float)
        self.received_joint_names = set()
        self.full_state_ready = False
        self.last_joint_time = {}
        self.arm_ik = None
        self.collision_checker = None
        self.worker = None
        self.is_executing = False
        self.has_run = False
        self.stop_event = threading.Event()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.traj_pub = self.create_publisher(
            JointTrajectory, str(self.get_parameter("trajectory_topic").value), 10)
        self.create_subscription(JointState, "/joint_states", self.joint_state_cb, 50)
        self.old_terminal_settings = None
        if sys.stdin.isatty():
            self.old_terminal_settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
            self.create_timer(0.05, self.keyboard_timer_cb)
            self.get_logger().info(
                f"按 s 读取 {self.left_ee_frame} 当前位姿并执行一次偏移测试；按 q 退出。"
                f"轨迹时长 {self.segment_duration:.1f} s。")
        else:
            self.get_logger().warning("stdin 不是 TTY，无法按 s 触发；请在交互终端运行。")

    def joint_state_cb(self, msg):
        values = dict(zip(msg.name, msg.position))
        now = self.get_clock().now().nanoseconds
        with self.data_lock:
            for i, name in enumerate(JOINT_NAMES_LIST):
                if name in values and np.isfinite(values[name]):
                    self.full_joint_value[i] = float(values[name])
                    self.received_joint_names.add(name)
                    self.last_joint_time[name] = now
            self.full_state_ready = all(name in self.received_joint_names
                                        for name in JOINT_NAMES_LIST)

    def keyboard_timer_cb(self):
        readable, _, _ = select.select([sys.stdin], [], [], 0.0)
        if not readable:
            return
        key = sys.stdin.read(1).lower()
        if key == "q":
            self.stop_event.set()
            rclpy.shutdown()
        elif key == "s":
            if self.is_executing or self.has_run:
                self.get_logger().warning("正在执行或已经发布过一次轨迹；重新运行脚本后再测试。")
                return
            self.is_executing = True
            self.worker = threading.Thread(target=self.execute_once, daemon=True)
            self.worker.start()

    @staticmethod
    def offset_gripper_pose(initial, translation, rpy_deg):
        target = initial.copy()
        target[:3, 3] += translation
        target[:3, :3] = initial[:3, :3] @ Rotation.from_euler(
            "xyz", rpy_deg, degrees=True).as_matrix()
        return target

    def execute_once(self):
        try:
            with self.data_lock:
                if not self.full_state_ready:
                    raise RuntimeError("还没有收到完整的 20 轴 /joint_states。")
                now = self.get_clock().now().nanoseconds
                if any(now - self.last_joint_time[n] > 2_000_000_000
                       for n in JOINT_NAMES_LIST):
                    raise RuntimeError("部分关节状态超过 2 秒未更新，请检查 /joint_states。")
                full_start = self.full_joint_value.copy()
            if self.traj_pub.get_subscription_count() == 0:
                raise RuntimeError("轨迹话题没有订阅者，请先启动左臂控制器。")

            initial = self.lookup_frame_matrix(self.ik_frame, self.left_ee_frame)
            right_hold = self.lookup_frame_matrix(self.ik_frame, self.right_ee_frame)
            target = self.offset_gripper_pose(initial, self.offset, self.rotation_offset_deg)
            for label, matrix in (("初始夹爪", initial), ("目标夹爪", target)):
                self.get_logger().info(
                    f"{label} ({self.ik_frame}): xyz_m={matrix[:3, 3].tolist()}, "
                    f"quat_xyzw={Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()}")

            self.configure_ik_environment()
            # 在按 s 时初始化，使 IK 中锁定的躯干/颈部与本次起点一致。
            self.arm_ik = YmbotArmIKWaypointGripper(
                init_positions=full_start, Visualization=False)
            if self.collision_checker is not None:
                self.collision_checker.shutdown()
            self.collision_checker = CollisionChecker(
                node=self, urdf_path=self.urdf_path, srdf_path=self.srdf_path,
                init_positions=full_start, check_freq=30)

            q0 = full_start[:14].copy()
            if np.all(self.offset == 0.0) and np.all(self.rotation_offset_deg == 0.0):
                qf = q0.copy()
                self.get_logger().info("偏移全为零，保持原关节位置，不重新求解冗余 IK。")
            else:
                # 直接使用偏移后的 left_gripper_link 位姿作为 IK 目标。
                qf, _ = self.arm_ik.solve_ik(
                    target, right_hold, current_lr_arm_motor_q=q0)
                qf = np.asarray(qf, dtype=float).reshape(14)
                if not np.isfinite(qf).all():
                    raise RuntimeError("IK 结果包含 NaN 或 Inf。")
                qf[7:14] = q0[7:14]
            for i, (lower, upper) in enumerate(self.left_limits):
                if not lower - 1e-6 <= qf[i] <= upper + 1e-6:
                    raise RuntimeError(f"{LEFT_JOINT_NAMES[i]} 的 IK 结果超出 URDF 限位。")
            traj14 = self.interpolate_q14(q0, qf)
            self.check_traj14_collision(traj14, full_start[14:20], "夹爪偏移段")
            # 求解期间若机器人已移动，原起点轨迹不再适用。
            with self.data_lock:
                if np.max(np.abs(self.full_joint_value - full_start)) > 0.02:
                    raise RuntimeError("规划期间关节变化超过 0.02 rad，请保持机器人静止后重试。")
            if self.stop_event.is_set() or not rclpy.ok():
                return
            msg = self.traj14_to_left_msg(traj14)
            msg.header.stamp = self.get_clock().now().to_msg()
            self.traj_pub.publish(msg)
            self.has_run = True
            self.get_logger().info(
                f"轨迹已发布，时长 {self.segment_duration:.1f} s；仅发送左臂关节轨迹。")
            if not self.stop_event.wait(self.segment_duration + 0.2):
                self.get_logger().info("预设轨迹时间已到（未使用 action，不代表控制器反馈执行成功）。")
        except Exception as exc:
            self.get_logger().error(f"夹爪偏移测试失败: {type(exc).__name__}: {exc}")
        finally:
            self.is_executing = False

    def destroy_node(self):
        self.stop_event.set()
        if self.old_terminal_settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_terminal_settings)
        # 等待规划线程退出后才释放其使用的模型和节点。
        if self.worker is not None:
            self.worker.join()
        if self.collision_checker is not None:
            self.collision_checker.shutdown()
        return super().destroy_node()

    @staticmethod
    def configure_ik_environment():
        for name, value in IK_ENV.items():
            os.environ[name] = value

    @staticmethod
    def pose_to_matrix(pos, quat):
        transform = np.eye(4)
        transform[:3, :3] = Rotation.from_quat(quat).as_matrix()
        transform[:3, 3] = np.asarray(pos, dtype=float)
        return transform

    def lookup_frame_matrix(self, parent_frame, child_frame):
        transform = self.tf_buffer.lookup_transform(
            parent_frame,
            child_frame,
            Time(),
            timeout=Duration(seconds=0.2),
        )

        translation = transform.transform.translation
        rotation = transform.transform.rotation

        return self.pose_to_matrix(
            [
                translation.x,
                translation.y,
                translation.z,
            ],
            [
                rotation.x,
                rotation.y,
                rotation.z,
                rotation.w,
            ],
        )

    def interpolate_q14(self, q0, qf):
        q0 = np.asarray(q0, dtype=float).reshape(14)
        qf = np.asarray(qf, dtype=float).reshape(14)

        if self.point_num <= 1:
            return qf.reshape(1, 14)

        s = np.linspace(0.0, 1.0, self.point_num)
        blend = 3.0 * s**2 - 2.0 * s**3
        return q0[None, :] + blend[:, None] * (qf - q0)[None, :]

    def traj14_to_left_msg(self, traj14):
        traj14 = np.asarray(traj14, dtype=float)

        msg = JointTrajectory()
        msg.joint_names = LEFT_JOINT_NAMES

        point_num = traj14.shape[0]
        dt = (
            0.0
            if point_num <= 1
            else self.segment_duration / float(point_num - 1)
        )

        for i, q14 in enumerate(traj14):
            point = JointTrajectoryPoint()
            point.positions = [float(q) for q in q14[:7]]
            point.velocities = []
            point.accelerations = []
            point.effort = []
            point.time_from_start = Duration(seconds=float(i) * dt).to_msg()
            msg.points.append(point)

        return msg

    def check_traj14_collision(self, traj14, body_neck_q, segment_name):
        if self.collision_checker is None:
            raise RuntimeError("CollisionChecker 还没有初始化。")

        traj14 = np.asarray(traj14, dtype=float)
        body_neck_q = np.asarray(body_neck_q, dtype=float).reshape(6)

        for i, q14 in enumerate(traj14):
            q20 = np.concatenate([q14, body_neck_q])
            collision = self.collision_checker._perform_collision_check(q20)
            if not collision:
                continue

            collision_pairs = []
            collision_model = self.collision_checker.robot.collision_model
            collision_data = self.collision_checker.robot.collision_data

            for pair_index, pair in enumerate(collision_model.collisionPairs):
                result = collision_data.collisionResults[pair_index]
                if result.isCollision():
                    geom1 = collision_model.geometryObjects[pair.first].name
                    geom2 = collision_model.geometryObjects[pair.second].name
                    collision_pairs.append(f"{geom1} <-> {geom2}")

            pair_text = "; ".join(collision_pairs) if collision_pairs else "unknown pair"
            raise RuntimeError(
                f"{segment_name} 第 {i + 1}/{len(traj14)} 个插值点检测到碰撞: "
                f"{pair_text}"
            )

        self.get_logger().info(
            f"{segment_name} 碰撞检查通过，共检查 {len(traj14)} 个插值点。"
        )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LeftArmOffsetTest()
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
