import copy
import os
import select
import sys
import termios
import threading
import time
import tty

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Float32, Float32MultiArray

from ik_solver_pkg.robot_control.ymbot_collisionchecker import CollisionChecker
from ik_solver_pkg.robot_control.ymbot_ikf_waypoint_gripper import (
    YmbotArmIKWaypointGripper,
)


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


class AnydexLeftArmGraspOnce(Node):
    def __init__(self):
        super().__init__("anydex_left_arm_grasp_once")

        self.declare_parameter("pose_topic", "/anydexgrasp/two_finger_pose_base")
        self.declare_parameter("target_frame", "base_link")
        self.declare_parameter("grasp_frame", "anydex_two_finger_grasp_pose_rotated")
        self.declare_parameter("trajectory_topic", "/left_arm_controller/joint_trajectory")
        self.declare_parameter("segment_duration", 10.0)
        self.declare_parameter("point_num", 50)
        self.declare_parameter("lift_offset", 0.04)
        self.declare_parameter("lift_duration", 8.0)

        self.declare_parameter("x_offset", 0.0)
        self.declare_parameter("y_offset", 0.0)
        self.declare_parameter("z_offset", 0.0)
        
        
        self.declare_parameter("ik_frame", "base_link")
        self.declare_parameter("right_ee_frame", "right_gripper_link")

        self.ik_frame = str(self.get_parameter("ik_frame").value)
        self.right_ee_frame = str(self.get_parameter("right_ee_frame").value)

        self.pose_topic = self.get_parameter("pose_topic").value
        self.target_frame = self.get_parameter("target_frame").value
        self.grasp_frame = self.get_parameter("grasp_frame").value
        self.trajectory_topic = self.get_parameter("trajectory_topic").value
        self.segment_duration = float(self.get_parameter("segment_duration").value)
        self.point_num = int(self.get_parameter("point_num").value)
        self.lift_offset = float(self.get_parameter("lift_offset").value)
        self.lift_duration = float(self.get_parameter("lift_duration").value)

        self.declare_parameter(
            "gripper_width_topic",
            "/anydexgrasp/gripper_close_width",
        )
        self.declare_parameter(
            "hand_grasp_topic",
            "/hand_grasp",
        )

        # 90D 夹爪完全张开时的两指间距，单位为米
        self.declare_parameter(
            "left_gripper_max_opening_m",
            0.09,
        )

        # 额外闭合量。第一次测试建议设为 0
        self.declare_parameter(
            "grasp_closing_margin_m",
            0.0,
        )

        self.gripper_width_topic = str(
            self.get_parameter("gripper_width_topic").value
        )
        self.hand_grasp_topic = str(
            self.get_parameter("hand_grasp_topic").value
        )
        self.left_gripper_max_opening_m = float(
            self.get_parameter("left_gripper_max_opening_m").value
        )
        self.grasp_closing_margin_m = float(
            self.get_parameter("grasp_closing_margin_m").value
        )

        if self.left_gripper_max_opening_m <= 0.0:
            raise RuntimeError("left_gripper_max_opening_m 必须大于 0")

        if self.grasp_closing_margin_m < 0.0:
            raise RuntimeError("grasp_closing_margin_m 不能小于 0")

        self.offset = np.array([
            float(self.get_parameter("x_offset").value),
            float(self.get_parameter("y_offset").value),
            float(self.get_parameter("z_offset").value),
        ])

        self.latest_pose = None
        self.has_run = False
        self.is_executing = False
        self.task1_done = False
        self.has_run2 = False
        self.task1_grasp_pos = None
        self.task1_grasp_quat = None
        self.data_lock = threading.Lock()
        self.arm_ik = None
        self.collision_checker = None

        self.latest_gripper_width_m = None

        # execute_once() 工作线程等待，键盘回调收到 c 后解除等待
        self.gripper_confirm_event = threading.Event()
        self.awaiting_gripper_confirmation = False

        self.full_joint_value = np.zeros(20, dtype=float)
        self.received_joint_names = set()
        self.full_state_ready = False
        self.ik_initializing = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.traj_pub = self.create_publisher(
            JointTrajectory,
            self.trajectory_topic,
            10,
        )

        self.gripper_pub = self.create_publisher(
            Float32MultiArray,
            self.hand_grasp_topic,
            10,
        )

        self.create_subscription(PoseStamped, self.pose_topic, self.pose_cb, 10)
        self.create_subscription(JointState, "/joint_states", self.joint_state_cb, 50)
        self.create_subscription(
            Float32,
            self.gripper_width_topic,
            self.gripper_width_cb,
            10,
        )

        self.old_terminal_settings = None
        if sys.stdin.isatty():
            self.old_terminal_settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
            self.create_timer(0.05, self.keyboard_timer_cb)
            self.get_logger().info(
                "按 s 执行一次左臂抓取；"
                "两段轨迹完成后按 c 确认闭合夹爪；"
                "按 q 退出。"
            )
        else:
            self.get_logger().warn("当前 stdin 不是 TTY，无法按键触发。")

    def destroy_node(self):
        if self.old_terminal_settings is not None:
            termios.tcsetattr(
                sys.stdin,
                termios.TCSADRAIN,
                self.old_terminal_settings,
            )

        if self.collision_checker is not None:
            self.collision_checker.shutdown()

        return super().destroy_node()


    def gripper_width_cb(self, msg):
        width_m = float(msg.data)

        if not np.isfinite(width_m):
            self.get_logger().warn("收到的夹爪宽度不是有限数。")
            return

        if width_m < 0.0:
            self.get_logger().warn(
                f"收到负的夹爪宽度: {width_m:.6f} m"
            )
            return

        with self.data_lock:
            self.latest_gripper_width_m = width_m


    def width_to_left_grasp_value(self, width_m):
        max_opening = self.left_gripper_max_opening_m

        if width_m > max_opening:
            raise RuntimeError(
                f"目标夹爪宽度 {width_m:.6f} m 超过 "
                f"90D 最大开口 {max_opening:.6f} m"
            )

        # margin > 0 时，最终开口比 AnyDex 给出的宽度稍小，
        # 可以产生一定夹持力。
        target_opening = max(
            width_m - self.grasp_closing_margin_m,
            0.0,
        )

        grasp_value = 1.0 - target_opening / max_opening

        # 避免浮点误差导致超出夹爪接受范围。
        return min(max(grasp_value, 0.0), 1.0)

    def pose_cb(self, msg):
        with self.data_lock:
            self.latest_pose = msg


    @staticmethod
    def configure_ik_environment():
        for name, value in IK_ENV.items():
            os.environ[name] = value


    def joint_state_cb(self, msg):
        name_to_pos = dict(zip(msg.name, msg.position))
        init_positions = None

        with self.data_lock:
            # 把收到的关节状态按固定的20轴顺序保存。
            for i, name in enumerate(JOINT_NAMES_LIST):
                if name in name_to_pos:
                    self.full_joint_value[i] = float(name_to_pos[name])
                    self.received_joint_names.add(name)

            # 必须收齐左右臂、Body和Neck共20个关节。
            self.full_state_ready = all(
                name in self.received_joint_names
                for name in JOINT_NAMES_LIST
            )

            # IK和碰撞检测只初始化一次。
            if (
                self.full_state_ready
                and self.arm_ik is None
                and not self.ik_initializing
            ):
                self.ik_initializing = True
                init_positions = self.full_joint_value.copy()

        if init_positions is None:
            return

        try:
            self.configure_ik_environment()

            arm_ik = YmbotArmIKWaypointGripper(
                init_positions=init_positions,
                Visualization=False,
            )

            description_dir = get_package_share_directory(
                "ymbot_d_description"
            )

            urdf_path = os.path.join(
                description_dir,
                "urdf",
                "ymbot_d.urdf",
            )
            srdf_path = os.path.join(
                description_dir,
                "srdf",
                "ymbot_d.srdf",
            )

            collision_checker = CollisionChecker(
                node=self,
                urdf_path=urdf_path,
                srdf_path=srdf_path,
                init_positions=init_positions,
                check_freq=30,
            )

            with self.data_lock:
                self.arm_ik = arm_ik
                self.collision_checker = collision_checker

            self.get_logger().info(
                "YmbotArmIKWaypointGripper 和 CollisionChecker 初始化完成。"
            )

        except Exception as exc:
            with self.data_lock:
                self.ik_initializing = False

            self.get_logger().exception(
                f"初始化 IK/碰撞检测失败: {exc}"
            )

    def keyboard_timer_cb(self):
        readable, _, _ = select.select([sys.stdin], [], [], 0.0)
        if not readable:
            return

        key = sys.stdin.read(1).lower()

        if key == "s":
            if self.has_run:
                self.get_logger().warn("已经执行过一次，不再重复执行。")
                return

            if self.is_executing:
                self.get_logger().warn("正在执行中。")
                return

            threading.Thread(
                target=self.execute_once,
                daemon=True,
            ).start()

        elif key == "c":
            with self.data_lock:
                awaiting_confirmation = (
                    self.awaiting_gripper_confirmation
                )

            if not awaiting_confirmation:
                self.get_logger().warn(
                    "当前还没有等待夹爪闭合确认，忽略 c。"
                )
                return

            self.get_logger().info("已收到 c，执行左夹爪闭合。")
            self.gripper_confirm_event.set()

        elif key == "e":
            if self.is_executing:
                self.get_logger().warn("正在执行中。")
                return

            if not self.task1_done:
                self.get_logger().warn("Task1 尚未完成，不能执行 Task2。")
                return

            if self.has_run2:
                self.get_logger().warn("Task2 已经执行过，不再重复执行。")
                return

            self.has_run2 = True
            threading.Thread(
                target=self.execute_task2,
                daemon=True,
            ).start()

        elif key == "q":
            # 如果工作线程正在等待 c，让它退出等待。
            self.gripper_confirm_event.set()
            rclpy.shutdown()

    def get_rotated_grasp_pose(self):
        """读取抓取坐标系相对于 IK base_link 的位姿。"""
        transform = self.tf_buffer.lookup_transform(
            self.ik_frame,
            self.grasp_frame,
            Time(),
            timeout=Duration(seconds=0.2),
        )

        translation = transform.transform.translation
        rotation = transform.transform.rotation

        position = np.array([
            translation.x,
            translation.y,
            translation.z,
        ])

        quaternion = [
            rotation.x,
            rotation.y,
            rotation.z,
            rotation.w,
        ]

        return position, quaternion
    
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

    def plan_left_segment(
        self,
        full_start,
        gripper_pos,
        gripper_quat,
        right_hold_target,
        segment_name,
    ):
        if self.arm_ik is None:
            raise RuntimeError("YmbotArmIKWaypointGripper 还没有初始化。")
        if self.collision_checker is None:
            raise RuntimeError("CollisionChecker 还没有初始化。")

        full_start = np.asarray(full_start, dtype=float).reshape(20)
        q0 = full_start[:14].copy()

        # 新求解器直接以 left_gripper_link 为末端，不再补偿 0.205 m。
        left_target = self.pose_to_matrix(gripper_pos, gripper_quat)

        qf, _ = self.arm_ik.solve_ik(
            left_target,
            right_hold_target,
            current_lr_arm_motor_q=q0,
        )

        qf = np.asarray(qf, dtype=float).reshape(14)
        if not np.isfinite(qf).all():
            raise RuntimeError("IK 结果包含 NaN 或 Inf。")

        # 本节点只发布左臂，规划和碰撞检测中的右臂必须保持当前值。
        qf[7:14] = q0[7:14]

        traj14 = self.interpolate_q14(q0, qf)
        self.check_traj14_collision(
            traj14,
            full_start[14:20],
            segment_name,
        )

        return self.traj14_to_left_msg(traj14), qf

    def execute_once(self):
        try:
            with self.data_lock:
                pose_msg = copy.deepcopy(self.latest_pose)
                full_start = (
                    self.full_joint_value.copy()
                    if self.full_state_ready
                    else None
                )
                gripper_width_m = self.latest_gripper_width_m

            if pose_msg is None:
                self.get_logger().error(f"还没有收到抓取位置: {self.pose_topic}")
                return

            if full_start is None:
                self.get_logger().error("还没有收到完整的 20 轴 /joint_states。")
                return

            if self.arm_ik is None or self.collision_checker is None:
                self.get_logger().error("IK 或碰撞检测还没有初始化完成。")
                return

            if gripper_width_m is None:
                self.get_logger().error(
                    "还没有收到夹爪闭合宽度: "
                    f"{self.gripper_width_topic}"
                )
                return

            left_grasp_value = round(
                self.width_to_left_grasp_value(gripper_width_m),
                2,
            )

            self.get_logger().info(
                "本次抓取宽度已锁定: "
                f"width={gripper_width_m:.6f} m, "
                f"left_grasp_value={left_grasp_value:.2f}"
            )

            if pose_msg.header.frame_id != self.target_frame:
                self.get_logger().warn(
                    f"抓取位姿 frame_id={pose_msg.header.frame_id}, 期望 {self.target_frame}"
                )

            self.is_executing = True
            self.has_run = True

            # 从 TF 树读取 base_link 下的 gripper 抓取目标。
            target_pos, target_quat = self.get_rotated_grasp_pose()

            # 位置补偿直接在base_link坐标系下叠加。
            target_pos = target_pos + self.offset

            with self.data_lock:
                self.task1_grasp_pos = target_pos.copy()
                self.task1_grasp_quat = np.asarray(target_quat, dtype=float).copy()

            # 沿 gripper 目标自身的局部 +Z 轴后退 6 cm。
            waypoint_offset_base = Rotation.from_quat(target_quat).apply(
                np.array([0.0, 0.0, 0.15])
            )
            waypoint_pos = target_pos + waypoint_offset_base

            self.get_logger().info(
                "规划左臂到路径点: "
                f"pos=[{waypoint_pos[0]:.6f}, {waypoint_pos[1]:.6f}, {waypoint_pos[2]:.6f}], "
                f"quat_xyzw=[{target_quat[0]:.6f}, {target_quat[1]:.6f}, "
                f"{target_quat[2]:.6f}, {target_quat[3]:.6f}]"
            )

            # 新求解器是双臂求解器；右臂 gripper 保持当前位姿。
            right_hold_target = self.lookup_frame_matrix(
                self.ik_frame,
                self.right_ee_frame,
            )

            waypoint_traj_msg, _ = self.plan_left_segment(
                full_start,
                waypoint_pos,
                target_quat,
                right_hold_target,
                "路径点段",
            )

            waypoint_traj_msg.header.stamp = self.get_clock().now().to_msg()
            self.traj_pub.publish(waypoint_traj_msg)

            self.get_logger().info("路径点轨迹已发布。")

            # 等待第一段轨迹执行完成，再发布路径点到最终抓取点的轨迹。
            time.sleep(self.segment_duration + 0.2)

            # 第二段从当前实测的完整关节状态开始。
            with self.data_lock:
                second_start = self.full_joint_value.copy()

            self.get_logger().info(
                "规划左臂从路径点到最终抓取点: "
                f"pos=[{target_pos[0]:.6f}, {target_pos[1]:.6f}, {target_pos[2]:.6f}], "
                f"quat_xyzw=[{target_quat[0]:.6f}, {target_quat[1]:.6f}, "
                f"{target_quat[2]:.6f}, {target_quat[3]:.6f}]"
            )

            right_hold_target = self.lookup_frame_matrix(
                self.ik_frame,
                self.right_ee_frame,
            )

            grasp_traj_msg, _ = self.plan_left_segment(
                second_start,
                target_pos,
                target_quat,
                right_hold_target,
                "最终抓取段",
            )

            grasp_traj_msg.header.stamp = self.get_clock().now().to_msg()
            self.traj_pub.publish(grasp_traj_msg)

            self.get_logger().info("最终抓取轨迹已发布。")

            # 当前节点没有使用 FollowJointTrajectory action，
            # 因此这里仍然按照 segment_duration 等待第二段轨迹执行结束。
            time.sleep(self.segment_duration + 0.2)

            gripper_command = Float32MultiArray()
            gripper_command.data = [
                float(left_grasp_value),
                0.0,
            ]

            # 必须先 clear，再进入等待状态，避免使用之前残留的 c。
            self.gripper_confirm_event.clear()

            with self.data_lock:
                self.awaiting_gripper_confirmation = True

            self.get_logger().warn(
                "\n两段左臂轨迹已执行完毕，准备发布夹爪命令：\n"
                "ros2 topic pub --once "
                f"{self.hand_grasp_topic} "
                "std_msgs/msg/Float32MultiArray "
                f"\"{{data: [{left_grasp_value:.2f}, 0.0]}}\"\n"
                f"AnyDex width={gripper_width_m:.6f} m，"
                f"最大开口={self.left_gripper_max_opening_m:.6f} m。\n"
                "请确认机械臂和夹爪状态，确认无误后按 c 执行；"
                "按 q 退出。"
            )

            # 这里只阻塞 execute_once 工作线程。
            # ROS 主线程仍然在 spin，所以还能继续接收键盘 c。
            self.gripper_confirm_event.wait()

            with self.data_lock:
                self.awaiting_gripper_confirmation = False

            if not rclpy.ok():
                return

            self.gripper_pub.publish(gripper_command)

            self.get_logger().info(
                "左夹爪闭合指令已发布: "
                f"data=[{left_grasp_value:.2f}, 0.0]"
            )

            self.task1_done = True

        except TransformException as exc:
            self.get_logger().error(
                f"读取抓取或右臂末端 TF 失败，"
                f"target={self.ik_frame}, "
                f"grasp={self.grasp_frame}: {exc}"
            )
        except Exception as exc:
            self.get_logger().exception(f"左臂抓取规划失败: {exc}")
        finally:
            with self.data_lock:
                self.awaiting_gripper_confirmation = False

            self.is_executing = False

    def execute_task2(self):
        try:
            with self.data_lock:
                full_start = (
                    self.full_joint_value.copy()
                    if self.full_state_ready
                    else None
                )
                grasp_pos = (
                    self.task1_grasp_pos.copy()
                    if self.task1_grasp_pos is not None
                    else None
                )
                grasp_quat = (
                    self.task1_grasp_quat.copy()
                    if self.task1_grasp_quat is not None
                    else None
                )

            if full_start is None:
                self.get_logger().error("还没有收到完整的 20 轴 /joint_states。")
                return

            if grasp_pos is None or grasp_quat is None:
                self.get_logger().error("没有保存 Task1 最终抓取位置。")
                return

            if self.arm_ik is None or self.collision_checker is None:
                self.get_logger().error("IK 或碰撞检测还没有初始化完成。")
                return

            self.is_executing = True

            lift_pos = grasp_pos + np.array([0.0, 0.0, self.lift_offset])
            lift_quat = grasp_quat.copy()

            self.get_logger().info(
                "规划 Task2 抬升段: "
                f"pos=[{lift_pos[0]:.6f}, {lift_pos[1]:.6f}, {lift_pos[2]:.6f}], "
                f"quat_xyzw=[{lift_quat[0]:.6f}, {lift_quat[1]:.6f}, "
                f"{lift_quat[2]:.6f}, {lift_quat[3]:.6f}]"
            )

            right_hold_target = self.lookup_frame_matrix(
                self.ik_frame,
                self.right_ee_frame,
            )

            original_segment_duration = self.segment_duration
            self.segment_duration = self.lift_duration
            try:
                lift_traj_msg, _ = self.plan_left_segment(
                    full_start,
                    lift_pos,
                    lift_quat,
                    right_hold_target,
                    "Task2 抬升段",
                )
            finally:
                self.segment_duration = original_segment_duration

            lift_traj_msg.header.stamp = self.get_clock().now().to_msg()
            self.traj_pub.publish(lift_traj_msg)

            self.get_logger().info("Task2 抬升轨迹已发布。")

            time.sleep(self.lift_duration + 0.2)

            self.get_logger().info("Task2 抬升完成。")

        except TransformException as exc:
            self.get_logger().error(f"Task2 读取 TF 失败: {exc}")
        except Exception as exc:
            self.get_logger().exception(f"Task2 抬升规划失败: {exc}")
        finally:
            self.is_executing = False



def main(args=None):
    rclpy.init(args=args)
    node = AnydexLeftArmGraspOnce()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
