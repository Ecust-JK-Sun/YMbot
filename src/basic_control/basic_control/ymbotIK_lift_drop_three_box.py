import copy
import select
import sys
import termios
import threading
import time
import math
import os
import pinocchio as pin
import tty
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from scipy.spatial.transform import Rotation
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
# 碰撞检测
from ament_index_python.packages import get_package_share_directory
from ik_solver_pkg.robot_control.ymbot_collisionchecker import CollisionChecker

from ik_solver_pkg.robot_control.ymbot_ikf_waypoint import YmbotArmIKWaypoint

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

EXECUTE_MOTION = True  # 第一次先 False，只规划不发布；确认正常后改 True

IK_ENV = {
    "YMBOT_IK_ENABLE_AXIS_TR": "0",
    "YMBOT_IK_TRANSLATION_WEIGHT": "500.0",
    "YMBOT_IK_ROTATION_WEIGHT": "5.0",
    "YMBOT_IK_REGULARIZATION_WEIGHT": "0.002",
    "YMBOT_IK_SMOOTH_WEIGHT": "0.0",
    "YMBOT_IK_IPOPT_MAX_ITER": "150",
}

MAX_IK_POSITION_ERROR_M = 0.01
MAX_IK_ROTATION_ERROR_DEG = 5.0
MAX_JOINT_DELTA_RAD = 0.8
MAX_JOINT_SPEED_RAD_S = 1.0


class DualArmGraspTaskOnce(Node):
    def __init__(self) -> None:
        super().__init__("dual_arm_grasp_task_once")

        # 调参部分
        self.declare_parameter("segment_duration", 10.0)   # 每个路点段运动时间，单位 s
        self.declare_parameter("segment_duration2", 10.0)   # 每个路点段运动时间，单位 s
        self.declare_parameter("point_num", 50)           # 每段轨迹插值点数
        
        
        ## box1 视觉识别补偿
        self.declare_parameter("x_offset", -0.16) # -0.24, 0.0, -0.15
        self.declare_parameter("y_offset",-0.00)
        self.declare_parameter("left_z_offset", 0.05)
        self.declare_parameter("right_z_offset", 0.05)
        ## box1 抓起任务路点偏移
        self.declare_parameter("side_offset", 0.12)       # 旁边偏移，单位 m
        self.declare_parameter("side_offset2", -0.005)     # 旁边偏移，单位 m  （0.005）
        self.declare_parameter("lift_offset", 0.14)       # 第三个点向上偏移，单位 m
        self.declare_parameter("lift_x_offset", 0.05)      # 第三个点 X 方向偏移，单位 m
        ## box1 放下任务路点偏移
        self.declare_parameter("side_offset3", 0.03)     # 往两侧多打开一点
        
        ## box2 视觉识别补偿
        self.declare_parameter("box2_x_offset", -0.20)
        self.declare_parameter("box2_y_offset",-0.00)
        self.declare_parameter("box2_left_z_offset", -0.03)
        self.declare_parameter("box2_right_z_offset", -0.00)
        ## box2 抓起任务路点偏移
        self.declare_parameter("box2_side_offset", 0.12)
        self.declare_parameter("box2_side_offset2", -0.005)
        self.declare_parameter("box2_lift_offset", 0.10)
        self.declare_parameter("box2_lift_x_offset", 0.0)
        ## box2 放下任务路点偏移
        self.declare_parameter("box2_side_offset3", 0.03)
        
        ## box3 视觉识别补偿
        self.declare_parameter("box3_x_offset", -0.14)
        self.declare_parameter("box3_y_offset",-0.00)
        self.declare_parameter("box3_left_z_offset", -0.03)
        self.declare_parameter("box3_right_z_offset", -0.00)
        ## box3 抓起任务路点偏移
        self.declare_parameter("box3_side_offset", 0.10)
        self.declare_parameter("box3_side_offset2", -0.007)
        self.declare_parameter("box3_lift_offset", 0.14)
        self.declare_parameter("box3_lift_x_offset", 0.065)
        ## box3 放下任务路点偏移
        self.declare_parameter("box3_side_offset3", 0.03)
        

        self.declare_parameter("settle_time", 3.0)        # 每段发布后额外等待时间，单位 s

        self.segment_duration = float(self.get_parameter("segment_duration").value)
        self.segment_duration2 = float(self.get_parameter("segment_duration2").value)
        self.point_num = int(self.get_parameter("point_num").value)
        self.x_offset = float(self.get_parameter("x_offset").value)
        self.y_offset = float(self.get_parameter("y_offset").value)
        self.left_z_offset = float(self.get_parameter("left_z_offset").value)
        self.right_z_offset = float(self.get_parameter("right_z_offset").value)
        self.side_offset = float(self.get_parameter("side_offset").value)
        self.side_offset2 = float(self.get_parameter("side_offset2").value)
        self.lift_offset = float(self.get_parameter("lift_offset").value)
        self.lift_x_offset = float(self.get_parameter("lift_x_offset").value)
        self.side_offset3 = float(self.get_parameter("side_offset3").value)
        self.box2_x_offset = float(self.get_parameter("box2_x_offset").value)
        self.box2_y_offset = float(self.get_parameter("box2_y_offset").value)
        self.box2_left_z_offset = float(self.get_parameter("box2_left_z_offset").value)
        self.box2_right_z_offset = float(self.get_parameter("box2_right_z_offset").value)
        self.box2_side_offset = float(self.get_parameter("box2_side_offset").value)
        self.box2_side_offset2 = float(self.get_parameter("box2_side_offset2").value)
        self.box2_lift_offset = float(self.get_parameter("box2_lift_offset").value)
        self.box2_lift_x_offset = float(self.get_parameter("box2_lift_x_offset").value)
        self.box2_side_offset3 = float(self.get_parameter("box2_side_offset3").value)
        self.box3_x_offset = float(self.get_parameter("box3_x_offset").value)
        self.box3_y_offset = float(self.get_parameter("box3_y_offset").value)
        self.box3_left_z_offset = float(self.get_parameter("box3_left_z_offset").value)
        self.box3_right_z_offset = float(self.get_parameter("box3_right_z_offset").value)
        self.box3_side_offset = float(self.get_parameter("box3_side_offset").value)
        self.box3_side_offset2 = float(self.get_parameter("box3_side_offset2").value)
        self.box3_lift_offset = float(self.get_parameter("box3_lift_offset").value)
        self.box3_lift_x_offset = float(self.get_parameter("box3_lift_x_offset").value)
        self.box3_side_offset3 = float(self.get_parameter("box3_side_offset3").value)
        self.settle_time = float(self.get_parameter("settle_time").value)

        self.declare_parameter("pose_timeout", 1.0)
        self.pose_timeout = float(self.get_parameter("pose_timeout").value)

        self.box_poses: Dict[str, Dict[str, Optional[PoseStamped]]] = {
            "box1": {"left": None, "right": None},
            "box2": {"left": None, "right": None},
            "box3": {"left": None, "right": None},
        }
        self.box_pose_times = {
            "box1": {"left": None, "right": None},
            "box2": {"left": None, "right": None},
            "box3": {"left": None, "right": None},
        }

        self.active_box_name: Optional[str] = None
        self.active_left_pose: Optional[PoseStamped] = None
        self.active_right_pose: Optional[PoseStamped] = None
        self.left_joint_value: Optional[List[float]] = None
        self.right_joint_value: Optional[List[float]] = None

        # execute_task 只允许启动一次；
        # execute_task 完整完成后，才允许按 e 启动 execute_task2；
        # execute_task2 启动/完成后，不再执行任何任务。
        self.has_run = False
        self.task1_done = False
        self.has_run2 = False
        self.task2_done = False
        self.is_executing = False

        self.data_lock = threading.Lock()

        self.arm_ik = None
        self.collision_checker = None
        self.full_joint_value = np.zeros(len(JOINT_NAMES_LIST), dtype=float)

        self.left_traj_pub = self.create_publisher(
            JointTrajectory,
            "/left_arm_controller/joint_trajectory",
            10,
        )
        self.right_traj_pub = self.create_publisher(
            JointTrajectory,
            "/right_arm_controller/joint_trajectory",
            10,
        )

        self.pose_subscriptions = []
        for box_name in ("box1", "box2", "box3"):
            for side in ("left", "right"):
                topic = f"/{box_name}_{side}_grasp/stable_pose"
                self.pose_subscriptions.append(
                    self.create_subscription(
                        PoseStamped,
                        topic,
                        self.make_box_pose_cb(box_name, side),
                        10,
                    )
                )
                self.get_logger().info(f"订阅抓取位姿: {topic}")
        self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_state_cb,
            50,
        )

        self.old_terminal_settings = None
        if sys.stdin.isatty():
            self.old_terminal_settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
            self.keyboard_timer = self.create_timer(0.05, self.keyboard_timer_cb)
            self.get_logger().info(
                "按 s 启动 execute_task；execute_task 完成后按 e 启动 execute_task2；"
                "execute_task2 完成后不再执行任务。按 q 退出。"
            )
        else:
            self.get_logger().warn("当前 stdin 不是 TTY，无法读取键盘。请在终端中运行本节点。")

    def destroy_node(self) -> bool:
        if self.old_terminal_settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_terminal_settings)

        if self.collision_checker is not None:
            self.collision_checker.shutdown()

        return super().destroy_node()

    @staticmethod
    def configure_ik_environment() -> None:
        for name, value in IK_ENV.items():
            os.environ[name] = value

    def make_box_pose_cb(self, box_name: str, side: str):
        def cb(msg: PoseStamped) -> None:
            with self.data_lock:
                self.box_poses[box_name][side] = msg
                self.box_pose_times[box_name][side] = self.get_clock().now().nanoseconds / 1e9

        return cb

    def select_available_box_locked(self):
        now_s = self.get_clock().now().nanoseconds / 1e9
        candidates = []

        for box_name in ("box1", "box2", "box3"):
            left_pose = self.box_poses[box_name]["left"]
            right_pose = self.box_poses[box_name]["right"]
            left_time = self.box_pose_times[box_name]["left"]
            right_time = self.box_pose_times[box_name]["right"]

            if left_pose is None or right_pose is None:
                continue
            if left_time is None or right_time is None:
                continue

            age = max(now_s - left_time, now_s - right_time)
            if age > self.pose_timeout:
                continue

            newest_time = max(left_time, right_time)
            candidates.append(
                (
                    newest_time,
                    box_name,
                    copy.deepcopy(left_pose),
                    copy.deepcopy(right_pose),
                )
            )

        if not candidates:
            return None, None, None

        for _, box_name, left_pose, right_pose in candidates:
            if box_name == self.active_box_name:
                return box_name, left_pose, right_pose

        candidates.sort(key=lambda item: item[0], reverse=True)
        _, box_name, left_pose, right_pose = candidates[0]
        return box_name, left_pose, right_pose

    def joint_state_cb(self, msg: JointState) -> None:
        name_to_pos = dict(zip(msg.name, msg.position))

        left_ok = all(name in name_to_pos for name in LEFT_JOINT_NAMES)
        right_ok = all(name in name_to_pos for name in RIGHT_JOINT_NAMES)
        init_positions = None

        with self.data_lock:
            for i, name in enumerate(JOINT_NAMES_LIST):
                if name in name_to_pos:
                    self.full_joint_value[i] = float(name_to_pos[name])

            if left_ok:
                self.left_joint_value = [float(name_to_pos[name]) for name in LEFT_JOINT_NAMES]
            if right_ok:
                self.right_joint_value = [float(name_to_pos[name]) for name in RIGHT_JOINT_NAMES]

            if left_ok and right_ok and self.arm_ik is None:
                init_positions = self.full_joint_value.copy()

        if init_positions is not None:
            self.configure_ik_environment()
            self.get_logger().info("初始化 Ymbot_ArmIK，Body/Neck 使用当前 full_joint_value 锁定。")
            self.arm_ik = YmbotArmIKWaypoint(
                init_positions=init_positions,
                Visualization=False,
            )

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
            self.get_logger().info("CollisionChecker 初始化完成。")

    def keyboard_timer_cb(self) -> None:
        readable, _, _ = select.select([sys.stdin], [], [], 0.0)
        if not readable:
            return

        key = sys.stdin.read(1).lower()

        if key == "s":
            if self.is_executing:
                self.get_logger().warn("当前有任务正在执行中，请等待任务完成。")
                return

            if self.task2_done or self.has_run2:
                self.get_logger().warn("execute_task2 已经执行过，所有任务已结束，不再执行任何任务。")
                return

            if self.has_run:
                if self.task1_done:
                    self.get_logger().warn("execute_task 已经完成，请按 e 执行 execute_task2。")
                else:
                    self.get_logger().warn("execute_task 已经启动过但未完整完成，请检查状态；不会再次启动。")
                return

            self.is_executing = True
            threading.Thread(target=self.execute_task, daemon=True).start()

        elif key == "e":
            if self.is_executing:
                self.get_logger().warn("当前有任务正在执行中，请等待任务完成。")
                return

            if self.task2_done or self.has_run2:
                self.get_logger().warn("execute_task2 已经执行过，所有任务已结束，不再执行任何任务。")
                return

            if not self.has_run:
                self.get_logger().warn("请先按 s 执行 execute_task，等待其完成后再按 e。")
                return

            if not self.task1_done:
                self.get_logger().warn("execute_task 尚未完整完成，暂时不能执行 execute_task2。")
                return

            self.is_executing = True
            threading.Thread(target=self.execute_task2, daemon=True).start()

        elif key == "q":
            self.get_logger().info("收到退出按键 q，关闭节点。")
            rclpy.shutdown()

    @staticmethod
    def pose_to_numpy(msg: PoseStamped) -> Tuple[np.ndarray, np.ndarray]:
        pos = np.array(
            [
                msg.pose.position.x,
                msg.pose.position.y,
                msg.pose.position.z,
            ],
            dtype=float,
        )
        quat = np.array(
            [
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ],
            dtype=float,
        )
        return pos, quat

    @staticmethod
    def pose_to_matrix(pos: np.ndarray, quat: np.ndarray) -> np.ndarray:
        transform = np.eye(4)
        transform[:3, :3] = Rotation.from_quat(quat).as_matrix()
        transform[:3, 3] = pos
        return transform

    @staticmethod
    def sec_to_duration_msg(t: float) -> Duration:
        duration_msg = Duration()
        duration_msg.sec = int(t)
        duration_msg.nanosec = int((t - int(t)) * 1e9)
        return duration_msg

    def interpolate_q14(
        self,
        q0: np.ndarray,
        qf: np.ndarray,
        point_num: int,
    ) -> np.ndarray:
        q0 = np.asarray(q0, dtype=float).reshape(14)
        qf = np.asarray(qf, dtype=float).reshape(14)

        if point_num <= 1:
            return qf.reshape(1, 14)

        s = np.linspace(0.0, 1.0, point_num)
        blend = 3.0 * s * s - 2.0 * s * s * s
        return q0[None, :] + blend[:, None] * (qf - q0)[None, :]
    
    def check_traj14_collision(self, traj14: np.ndarray, segment_name: str) -> None:
        if self.collision_checker is None:
            raise RuntimeError("CollisionChecker 还没有初始化，请等待 /joint_states。")

        with self.data_lock:
            body_neck_q = self.full_joint_value[14:20].copy()

        for i, q14 in enumerate(traj14):
            q20 = np.concatenate(
                [
                    np.asarray(q14, dtype=float).reshape(14),
                    body_neck_q,
                ]
            )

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
                f"{segment_name} 第 {i + 1}/{len(traj14)} 个插值点检测到碰撞: {pair_text}"
            )

        self.get_logger().info(
            f"{segment_name} 碰撞检查通过，共检查 {len(traj14)} 个插值点。"
        )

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

    def plan_dual_arm_segment(
        self,
        current_left_joint,
        current_right_joint,
        left_pos,
        left_quat,
        right_pos,
        right_quat,
        segment_duration,
        segment_name,
    ) -> Tuple[JointTrajectory, JointTrajectory]:
        if self.arm_ik is None:
            raise RuntimeError("Ymbot_ArmIK 还没有初始化，请等待 /joint_states。")

        q0 = np.array(list(current_left_joint) + list(current_right_joint), dtype=float)
        left_target = self.pose_to_matrix(
            np.asarray(left_pos, dtype=float),
            np.asarray(left_quat, dtype=float),
        )
        right_target = self.pose_to_matrix(
            np.asarray(right_pos, dtype=float),
            np.asarray(right_quat, dtype=float),
        )

        qf, _ = self.arm_ik.solve_ik(
            left_target,
            right_target,
            current_lr_arm_motor_q=q0,
        )

        traj14 = self.interpolate_q14(q0, qf, self.point_num)
        self.check_traj14_collision(traj14, segment_name)
        return self.traj14_to_joint_trajectory_msgs(traj14, segment_duration)
    def execute_task(self) -> None:
        try:
            with self.data_lock:
                box_name, left_pose, right_pose = self.select_available_box_locked()
                left_start = copy.deepcopy(self.left_joint_value)
                right_start = copy.deepcopy(self.right_joint_value)

                if box_name is not None:
                    self.active_box_name = box_name
                    self.active_left_pose = copy.deepcopy(left_pose)
                    self.active_right_pose = copy.deepcopy(right_pose)

            if left_pose is None or right_pose is None:
                self.get_logger().error(
                    "没有找到可用箱子：需要 box1/box2/box3 的 left/right stable_pose 都有新消息。"
                )
                return

            self.get_logger().info(f"本次抓取选择: {box_name}")

            if left_start is None or right_start is None:
                self.get_logger().error(
                    "还没有收到双臂当前关节角：需要 /joint_states 中包含左右臂 7 个关节名。"
                )
                return

            self.has_run = True

            left_target_pos, left_target_quat = self.pose_to_numpy(left_pose)
            right_target_pos, right_target_quat = self.pose_to_numpy(right_pose)

            if box_name == "box2":
                x_offset = self.box2_x_offset
                y_offset = self.box2_y_offset
                left_z_offset = self.box2_left_z_offset
                right_z_offset = self.box2_right_z_offset
                side_offset = self.box2_side_offset
                side_offset2 = self.box2_side_offset2
                lift_offset = self.box2_lift_offset
                lift_x_offset = self.box2_lift_x_offset

            elif box_name == "box3":
                x_offset = self.box3_x_offset
                y_offset = self.box3_y_offset
                left_z_offset = self.box3_left_z_offset
                right_z_offset = self.box3_right_z_offset
                side_offset = self.box3_side_offset
                side_offset2 = self.box3_side_offset2
                lift_offset = self.box3_lift_offset
                lift_x_offset = self.box3_lift_x_offset

            else:
                x_offset = self.x_offset
                y_offset = self.y_offset
                left_z_offset = self.left_z_offset
                right_z_offset = self.right_z_offset
                side_offset = self.side_offset
                side_offset2 = self.side_offset2
                lift_offset = self.lift_offset
                lift_x_offset = self.lift_x_offset

            
            # 初始补偿
            left_target_pos = left_target_pos + np.array([x_offset, y_offset, left_z_offset])
            right_target_pos = right_target_pos + np.array([x_offset, y_offset, right_z_offset])

            # 坐标轴定义：X 正方向向前，Y 正方向向左，Z 正方向向上。
            # 第一点：左手到目标左边 side_offset，即 +Y；右手到目标右边 side_offset，即 -Y。
            left_wp1 = left_target_pos + np.array([0.0, +side_offset, 0.0])
            right_wp1 = right_target_pos + np.array([0.0, -side_offset, 0.0])

            # 第二点：靠近目标位姿，保留很小的侧向偏移。
            left_wp2 = left_target_pos + np.array([0.0, +side_offset2, 0.0])
            right_wp2 = right_target_pos + np.array([0.0, -side_offset2, 0.0])

            # 第三点：从目标位姿向上 lift_offset，即 +Z。
            left_wp3 = left_target_pos + np.array([+lift_x_offset, 0.0, +lift_offset])
            right_wp3 = right_target_pos + np.array([+lift_x_offset, 0.0, +lift_offset])

            # wp3_target_quat = np.array(
            #     [0.0616284, -0.0616284, 0.7044160, 0.7044160],
            #     dtype=float,
            # )

            waypoints = [
                ("waypoint_1_side", left_wp1, right_wp1, left_target_quat, right_target_quat),
                ("waypoint_2_target", left_wp2, right_wp2, left_target_quat, right_target_quat),
                ("waypoint_3_lift", left_wp3, right_wp3, left_target_quat, right_target_quat),
            ]

            # 只打印一次：规划的左右腕部三个目标点的位置和姿态
            for idx, (name, left_pos, right_pos, left_quat, right_quat) in enumerate(waypoints, start=1):
                self.get_logger().info(
                    f"{name}\n"
                    f"left_pos=[{left_pos[0]:.6f}, {left_pos[1]:.6f}, {left_pos[2]:.6f}], "
                    f"left_quat_xyzw=[{left_quat[0]:.6f}, {left_quat[1]:.6f}, {left_quat[2]:.6f}, {left_quat[3]:.6f}]\n"
                    f"right_pos=[{right_pos[0]:.6f}, {right_pos[1]:.6f}, {right_pos[2]:.6f}], "
                    f"right_quat_xyzw=[{right_quat[0]:.6f}, {right_quat[1]:.6f}, {right_quat[2]:.6f}, {right_quat[3]:.6f}]"
                )

            current_left_joint = list(left_start)
            current_right_joint = list(right_start)

            for idx, (name, left_pos, right_pos, left_quat, right_quat) in enumerate(waypoints, start=1):
                segment_duration = self.segment_duration if idx == 1 else self.segment_duration2
                # self.get_logger().info(
                #     f"规划并发布第 {idx}/3 段：{name} | "
                #     f"left_pos={left_pos.tolist()} right_pos={right_pos.tolist()}"
                # )

                left_traj_msg, right_traj_msg = self.plan_dual_arm_segment(
                    current_left_joint,
                    current_right_joint,
                    left_pos,
                    left_quat,
                    right_pos,
                    right_quat,
                    segment_duration,
                    name,
                )

                now_msg = self.get_clock().now().to_msg()
                left_traj_msg.header.stamp = now_msg
                right_traj_msg.header.stamp = now_msg

                if EXECUTE_MOTION:
                    self.left_traj_pub.publish(left_traj_msg)
                    self.right_traj_pub.publish(right_traj_msg)
                else:
                    self.get_logger().warn(f"PLAN ONLY: {name} 已规划，但没有发布轨迹。")

                # 下一段规划的起点使用上一段规划末端，保证三段轨迹关节空间连续。
                current_left_joint = list(left_traj_msg.points[-1].positions)
                current_right_joint = list(right_traj_msg.points[-1].positions)

                time.sleep(segment_duration + self.settle_time)

            self.task1_done = True
            self.get_logger().info("execute_task 执行完成。现在可以按 e 执行 execute_task2。")

        except Exception as exc:
            self.get_logger().error(
                f"execute_task 执行失败：type={type(exc).__name__}, detail={exc}"
            )
        finally:
            self.is_executing = False

    def execute_task2(self) -> None:
        try:
            with self.data_lock:
                if self.active_left_pose is not None and self.active_right_pose is not None:
                    box_name = self.active_box_name
                    left_pose = copy.deepcopy(self.active_left_pose)
                    right_pose = copy.deepcopy(self.active_right_pose)
                else:
                    box_name, left_pose, right_pose = self.select_available_box_locked()

                left_start2 = copy.deepcopy(self.left_joint_value)
                right_start2 = copy.deepcopy(self.right_joint_value)

            if left_pose is None or right_pose is None:
                self.get_logger().error(
                    "没有找到可用箱子：需要 box1 或 box2 的 left/right stable_pose 都有新消息。"
                )
                return

            self.get_logger().info(f"本次放下继续使用: {box_name}")

            if left_start2 is None or right_start2 is None:
                self.get_logger().error(
                    "还没有收到双臂当前关节角：需要 /joint_states 中包含左右臂 7 个关节名。"
                )
                return

            self.has_run2 = True

            left_target_pos, left_target_quat = self.pose_to_numpy(left_pose)
            right_target_pos, right_target_quat = self.pose_to_numpy(right_pose)

            if box_name == "box2":
                x_offset = self.box2_x_offset
                y_offset = self.box2_y_offset
                left_z_offset = self.box2_left_z_offset
                right_z_offset = self.box2_right_z_offset
                side_offset = self.box2_side_offset
                side_offset2 = self.box2_side_offset2
                side_offset3 = self.box2_side_offset3

            elif box_name == "box3":
                x_offset = self.box3_x_offset
                y_offset = self.box3_y_offset
                left_z_offset = self.box3_left_z_offset
                right_z_offset = self.box3_right_z_offset
                side_offset = self.box3_side_offset
                side_offset2 = self.box3_side_offset2
                side_offset3 = self.box3_side_offset3

            else:
                x_offset = self.x_offset
                y_offset = self.y_offset
                left_z_offset = self.left_z_offset
                right_z_offset = self.right_z_offset
                side_offset = self.side_offset
                side_offset2 = self.side_offset2
                side_offset3 = self.side_offset3

            # 视觉识别补偿
            left_target_pos = left_target_pos + np.array([x_offset, y_offset, left_z_offset])
            right_target_pos = right_target_pos + np.array([x_offset, y_offset, right_z_offset]) 

            # 坐标轴定义：X 正方向向前，Y 正方向向左，Z 正方向向上。
            # 第四点：从抬起位置下降回接近目标的位置。
            left_wp4 = left_target_pos + np.array([0.0, +side_offset2, 0.0])
            right_wp4 = right_target_pos + np.array([0.0, -side_offset2, 0.0])

            # 第五点：双臂向外侧打开，放下箱子后退出。
            left_wp5 = left_target_pos + np.array([0.0, +(side_offset + side_offset3), 0.0])
            right_wp5 = right_target_pos + np.array([0.0, -(side_offset + side_offset3), 0.0])

            waypoints2 = [
                ("waypoint_4_down", left_wp4, right_wp4),
                ("waypoint_5_release", left_wp5, right_wp5),
            ]

            current_left_joint = list(left_start2)
            current_right_joint = list(right_start2)

            for idx, (name, left_pos, right_pos) in enumerate(waypoints2, start=1):
                segment_duration = self.segment_duration2
                self.get_logger().info(
                    f"规划并发布 execute_task2 第 {idx}/2 段：{name} | "
                    f"left_pos={left_pos.tolist()} right_pos={right_pos.tolist()}"
                )

                left_traj_msg, right_traj_msg = self.plan_dual_arm_segment(
                    current_left_joint,
                    current_right_joint,
                    left_pos,
                    left_target_quat,
                    right_pos,
                    right_target_quat,
                    segment_duration,
                    name,
                )

                now_msg = self.get_clock().now().to_msg()
                left_traj_msg.header.stamp = now_msg
                right_traj_msg.header.stamp = now_msg

                if EXECUTE_MOTION:
                    self.left_traj_pub.publish(left_traj_msg)
                    self.right_traj_pub.publish(right_traj_msg)
                else:
                    self.get_logger().warn(f"PLAN ONLY: {name} 已规划，但没有发布轨迹。")

                # 下一段规划的起点使用上一段规划末端，保证两段轨迹关节空间连续。
                current_left_joint = list(left_traj_msg.points[-1].positions)
                current_right_joint = list(right_traj_msg.points[-1].positions)

                time.sleep(segment_duration + self.settle_time)

            self.task2_done = True
            self.get_logger().info("execute_task2 放下箱子任务完成。所有任务已结束，不再执行任何任务。")

        except Exception as exc:
            self.get_logger().error(
                f"execute_task2 执行失败：type={type(exc).__name__}, detail={exc}"
            )
        finally:
            self.is_executing = False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DualArmGraspTaskOnce()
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
