"""Grasp at the latched targets, lift, then release and return to the start."""

from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import math
import signal
import sys
from threading import Event
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_path
from control_msgs.action import FollowJointTrajectory
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from basic_control.x_admittance_collision import PathCollisionChecker
from ik_solver_pkg.robot_control.ymbot_collisionchecker import CollisionChecker, JOINT_NAMES_LIST


BASE = 'base_link'
SIDES = ('left', 'right')
ARM_SLICES = (slice(0, 7), slice(7, 14))
ARM_DOF = 14
TCP_FRAMES = ('left_gripper_link', 'right_gripper_link')
TARGET_FRAMES = ('left_bolt_head_center', 'right_nut_center')
DURATION = 5.0
LIFT_DURATION = 5.0
LIFT_OFFSET = np.array([-0.04, 0.0, 0.05])
SEGMENT_NAMES = {
    'approach': '接近抓取位置',
    'lift': '抬升后退',
    'return_to_grasp': '返回抓取位置',
    'return_to_start': '返回初始位置',
}
START_DELAY = 0.5
ACK_LEAD_TIME = 0.15
MOTION_RESULT_GRACE = 5.0
CANCEL_TIMEOUT = 5.0
JOINT_MAX_AGE = 0.5
GRIPPER_MAX_AGE = 1.0
LEFT_DROP_ALARM = 0x10000000


def pose_error(start, goal):
    return np.concatenate((
        goal[:3, 3] - start[:3, 3],
        Rotation.from_matrix(goal[:3, :3] @ start[:3, :3].T).as_rotvec(),
    ))


class DualArmPlanner:
    def __init__(self, node, joints, urdf, srdf):
        import pinocchio as pin

        self.pin = pin
        checker = CollisionChecker(
            node=node, urdf_path=str(urdf), srdf_path=str(srdf), init_positions=joints)
        # The worker owns the geometry data for the lifetime of this planner.
        checker.shutdown()
        self.model = checker.robot.model
        self.data = self.model.createData()
        self.base = self.model.getFrameId(BASE)
        self.tcp_frames = [self.model.getFrameId(frame) for frame in TCP_FRAMES]
        if max(self.base, *self.tcp_frames) >= self.model.nframes:
            raise ValueError(f'URDF 必须包含 {BASE} 和 {TCP_FRAMES}')
        model_joints = [self.model.joints[self.model.getJointId(name)] for name in JOINT_NAMES_LIST]
        self.indices = np.array([joint.idx_q for joint in model_joints])
        self.columns = np.array([joint.idx_v for joint in model_joints[:ARM_DOF]])
        self.arm_indices = self.indices[:ARM_DOF]
        self.lower = self.model.lowerPositionLimit[self.arm_indices]
        self.upper = self.model.upperPositionLimit[self.arm_indices]
        self.velocity_limits = self.model.velocityLimit[self.columns]
        self.collision = PathCollisionChecker(checker, pin, self.indices)

    def forward(self, q):
        self.pin.framesForwardKinematics(self.model, self.data, q)
        base_inverse = self.data.oMf[self.base].inverse()
        return np.stack([(base_inverse * self.data.oMf[frame]).homogeneous
                         for frame in self.tcp_frames])

    def solve(self, q, goal, arm):
        joints = ARM_SLICES[arm]
        indices = self.arm_indices[joints]
        columns = self.columns[joints]
        lower, upper = self.lower[joints], self.upper[joints]
        weight = np.array([1.0, 1.0, 1.0, 0.25, 0.25, 0.25])
        damping = 1e-6 * np.eye(6)
        for _ in range(80):
            error = pose_error(self.forward(q)[arm], goal)
            if np.linalg.norm(error[:3]) <= 0.0003 and np.linalg.norm(error[3:]) <= 0.002:
                return
            base_rotation = self.data.oMf[self.base].rotation.copy()
            jacobian = self.pin.computeFrameJacobian(
                self.model, self.data, q, self.tcp_frames[arm],
                self.pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
            )[:, columns]
            jacobian[:3] = base_rotation.T @ jacobian[:3]
            jacobian[3:] = base_rotation.T @ jacobian[3:]
            jacobian *= weight[:, None]
            step = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + damping, weight * error)
            step *= min(1.0, 0.05 / max(np.max(np.abs(step)), 1e-12))
            candidate = np.clip(q[indices] + step, lower, upper)
            if np.max(np.abs(candidate - q[indices])) < 1e-8:
                break
            q[indices] = candidate
        raise ValueError('直线上的位姿不可达或 IK 未收敛')

    def plan(self, start_joints, initial_tcp, target, cancel, duration=DURATION):
        q = self.pin.neutral(self.model)
        q[self.indices] = start_joints
        for side, actual, expected in zip(SIDES, self.forward(q), initial_tcp):
            error = pose_error(actual, expected)
            if np.linalg.norm(error[:3]) > 0.003 or np.linalg.norm(error[3:]) > 0.015:
                raise ValueError(f'{side} 臂关节反馈计算出的 TCP 与 TF 不一致，请核对模型')
        if np.any(q[self.arm_indices] < self.lower) or np.any(q[self.arm_indices] > self.upper):
            raise ValueError('当前双臂关节超出 URDF 限位')

        goal = initial_tcp.copy()
        travel = target - initial_tcp[:, :3, 3]
        intervals = max(100, math.ceil(np.max(np.linalg.norm(travel, axis=1)) / 0.004))
        progress = np.linspace(0.0, 1.0, intervals + 1)
        blend = progress**3 * (10.0 + progress * (-15.0 + 6.0 * progress))
        samples = [q[self.arm_indices].copy()]
        for index, fraction in enumerate(blend[1:], start=1):
            if cancel.is_set():
                raise InterruptedError
            goal[:, :3, 3] = initial_tcp[:, :3, 3] + fraction * travel
            for arm, side in enumerate(SIDES):
                try:
                    self.solve(q, goal[arm], arm)
                except ValueError as error:
                    raise ValueError(f'{side} 臂第 {index}/{intervals} 个路径点：{error}') from error
            samples.append(q[self.arm_indices].copy())

        dt = duration / intervals
        self.collision.begin_plan()
        try:
            for index, (previous, current) in enumerate(zip(samples[:-1], samples[1:])):
                delta = current - previous
                if np.any(np.abs(delta) / dt > self.velocity_limits):
                    raise ValueError(f'第 {index + 1} 段关节速度超限')
                # JointTrajectoryController interpolates positions linearly.
                subdivisions = max(2, math.ceil(np.max(np.abs(delta)) / 0.01))
                for step in range(subdivisions + 1):
                    if cancel.is_set():
                        raise InterruptedError
                    ratio = step / subdivisions
                    q[self.arm_indices] = previous + ratio * delta
                    fraction = blend[index] + ratio * (blend[index + 1] - blend[index])
                    goal[:, :3, 3] = initial_tcp[:, :3, 3] + fraction * travel
                    for side, actual, expected in zip(SIDES, self.forward(q), goal):
                        error = pose_error(actual, expected)
                        if np.linalg.norm(error[:3]) > 0.003 or np.linalg.norm(error[3:]) > 0.015:
                            raise ValueError(f'{side} 臂第 {index + 1} 段插值偏离直线或改变了姿态')
                    if self.collision._perform_collision_check(q[self.indices]):
                        raise ValueError(f'第 {index + 1} 段检测到模型自碰撞')
        finally:
            self.collision.end_plan()

        goals = {}
        for side, arm in zip(SIDES, ARM_SLICES):
            action = FollowJointTrajectory.Goal()
            action.trajectory.joint_names = JOINT_NAMES_LIST[arm]
            for ratio, joints in zip(progress, samples):
                action.trajectory.points.append(JointTrajectoryPoint(
                    positions=joints[arm].tolist(),
                    time_from_start=Duration(seconds=duration * float(ratio)).to_msg(),
                ))
            goals[side] = action
        return goals


class DualWristGraspMove(Node):
    def __init__(self):
        super().__init__('left_bolt_head_move')
        description = get_package_share_path('ymbot_d_description')
        self.urdf = Path(self.declare_parameter(
            'urdf_path', str(description / 'urdf/ymbot_d.before_ft_sensor.urdf')).value)
        self.srdf = description / 'srdf/ymbot_d.srdf'
        self.execute = self.declare_parameter('execute', True).value
        joint_wait_timeout = self.declare_parameter('joint_wait_timeout_sec', 60.0).value
        self.target_max_age = self.declare_parameter('target_max_age_sec', 10.0).value
        self.target_wait_timeout = self.declare_parameter('target_wait_timeout_sec', 10.0).value
        targets_file = self.declare_parameter('targets_file', '').value
        self.targets_file = Path(targets_file) if targets_file else None
        ready_file = self.declare_parameter('planner_ready_file', '').value
        self.planner_ready_file = Path(ready_file) if ready_file else None
        if self.planner_ready_file is not None and self.targets_file is None:
            raise ValueError('planner_ready_file 需要同时设置 targets_file')
        self.target_capture_ns = {}
        self.gripper_timeout = self.declare_parameter('gripper_timeout_sec', 60.0).value
        self.ignore_left_drop_alarm = self.declare_parameter('ignore_left_drop_alarm', True).value
        if not math.isfinite(joint_wait_timeout) or joint_wait_timeout <= 0:
            raise ValueError('joint_wait_timeout_sec 必须为正数')
        if not math.isfinite(self.target_max_age) or self.target_max_age <= 0:
            raise ValueError('target_max_age_sec 必须为正数')
        if not math.isfinite(self.target_wait_timeout) or self.target_wait_timeout <= 0:
            raise ValueError('target_wait_timeout_sec 必须为正数')
        if not math.isfinite(self.gripper_timeout) or self.gripper_timeout <= 0:
            raise ValueError('gripper_timeout_sec 必须为正数')

        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(JointState, '/joint_states', self.joint_state, qos_profile_sensor_data)
        self.gripper_pub = self.create_publisher(Float32MultiArray, '/hand_grasp', 10)
        self.create_subscription(String, '/hand_grasp_status', self.update_gripper, 10)
        self.controllers = {
            side: ActionClient(self, FollowJointTrajectory, f'/{side}_arm_controller/follow_joint_trajectory')
            for side in SIDES
        }
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.feedback = None
        self.feedback_stamp = None
        self.initialization = None
        self.planner = None
        self.state = 'initializing'
        self.joint_deadline = time.monotonic() + joint_wait_timeout
        self.exit_code = None
        self.cancel = Event()
        self.future = None
        self.pending_goals = {}
        self.active_goals = {}
        self.cancel_sent = set()
        self.motion_error = None
        self.unconfirmed = set()
        self.start_joints = None
        self.gripper_status = None
        self.gripper_command = None
        self.cancel_deadline = None
        self.create_timer(0.05, self.tick)
        self.get_logger().info('正在等待关节反馈，就绪后自动执行一次抓取、抬升和复位。')
        if self.ignore_left_drop_alarm:
            self.get_logger().warning(
                '已启用 ignore_left_drop_alarm，仅屏蔽左侧 CTAG2F90-D 的掉件报警位 0x10000000。'
            )

    def joint_state(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if not all(name in positions for name in JOINT_NAMES_LIST):
            return
        joints = np.array([positions[name] for name in JOINT_NAMES_LIST])
        if np.isfinite(joints).all():
            self.feedback = joints
            stamp = Time.from_msg(msg.header.stamp)
            self.feedback_stamp = stamp.nanoseconds or self.get_clock().now().nanoseconds

    def current_joints(self):
        if self.feedback_stamp is None:
            raise ValueError('尚未收到完整的 20 轴 /joint_states')
        age = (self.get_clock().now().nanoseconds - self.feedback_stamp) / 1e9
        if not -0.1 <= age <= JOINT_MAX_AGE:
            raise ValueError('关节反馈过期或时间戳异常')
        return self.feedback.copy()

    def lookup(self, frame, max_age):
        transform = self.buffer.lookup_transform(BASE, frame, Time())
        stamp = Time.from_msg(transform.header.stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp == 0 or not -0.1 <= age <= max_age:
            raise ValueError(f'{frame} 的 TF 已过期或时间戳异常（{age:.2f} s）')
        position = transform.transform.translation
        if not all(math.isfinite(value) for value in (position.x, position.y, position.z)):
            raise ValueError(f'{frame} 的 TF 包含无效坐标')
        return transform.transform

    def tcp_poses(self):
        poses = np.repeat(np.eye(4)[None, :, :], len(TCP_FRAMES), axis=0)
        for pose, frame in zip(poses, TCP_FRAMES):
            tcp = self.lookup(frame, JOINT_MAX_AGE)
            p, r = tcp.translation, tcp.rotation
            pose[:3, 3] = (p.x, p.y, p.z)
            pose[:3, :3] = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
        return poses

    def ignored_gripper_alarm(self, side, hand):
        if self.ignore_left_drop_alarm and side == 'left' and hand.get('model') == 'ctag2f90d':
            return hand['alarm'] & LEFT_DROP_ALARM
        return 0

    def update_gripper(self, msg):
        try:
            feedback = json.loads(msg.data)
            for side in SIDES:
                hand = feedback[side]
                if (type(hand['command_id']) is not int or hand['command_id'] < 0
                        or type(hand['alarm']) is not int or hand['alarm'] < 0):
                    return
                if any(type(hand[key]) is not bool for key in (
                    'valid', 'ready', 'position_reached', 'torque_reached',
                )):
                    return
                feedback_valid = hand.get('feedback_valid', False)
                if type(feedback_valid) is not bool:
                    return
                if (hand['valid'] or feedback_valid) and not all(
                    type(hand[key]) in (int, float) and 0.0 <= hand[key] <= 1.0
                    for key in ('target', 'position')
                ):
                    return
        except (ValueError, TypeError, KeyError):
            return
        self.gripper_status = (time.monotonic(), feedback)

    def gripper_feedback(self):
        if self.gripper_status is None or time.monotonic() - self.gripper_status[0] > GRIPPER_MAX_AGE:
            raise ValueError('缺少新鲜的 /hand_grasp_status 夹爪反馈')
        return self.gripper_status[1]

    def require_gripper(self):
        if self.gripper_pub.get_subscription_count() == 0:
            raise ValueError('/hand_grasp 没有夹爪控制器订阅')
        feedback = self.gripper_feedback()
        for side in SIDES:
            hand = feedback[side]
            blocking_alarm = hand['alarm'] & ~self.ignored_gripper_alarm(side, hand)
            if blocking_alarm:
                raise ValueError(f'{side} 夹爪报警 0x{blocking_alarm:X}')
            if not hand['ready']:
                raise ValueError(f'{side} 夹爪尚未就绪')
        return feedback

    def command_grippers(self, target):
        feedback = self.require_gripper()
        command_ids = {side: feedback[side]['command_id'] for side in SIDES}
        self.gripper_pub.publish(Float32MultiArray(data=[target, target]))
        self.gripper_command = (target, command_ids, time.monotonic() + self.gripper_timeout)
        self.state = 'waiting_gripper'
        action = '闭合' if target == 1.0 else '张开'
        self.get_logger().info(f'已发布 /hand_grasp [{target}, {target}]，等待双夹爪{action}到位')

    def check_gripper_completion(self):
        target, command_ids, deadline = self.gripper_command
        try:
            feedback = self.gripper_feedback()
            completed = set()
            for side in SIDES:
                hand = feedback[side]
                if hand['command_id'] <= command_ids[side]:
                    continue
                ignored_alarm = self.ignored_gripper_alarm(side, hand)
                blocking_alarm = hand['alarm'] & ~ignored_alarm
                if blocking_alarm:
                    raise ValueError(f'{side} 夹爪报警 0x{blocking_alarm:X}')
                feedback_valid = hand['valid'] or (
                    ignored_alarm != 0 and hand.get('feedback_valid') is True
                )
                if not (feedback_valid and hand['ready'] and abs(hand['target'] - target) <= 0.0002):
                    continue
                at_position = hand['position_reached'] and abs(hand['position'] - target) <= 0.02
                if at_position or (target == 1.0 and hand['torque_reached']):
                    completed.add(side)
            if len(completed) == len(SIDES):
                self.gripper_command = None
                action = '闭合' if target == 1.0 else '张开'
                self.get_logger().info(f'双夹爪{action}完成')
                self.plan_next_segment(self.current_joints(), self.tcp_poses())
                return
            if time.monotonic() >= deadline:
                missing = ', '.join(side for side in SIDES if side not in completed)
                raise ValueError(f'等待夹爪到位超时：{missing}')
        except (ValueError, TransformException) as error:
            self.finish(f'夹爪步骤或下一段轨迹准备失败：{error}', error=True)

    def begin_plan(self, segment, joints, tcp, target, duration):
        self.segment = segment
        self.start_joints = joints
        self.segment_target = target
        self.segment_duration = duration
        self.state = 'planning'
        self.get_logger().info(f'正在规划双臂轨迹：{SEGMENT_NAMES[segment]}')
        self.future = self.worker.submit(
            self.planner.plan, joints, tcp, target, self.cancel, duration)

    def plan_next_segment(self, joints, tcp):
        tcp[:, :3, :3] = self.task_orientation
        if self.segment == 'approach':
            self.begin_plan('lift', joints, tcp, tcp[:, :3, 3] + LIFT_OFFSET, LIFT_DURATION)
        elif self.segment == 'lift':
            self.begin_plan('return_to_grasp', joints, tcp, self.grasp_position, LIFT_DURATION)
        elif self.segment == 'return_to_grasp':
            self.begin_plan('return_to_start', joints, tcp, self.initial_position, DURATION)

    def require_controllers(self):
        for side, controller in self.controllers.items():
            if not controller.server_is_ready():
                raise ValueError(f'{side} 臂 FollowJointTrajectory 控制器尚未就绪')

    def initialize(self):
        if self.initialization is None:
            try:
                joints = self.current_joints()
            except ValueError as error:
                if time.monotonic() >= self.joint_deadline:
                    self.finish(f'等待关节反馈超时：{error}', error=True)
                return
            self.get_logger().info('已收到关节反馈，正在加载 IK 模型与碰撞几何。')
            self.initialization = self.worker.submit(
                DualArmPlanner, self, joints, self.urdf, self.srdf)
        if not self.initialization.done():
            return
        try:
            self.planner = self.initialization.result()
        except Exception as error:
            self.finish(f'初始化 IK 或碰撞模型失败：{error}', error=True)
            return
        if self.planner_ready_file is not None:
            self.target_deadline = time.monotonic() + self.target_wait_timeout
            self.state = 'preparing_target_capture'
            return
        self.begin_target_acquisition()

    def prepare_target_capture(self):
        try:
            self.current_joints()
            self.tcp_poses()
            if self.execute:
                self.require_controllers()
                self.require_gripper()
        except (ValueError, TransformException) as error:
            if time.monotonic() >= self.target_deadline:
                self.finish(f'等待采集前反馈就绪超时：{error}', error=True)
            return
        try:
            self.planner_ready_file.touch(exist_ok=False)
        except OSError as error:
            self.finish(f'无法通知采集端规划器已就绪：{error}', error=True)
            return
        self.target_deadline = time.monotonic() + self.target_wait_timeout
        self.state = 'waiting_verified_targets'
        self.get_logger().info('规划器和控制反馈已就绪，正在等待本轮新采集的核验目标。')

    def wait_for_verified_targets(self):
        if self.targets_file.is_file():
            self.begin_target_acquisition()
        elif time.monotonic() >= self.target_deadline:
            self.finish('等待本轮核验目标文件超时', error=True)

    def begin_target_acquisition(self):
        self.target_points = {}
        if self.targets_file is not None:
            try:
                self.load_verified_targets()
            except (OSError, ValueError, TypeError, KeyError, OverflowError) as error:
                self.finish(f'无法使用本轮核验的抓取目标：{error}', error=True)
                return
        self.target_deadline = time.monotonic() + self.target_wait_timeout
        self.state = 'acquiring_targets'
        self.get_logger().info(f'已加载 {self.urdf.name}，正在确认本轮抓取条件')

    def load_verified_targets(self):
        data = json.loads(self.targets_file.read_text())
        if data['frame'] != BASE or set(data['targets']) != set(TARGET_FRAMES):
            raise ValueError('需要 base_link 下的左右两个目标')
        for frame in TARGET_FRAMES:
            sample = data['targets'][frame]
            point = sample['base_xyz_m']
            stamp = sample['capture_ns']
            if (sample['frame'] != frame or type(stamp) is not int or stamp <= 0
                    or len(point) != 3
                    or not all(type(value) in (int, float) and math.isfinite(value) for value in point)):
                raise ValueError(f'{frame} 的核验坐标或采集时间无效')
            self.target_points[frame] = tuple(point)
            self.target_capture_ns[frame] = stamp
            self.get_logger().info(f'{frame} 使用已核验的第 {sample["frame_id"]} 帧，base_link 坐标 {tuple(point)} m')

    def require_fresh_targets(self):
        now = self.get_clock().now().nanoseconds
        for frame, stamp in self.target_capture_ns.items():
            age = (now - stamp) / 1e9
            if not -0.1 <= age <= self.target_max_age:
                raise ValueError(f'{frame} 的核验目标已过期或时间戳异常（{age:.2f} s）')

    def acquire_targets(self):
        pending = []
        for frame in TARGET_FRAMES:
            if frame in self.target_points:
                continue
            try:
                point = self.lookup(frame, self.target_max_age).translation
            except (ValueError, TransformException) as error:
                pending.append(str(error))
                continue
            self.target_points[frame] = (point.x, point.y, point.z)
            self.get_logger().info(f'已锁存 {frame} 在 {BASE} 下的坐标 {self.target_points[frame]} m')

        if pending:
            if time.monotonic() >= self.target_deadline:
                details = '，'.join(pending)
                self.finish(f'等待抓取目标超时：{details}', error=True)
            return

        try:
            if self.execute:
                self.require_controllers()
                self.require_gripper()
            joints = self.current_joints()
            initial = self.tcp_poses()
        except (ValueError, TransformException) as error:
            if time.monotonic() >= self.target_deadline:
                self.finish(f'等待抓取条件就绪超时：{error}', error=True)
            return
        try:
            self.require_fresh_targets()
        except ValueError as error:
            self.finish(f'无法开始：{error}', error=True)
            return
        self.grasp_position = np.array([self.target_points[frame] for frame in TARGET_FRAMES])
        self.initial_position = initial[:, :3, 3].copy()
        self.task_orientation = initial[:, :3, :3].copy()
        self.begin_plan('approach', joints, initial, self.grasp_position, DURATION)

    def request_cancel(self):
        if self.cancel_deadline is None:
            self.cancel_deadline = time.monotonic() + CANCEL_TIMEOUT
        self.cancel.set()

    def finish(self, message, *, error=False):
        logger = self.get_logger()
        if error:
            logger.error(message)
            self.exit_code = 1
        else:
            logger.info(message)
            self.exit_code = 130 if self.cancel.is_set() else 0
        self.state = 'finished'
        self.future = None
        self.gripper_command = None

    def tick(self):
        if self.cancel.is_set() and self.state not in ('sending', 'executing'):
            self.finish('本次任务已取消')
        elif self.state == 'initializing':
            self.initialize()
        elif self.state == 'preparing_target_capture':
            self.prepare_target_capture()
        elif self.state == 'waiting_verified_targets':
            self.wait_for_verified_targets()
        elif self.state == 'acquiring_targets':
            self.acquire_targets()
        elif self.state == 'planning' and self.future.done():
            self.finish_plan()
        elif self.state in ('sending', 'executing'):
            self.poll_motion()
        elif self.state == 'settling':
            self.check_arrival()
        elif self.state == 'waiting_gripper':
            self.check_gripper_completion()

    def report_cancel(self, side, future):
        try:
            if not future.result().goals_canceling:
                self.get_logger().warning(f'{side} 臂未确认取消，等待 action 返回终态')
        except Exception as error:
            self.get_logger().error(f'{side} 臂取消请求失败，等待 action 返回终态：{error}')

    def check_arrival(self):
        try:
            actual = self.tcp_poses()
            error = np.linalg.norm(actual[:, :3, 3] - self.segment_target, axis=1)
            angle = Rotation.from_matrix(
                actual[:, :3, :3] @ self.task_orientation.transpose(0, 2, 1)
            ).magnitude()
            if np.all(error <= 0.003) and np.all(angle <= 0.015):
                if self.segment == 'approach':
                    self.command_grippers(1.0)
                elif self.segment == 'lift':
                    self.plan_next_segment(self.current_joints(), actual)
                elif self.segment == 'return_to_grasp':
                    self.command_grippers(0.0)
                elif self.segment == 'return_to_start':
                    self.finish('双夹爪已张开，双臂已返回初始位置')
                return
            problem = ' | '.join(
                f'{side} TCP {pos * 1000:.2f} mm / {math.degrees(rot):.2f}°'
                for side, pos, rot in zip(SIDES, error, angle)
            )
        except (ValueError, TransformException) as error:
            problem = str(error)
        if time.monotonic() >= self.arrival_deadline:
            self.finish(f'无法确认轨迹到位：{problem}', error=True)

    def finish_plan(self):
        future = self.future
        self.future = None
        try:
            goals = future.result()
            if self.cancel.is_set():
                self.finish('规划检查完成（未执行）')
                return
            if not self.execute:
                if self.segment != 'return_to_start':
                    joints = self.start_joints.copy()
                    for side, arm in zip(SIDES, ARM_SLICES):
                        joints[arm] = goals[side].trajectory.points[-1].positions
                    tcp = np.repeat(np.eye(4)[None, :, :], len(SIDES), axis=0)
                    tcp[:, :3, 3] = self.segment_target
                    self.plan_next_segment(joints, tcp)
                else:
                    self.finish('双臂接近、抬升、返回抓取位置及返回初始位置的轨迹规划检查完成（未执行）')
                return
            if np.max(np.abs(self.current_joints() - self.start_joints)) > 0.005:
                raise ValueError('规划期间关节移动了，请重新采样并规划')
            if self.segment == 'approach':
                self.require_fresh_targets()
            self.require_controllers()
            self.send_goals(goals)
        except InterruptedError:
            self.finish('本次规划已结束')
        except Exception as error:
            self.finish(f'任务失败：{error}', error=True)

    def stop_motion(self, message):
        if self.motion_error is None:
            self.motion_error = message
            self.get_logger().error(message)
        self.request_cancel()

    def send_goals(self, goals):
        self.state = 'sending'
        self.motion_error = None
        self.cancel_sent.clear()
        self.start_at = self.get_clock().now() + Duration(seconds=START_DELAY)
        self.motion_deadline = time.monotonic() + START_DELAY + self.segment_duration + MOTION_RESULT_GRACE
        for side, goal in goals.items():
            goal.trajectory.header.stamp = self.start_at.to_msg()
            try:
                self.pending_goals[side] = self.controllers[side].send_goal_async(goal)
            except Exception as error:
                self.unconfirmed.add(side)
                self.stop_motion(f'{side} 臂的轨迹发送状态无法确认：{error}')
                break

    def poll_motion(self):
        if (any(not future.done() for future in self.pending_goals.values())
                and self.get_clock().now() >= self.start_at - Duration(seconds=ACK_LEAD_TIME)):
            self.stop_motion('共同起始时间前未收到双臂确认，取消本段')

        for side, future in tuple(self.pending_goals.items()):
            if not future.done():
                continue
            del self.pending_goals[side]
            try:
                handle = future.result()
                if not handle.accepted:
                    self.stop_motion(f'{side} 臂控制器拒绝轨迹')
                    continue
                self.active_goals[side] = (handle, None)
                self.active_goals[side] = (handle, handle.get_result_async())
            except Exception as error:
                self.unconfirmed.add(side)
                self.stop_motion(f'{side} 臂的轨迹状态无法确认：{error}')

        if self.state == 'sending' and not self.pending_goals:
            self.state = 'executing'
            if not self.cancel.is_set():
                self.get_logger().info(f'双臂控制器已接收 {self.segment_duration:g} 秒轨迹')

        for side, (handle, future) in tuple(self.active_goals.items()):
            if future is None or not future.done():
                continue
            try:
                result = future.result()
            except Exception as error:
                self.active_goals[side] = (handle, None)
                self.unconfirmed.add(side)
                self.stop_motion(f'{side} 臂的控制器终态无法确认：{error}')
                continue
            del self.active_goals[side]
            if result.status == GoalStatus.STATUS_CANCELED and self.cancel.is_set():
                continue
            if (result.status != GoalStatus.STATUS_SUCCEEDED
                    or result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
                detail = result.result.error_string or f'action status {result.status}'
                self.stop_motion(f'{side} 臂轨迹执行失败：{detail}')

        if self.pending_goals or self.active_goals or self.unconfirmed:
            if not self.cancel.is_set() and time.monotonic() >= self.motion_deadline:
                self.stop_motion('等待轨迹控制器结果超时，取消本段')
            if not self.cancel.is_set():
                try:
                    if np.max(np.abs(self.current_joints()[ARM_DOF:] - self.start_joints[ARM_DOF:])) > 0.02:
                        raise ValueError('躯干或头部偏离规划起点')
                except ValueError as error:
                    self.stop_motion(f'请求取消双臂轨迹：{error}')
            if self.cancel.is_set():
                for side, (handle, _) in self.active_goals.items():
                    if side in self.cancel_sent:
                        continue
                    self.cancel_sent.add(side)
                    try:
                        handle.cancel_goal_async().add_done_callback(
                            lambda future, arm=side: self.report_cancel(arm, future))
                    except Exception as error:
                        self.get_logger().error(f'{side} 臂取消请求失败：{error}')
                if time.monotonic() >= self.cancel_deadline:
                    self.finish('退出前未收到双臂控制器终态', error=True)
            return

        if self.motion_error:
            self.finish('双臂动作终态已确认，本次任务中止', error=True)
        elif self.cancel.is_set():
            self.finish('控制器已取消本次移动')
        else:
            self.state = 'settling'
            self.arrival_deadline = time.monotonic() + 1.0

    def close(self):
        self.cancel.set()
        self.worker.shutdown(wait=True)
        self.destroy_node()


def main(args=None):
    shutdown_signal = None

    def request_shutdown(signum, _frame):
        nonlocal shutdown_signal
        shutdown_signal = signum

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    previous_handlers = {
        sig: signal.signal(sig, request_shutdown) for sig in (signal.SIGINT, signal.SIGTERM)
    }
    try:
        node = DualWristGraspMove()
        while rclpy.ok() and node.exit_code is None:
            if shutdown_signal is not None:
                node.request_cancel()
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.exit_code == 130 and shutdown_signal is not None:
            return 128 + shutdown_signal
        return 1 if node.exit_code is None else node.exit_code
    finally:
        try:
            if node is not None:
                node.close()
            rclpy.try_shutdown()
        finally:
            for sig, handler in previous_handlers.items():
                signal.signal(sig, handler)


if __name__ == '__main__':
    sys.exit(main())
