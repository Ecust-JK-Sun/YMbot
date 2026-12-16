#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
作者: guo yalong
创建日期: 2026.1.29
描述: 知行夹爪接口封装
"""
import json
import math
import time
import threading
from pathlib import Path
import sys

import minimalmodbus
import serial
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray, String

from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

sys.path.append(str(Path(__file__).parent))
from GripperInstance import GripperInstance
from GripperInstance import MODEL_CTAG2F120
from GripperInstance import MODEL_CTAG2F90D


class GripperController(Node):
    """
    订阅 /hand_grasp (高频) -> 只更新目标
    定时器 control_loop (低频) -> 限频下发 Modbus 指令
    定时器 poll_warnings (低频) -> 轮询报警
    定时器 pub_hands_state (高频) -> 发布夹爪状态
    """
    def __init__(self):
        super().__init__('gripper')

        self.declare_parameter('side', 'right')              # left / right / both
        self.declare_parameter('left_port', '/dev/ttyUSB0')
        self.declare_parameter('right_port', '/dev/ttyUSB1')
        self.declare_parameter('left_slave_address', 1)
        self.declare_parameter('right_slave_address', 1)
        self.declare_parameter('left_model', MODEL_CTAG2F90D)
        self.declare_parameter('right_model', MODEL_CTAG2F120)
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('serial_timeout', 0.1)

        # 左臂：CTAG2F90-D
        self.declare_parameter('left_open_position', 0)       # 允许范围：0～9000
        self.declare_parameter('left_close_position', 9000)   # 允许范围：0～9000
        # 保留旧参数名以兼容现有启动命令；连续状态反馈不再使用该阈值。
        self.declare_parameter('left_state_threshold', 4500)
        self.declare_parameter('left_speed', 10)              # 允许范围：1～100
        self.declare_parameter('left_force', 50)              # 允许范围：1～100
        self.declare_parameter('left_acceleration', 50)       # 允许范围：0～1000
        self.declare_parameter('left_deceleration', 50)       # 允许范围：0～1000

        # 右臂：CTAG2F120（位置单位为 0.01 mm，12000 = 120.00 mm）
        self.declare_parameter('right_open_position', 0)       # 允许范围：0～12000
        self.declare_parameter('right_close_position', 12000)  # 允许范围：0～12000
        # 保留旧参数名以兼容现有启动命令；连续状态反馈不再使用该阈值。
        self.declare_parameter('right_state_threshold', 6000)
        self.declare_parameter('right_speed', 70)              # 允许范围：1～100
        self.declare_parameter('right_force', 50)              # 允许范围：1～100
        self.declare_parameter('right_acceleration', 2500)     # 允许范围：0～5000
        self.declare_parameter('right_deceleration', 2500)     # 允许范围：0～5000

        self.side = self.get_parameter('side').value
        self.left_port = self.get_parameter('left_port').value
        self.right_port = self.get_parameter('right_port').value
        self.left_slave_address = int(self.get_parameter('left_slave_address').value)
        self.right_slave_address = int(self.get_parameter('right_slave_address').value)
        self.left_model = self.get_parameter('left_model').value
        self.right_model = self.get_parameter('right_model').value
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.serial_timeout = float(self.get_parameter('serial_timeout').value)
        self.left_config = self._read_side_config('left')
        self.right_config = self._read_side_config('right')

        if self.side not in ['left', 'right', 'both']:
            raise ValueError(f"invalid side: {self.side}")
        self._validate_parameters()

        self.enable_left = self.side in ['left', 'both']
        self.enable_right = self.side in ['right', 'both']

        # 100 Hz 检查最新目标，实际 Modbus 指令和反馈最高 20 Hz。
        self.control_period = 0.01          # s, 目标检查周期
        self.min_cmd_interval = 0.05        # s, 每个夹爪最短下发间隔
        self.warn_period = 1.0              # s, 报警轮询周期
        self.state_pub_period = 0.05        # s, 状态发布周期

        # 创建夹爪实例
        self.gripper_left = None
        self.gripper_right = None

        if self.enable_left:
            try:
                self.gripper_left = self.create_gripper_instance(
                    self.left_port,
                    slave_address=self.left_slave_address,
                    model=self.left_model,
                )
                self.configure_gripper(self.gripper_left, self.left_config)
                self.get_logger().info(
                    f"左侧 CTAG2F90-D 初始化成功: port={self.left_port}, "
                    f"slave={self.left_slave_address}"
                )
            except Exception as e:
                self.get_logger().error(
                    f"左侧 CTAG2F90-D 初始化失败: port={self.left_port}, "
                    f"slave={self.left_slave_address}, err={e}"
                )
                self.gripper_left = None
                self.enable_left = False

        if self.enable_right:
            try:
                self.gripper_right = self.create_gripper_instance(
                    self.right_port,
                    slave_address=self.right_slave_address,
                    model=self.right_model,
                )
                self.configure_gripper(self.gripper_right, self.right_config)
                self.get_logger().info(
                    f"右侧 CTAG2F120 初始化成功: port={self.right_port}, "
                    f"slave={self.right_slave_address}"
                )
            except Exception as e:
                self.get_logger().error(
                    f"右侧 CTAG2F120 初始化失败: port={self.right_port}, "
                    f"slave={self.right_slave_address}, err={e}"
                )
                self.gripper_right = None
                self.enable_right = False

        self._lock = threading.Lock()

        self._target_left = None
        self._target_right = None

        # 已下发到硬件的目标
        self._sent_left = None
        self._sent_right = None

        # 下发节流时间戳
        self._last_send_left = 0.0
        self._last_send_right = 0.0

        # Command IDs associate completion flags with a newly received command.
        self._command_ids = {'left': 0, 'right': 0}
        self._sent_command_ids = {'left': 0, 'right': 0}
        self._motion_sent_at = {'left': float('-inf'), 'right': float('-inf')}
        self.status_settle_time = 0.2

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )

        self.cb_sub = MutuallyExclusiveCallbackGroup()
        self.cb_ctrl = MutuallyExclusiveCallbackGroup()
        self.cb_warn = MutuallyExclusiveCallbackGroup()
        self.cb_pub = MutuallyExclusiveCallbackGroup()

        self.subscription = self.create_subscription(
            Float32MultiArray,
            '/hand_grasp',
            self.hand_grasp_callback,
            qos,
            callback_group=self.cb_sub
        )
        if self.enable_left:
            self.left_subscription = self.create_subscription(
                Float32, '/left_hand_grasp', self.left_grasp_callback, 10, callback_group=self.cb_sub,
            )

        self.hands_pub = self.create_publisher(
            Float32MultiArray,
            '/hand_grasp_state',
            10
        )
        self.hands_status_pub = self.create_publisher(String, '/hand_grasp_status', 10)

        self.ctrl_timer = self.create_timer(
            self.control_period,
            self.control_loop,
            callback_group=self.cb_ctrl
        )

        self.warn_timer = self.create_timer(
            self.warn_period,
            self.poll_warnings,
            callback_group=self.cb_warn
        )

        self.state_timer = self.create_timer(
            self.state_pub_period,
            self.pub_hands_state,
            callback_group=self.cb_pub
        )

        self.get_logger().info(f"夹爪控制器已启动 side={self.side}，等待 /hand_grasp ...")

    def _read_side_config(self, side):
        return {
            'open_position': int(self.get_parameter(f'{side}_open_position').value),
            'close_position': int(self.get_parameter(f'{side}_close_position').value),
            'speed': int(self.get_parameter(f'{side}_speed').value),
            'force': int(self.get_parameter(f'{side}_force').value),
            'acceleration': int(self.get_parameter(f'{side}_acceleration').value),
            'deceleration': int(self.get_parameter(f'{side}_deceleration').value),
        }

    @staticmethod
    def _validate_side_config(side, config, maximum_position, acceleration_maximum):
        for key in ('open_position', 'close_position'):
            if not 0 <= config[key] <= maximum_position:
                raise ValueError(
                    f"{side}_{key} must be in [0, {maximum_position}]"
                )
        if config['open_position'] == config['close_position']:
            raise ValueError(
                f"{side}_open_position and {side}_close_position must be different"
            )
        if not 1 <= config['speed'] <= 100:
            raise ValueError(f"{side}_speed must be in [1, 100]")
        if not 1 <= config['force'] <= 100:
            raise ValueError(f"{side}_force must be in [1, 100]")
        for key in ('acceleration', 'deceleration'):
            if not 0 <= config[key] <= acceleration_maximum:
                raise ValueError(
                    f"{side}_{key} must be in [0, {acceleration_maximum}]"
                )

    def _validate_parameters(self):
        if not 1 <= self.left_slave_address <= 247:
            raise ValueError("left_slave_address must be in [1, 247]")
        if not 1 <= self.right_slave_address <= 247:
            raise ValueError("right_slave_address must be in [1, 247]")
        if self.serial_timeout <= 0:
            raise ValueError("serial_timeout must be greater than zero")
        if self.left_model != MODEL_CTAG2F90D:
            raise ValueError(f"left_model must be {MODEL_CTAG2F90D}")
        if self.right_model != MODEL_CTAG2F120:
            raise ValueError(f"right_model must be {MODEL_CTAG2F120}")

        self._validate_side_config('left', self.left_config, 9000, 1000)
        self._validate_side_config('right', self.right_config, 12000, 5000)

    def create_gripper_instance(
        self, port: str, slave_address: int, model: str
    ) -> GripperInstance:
        instrument = minimalmodbus.Instrument(port, slave_address)
        instrument.serial.baudrate = self.baudrate
        instrument.serial.bytesize = 8
        instrument.serial.parity = serial.PARITY_NONE
        instrument.serial.stopbits = 1
        instrument.serial.timeout = self.serial_timeout
        instrument.mode = minimalmodbus.MODE_RTU
        instrument.clear_buffers_before_each_transaction = True
        return GripperInstance(
            instrument, slave_address, self.get_logger(), model=model
        )

    def configure_gripper(self, gripper: GripperInstance, config):
        if gripper.model == MODEL_CTAG2F120 and not gripper.is_ready():
            raise RuntimeError("CTAG2F120 执行器尚未准备完成")
        gripper.enable()
        gripper.configure(
            config['speed'],
            config['force'],
            config['acceleration'],
            config['deceleration'],
        )

    @staticmethod
    def _grasp_to_target(grasp_value: float, config):
        """Map a normalized grasp command to a model-specific target position."""
        grasp_value = float(grasp_value)
        if not math.isfinite(grasp_value):
            raise ValueError("grasp value must be finite")

        grasp_value = min(max(grasp_value, 0.0), 1.0)
        open_position = config['open_position']
        close_position = config['close_position']
        return int(round(
            open_position + grasp_value * (close_position - open_position)
        ))

    @staticmethod
    def _position_to_grasp(position: int, config):
        """Normalize position feedback so open is 0.0 and closed is 1.0."""
        open_position = config['open_position']
        close_position = config['close_position']
        grasp_value = (
            (float(position) - open_position)
            / (close_position - open_position)
        )
        return min(max(grasp_value, 0.0), 1.0)

    def hand_grasp_callback(self, msg: Float32MultiArray):
        if not msg.data or len(msg.data) != 2:
            self.get_logger().warn(f"接收到的数据长度不足, 当前 side={self.side}, len={len(msg.data)}")
            return

        with self._lock:
            self._queue_grasp('left', msg.data[0])
            self._queue_grasp('right', msg.data[1])

    def left_grasp_callback(self, msg: Float32):
        with self._lock:
            self._queue_grasp('left', msg.data)

    def _queue_grasp(self, side, value):
        if not getattr(self, f'enable_{side}'):
            return
        try:
            target = self._grasp_to_target(value, getattr(self, f'{side}_config'))
        except (TypeError, ValueError) as error:
            self.get_logger().warn(f'{side} 夹爪目标无效: {error}')
            return
        setattr(self, f'_target_{side}', target)
        self._command_ids[side] += 1

    def control_loop(self):
        now = time.monotonic()
        for side, label in (('left', '左手'), ('right', '右手')):
            gripper = getattr(self, f'gripper_{side}')
            if not getattr(self, f'enable_{side}') or gripper is None:
                continue
            with self._lock:
                target = getattr(self, f'_target_{side}')
                sent_target = getattr(self, f'_sent_{side}')
                last_send = getattr(self, f'_last_send_{side}')
                command_id = self._command_ids[side]
                if target is not None and target == sent_target:
                    # A repeated identical target is acknowledged without
                    # retriggering hardware (preserves high-frequency control).
                    self._sent_command_ids[side] = command_id
                    continue
            if target is None or now - last_send < self.min_cmd_interval:
                continue
            sent = self._send_gripper_command(
                gripper, target, getattr(self, f'{side}_config'), side_name=label,
            )
            with self._lock:
                setattr(self, f'_last_send_{side}', now)
                if sent:
                    setattr(self, f'_sent_{side}', target)
                    self._sent_command_ids[side] = command_id
                    self._motion_sent_at[side] = time.monotonic()

    def _send_gripper_command(
        self, gripper: GripperInstance, position: int,
        config, side_name: str
    ):
        try:
            sent = gripper.move_to_position(
                position,
                config['speed'],
                config['force'],
                config['acceleration'],
                config['deceleration'],
            )

            if sent:
                self.get_logger().debug(
                    f'已写入运动指令: {side_name} -> {position}'
                )

            return bool(sent)

        except Exception as e:
            self.get_logger().error(
                f"{side_name} 下发失败: {e}"
            )
            return False

    def poll_warnings(self):
        if self.enable_left and self.gripper_left is not None:
            try:
                self.gripper_left.detect_warnings()
            except Exception as e:
                self.get_logger().warn(f"左手报警读取失败: {e}")

        if self.enable_right and self.gripper_right is not None:
            try:
                self.gripper_right.detect_warnings()
            except Exception as e:
                self.get_logger().warn(f"右手报警读取失败: {e}")

    def pub_hands_state(self):
        feedback = {side: self._read_hand_feedback(side) for side in ('left', 'right')}
        msg = Float32MultiArray()
        # Preserve the existing position topic for other consumers.
        msg.data = [float(feedback[side]['position']) for side in ('left', 'right')]
        self.hands_pub.publish(msg)
        status_msg = String()
        status_msg.data = json.dumps(feedback, allow_nan=False)
        self.hands_status_pub.publish(status_msg)

    def _read_hand_feedback(self, side):
        gripper = getattr(self, f'gripper_{side}')
        config = getattr(self, f'{side}_config')
        with self._lock:
            command_id = self._command_ids[side]
            sent_id = self._sent_command_ids[side]
            target = getattr(self, f'_sent_{side}')
            sent_at = self._motion_sent_at[side]
        result = {
            'valid': False,
            # Command/read validity independent of alarms. Consumers may apply
            # a local alarm policy without accepting stale or failed feedback.
            'feedback_valid': False,
            'model': gripper.model if gripper is not None else None,
            'command_id': command_id,
            'target': None if target is None else self._position_to_grasp(target, config),
            'target_force': config['force'],
            'position': 0.0,
            'position_reached': False,
            'torque_reached': False,
            'ready': False,
            'alarm': 0,
        }
        if not getattr(self, f'enable_{side}') or gripper is None:
            return result
        try:
            with gripper.lock:
                result['position'] = self._position_to_grasp(gripper.read_position(), config)
                status = gripper.read_motion_status()
            result.update(status)
            with self._lock:
                same_command = (
                    command_id == self._command_ids[side]
                    and sent_id == self._sent_command_ids[side]
                )
            result['feedback_valid'] = bool(
                same_command and command_id == sent_id and target is not None
                and time.monotonic() - sent_at >= self.status_settle_time
                and gripper.safe
            )
            result['valid'] = result['feedback_valid'] and result['alarm'] == 0
        except Exception as exc:
            result['error'] = str(exc)
            self.get_logger().warn(f"读取 {side} 夹爪位置/到达状态失败: {exc}")
        return result


def main(args=None):
    rclpy.init(args=args)
    node = GripperController()

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
