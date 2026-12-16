#!/usr/bin/env python3
import json
import math
import os
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Float32


class AnydexGraspJsonPublisher(Node):
    """Publish the latest valid AnyDex grasp stored in a JSON file."""

    def __init__(self) -> None:
        super().__init__("anydex_grasp_json_publisher")

        self.json_path = str(
            self.declare_parameter(
                "json_path",
                "/home/ymzz/Fusionvision_cup/grasp_results/"
                "latest_grasp.json",
            ).value
        )
        self.pose_topic = str(
            self.declare_parameter(
                "pose_topic",
                "/anydexgrasp/two_finger_pose",
            ).value
        )
        self.width_topic = str(
            self.declare_parameter(
                "width_topic",
                "/anydexgrasp/gripper_close_width",
            ).value
        )
        self.publish_rate = float(
            self.declare_parameter("publish_rate", 10.0).value
        )
        self.file_check_period = float(
            self.declare_parameter("file_check_period", 0.5).value
        )

        if not self.json_path:
            raise RuntimeError("参数 json_path 不能为空")
        if self.publish_rate <= 0.0:
            raise RuntimeError("参数 publish_rate 必须大于 0")
        if self.file_check_period <= 0.0:
            raise RuntimeError("参数 file_check_period 必须大于 0")

        self.pose_publisher = self.create_publisher(
            PoseStamped,
            self.pose_topic,
            10,
        )
        self.width_publisher = self.create_publisher(
            Float32,
            self.width_topic,
            10,
        )

        self.cached_frame_id: Optional[str] = None
        self.cached_position: Optional[Tuple[float, float, float]] = None
        self.cached_quaternion: Optional[
            Tuple[float, float, float, float]
        ] = None
        self.cached_width: Optional[float] = None
        self.last_file_signature: Optional[Tuple[int, int]] = None
        self.last_error: Optional[str] = None

        # Load immediately, then keep checking for occasional file updates.
        self._load_json_if_changed(force=True)
        self.file_timer = self.create_timer(
            self.file_check_period,
            self._check_file,
        )
        self.publish_timer = self.create_timer(
            1.0 / self.publish_rate,
            self._publish_cached_grasp,
        )

        self.get_logger().info(
            "AnyDex JSON publisher started: "
            f"json={self.json_path}, "
            f"pose_topic={self.pose_topic}, "
            f"width_topic={self.width_topic}, "
            f"publish_rate={self.publish_rate:.1f} Hz"
        )

    @staticmethod
    def _parse_vector(value, name: str, length: int) -> Tuple[float, ...]:
        if not isinstance(value, (list, tuple)) or len(value) != length:
            raise ValueError(f"{name} 必须是长度为 {length} 的数组")

        result = tuple(float(component) for component in value)
        if not all(math.isfinite(component) for component in result):
            raise ValueError(f"{name} 包含非有限数")
        return result

    def _read_json(self):
        with open(self.json_path, "r", encoding="utf-8") as json_file:
            data = json.load(json_file)

        if not isinstance(data, dict):
            raise ValueError("JSON 顶层必须是对象")
        if data.get("ok") is not True:
            raise ValueError("JSON 中 ok 不是 true，没有有效抓取结果")
        if data.get("status") != "grasp_found":
            raise ValueError(
                "JSON 中 status 不是 grasp_found，没有有效抓取结果"
            )

        frame_id = data.get("frame_id")
        if not isinstance(frame_id, str) or not frame_id.strip():
            raise ValueError("JSON 缺少有效的 frame_id")
        frame_id = frame_id.strip()

        pose = data.get("pose")
        if not isinstance(pose, dict):
            raise ValueError("JSON 缺少 pose 对象")

        position = self._parse_vector(
            pose.get("position_m"),
            "pose.position_m",
            3,
        )
        quaternion = self._parse_vector(
            pose.get("quaternion_xyzw"),
            "pose.quaternion_xyzw",
            4,
        )
        quaternion_norm = math.sqrt(
            sum(component * component for component in quaternion)
        )
        if quaternion_norm < 1e-8:
            raise ValueError("pose.quaternion_xyzw 的模长接近 0")
        quaternion = tuple(
            component / quaternion_norm for component in quaternion
        )

        width = float(pose.get("width_m"))
        if not math.isfinite(width) or width < 0.0:
            raise ValueError("pose.width_m 必须是非负有限数")

        request_id = str(data.get("request_id", ""))
        return frame_id, position, quaternion, width, request_id

    def _file_signature(self) -> Tuple[int, int]:
        stat_result = os.stat(self.json_path)
        return stat_result.st_mtime_ns, stat_result.st_size

    def _report_error(self, message: str) -> None:
        if message == self.last_error:
            return
        self.last_error = message
        self.get_logger().warn(message)

    def _load_json_if_changed(self, force: bool = False) -> None:
        try:
            signature = self._file_signature()
            if not force and signature == self.last_file_signature:
                return

            (
                frame_id,
                position,
                quaternion,
                width,
                request_id,
            ) = self._read_json()
        except (OSError, TypeError, ValueError, json.JSONDecodeError) as exc:
            self._report_error(f"读取抓取 JSON 失败: {exc}")
            return

        self.cached_frame_id = frame_id
        self.cached_position = position
        self.cached_quaternion = quaternion
        self.cached_width = width
        self.last_file_signature = signature
        self.last_error = None

        self.get_logger().info(
            "已加载抓取结果: "
            f"request_id={request_id or '<empty>'}, "
            f"frame_id={frame_id}, width={width:.6f} m"
        )

    def _check_file(self) -> None:
        self._load_json_if_changed()

    def _publish_cached_grasp(self) -> None:
        if (
            self.cached_frame_id is None
            or self.cached_position is None
            or self.cached_quaternion is None
            or self.cached_width is None
        ):
            return

        stamp = self.get_clock().now().to_msg()

        pose_message = PoseStamped()
        pose_message.header.stamp = stamp
        pose_message.header.frame_id = self.cached_frame_id
        pose_message.pose.position.x = self.cached_position[0]
        pose_message.pose.position.y = self.cached_position[1]
        pose_message.pose.position.z = self.cached_position[2]
        pose_message.pose.orientation.x = self.cached_quaternion[0]
        pose_message.pose.orientation.y = self.cached_quaternion[1]
        pose_message.pose.orientation.z = self.cached_quaternion[2]
        pose_message.pose.orientation.w = self.cached_quaternion[3]
        self.pose_publisher.publish(pose_message)

        width_message = Float32()
        width_message.data = self.cached_width
        self.width_publisher.publish(width_message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AnydexGraspJsonPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
