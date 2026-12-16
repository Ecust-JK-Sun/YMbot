#!/usr/bin/env python3
import csv
import math
import os
import time
from typing import Dict, List, Optional

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class FusionVisionGraspTFPublisher(Node):
    """
    读取 FusionVision 实时覆盖写入的 CSV，并发布相机光学坐标系下的动态 TF：

        top_color_optical_frame -> box1_center
        top_color_optical_frame -> box1_bottom_center
        top_color_optical_frame -> box1_left_grasp
        top_color_optical_frame -> box1_right_grasp

    CSV 每次只保留最新结果。如果当前文件包含多个检测结果，
    则选择 class_name 匹配且置信度最高的一行作为 box1。
    """

    REQUIRED_COLUMNS = (
        "class_name",
        "confidence",
        "center_x_m",
        "center_y_m",
        "center_z_m",
        "center_qx",
        "center_qy",
        "center_qz",
        "center_qw",
        # "bottom_center_x_m",
        # "bottom_center_y_m",
        # "bottom_center_z_m",
        # "bottom_qx",
        # "bottom_qy",
        # "bottom_qz",
        # "bottom_qw",
        # "left_grasp_x_m",
        # "left_grasp_y_m",
        # "left_grasp_z_m",
        # "left_grasp_qx",
        # "left_grasp_qy",
        # "left_grasp_qz",
        # "left_grasp_qw",
        # "right_grasp_x_m",
        # "right_grasp_y_m",
        # "right_grasp_z_m",
        # "right_grasp_qx",
        # "right_grasp_qy",
        # "right_grasp_qz",
        # "right_grasp_qw",
    )

    def __init__(self) -> None:
        super().__init__("fusionvision_grasp_tf_publisher")

        self.csv_path = str(
            self.declare_parameter("csv_path", "").value
        )
        self.camera_frame = str(
            self.declare_parameter(
                "camera_frame",
                "top_color_optical_frame",
            ).value
        )
        self.center_frame = str(
            self.declare_parameter(
                "center_frame",
                "cup_center",
            ).value
        )
        self.bottom_center_frame = str(
            self.declare_parameter(
                "bottom_center_frame",
                "box1_bottom_center",
            ).value
        )
        self.left_frame = str(
            self.declare_parameter(
                "left_frame",
                "box1_left_grasp",
            ).value
        )
        self.right_frame = str(
            self.declare_parameter(
                "right_frame",
                "box1_right_grasp",
            ).value
        )

        self.target_class = str(
            self.declare_parameter(
                "target_class",
                "box",
            ).value
        )
        self.confidence_threshold = float(
            self.declare_parameter(
                "confidence_threshold",
                0.70,
            ).value
        )
        self.max_file_age = float(
            self.declare_parameter(
                "max_file_age",
                1.0,
            ).value
        )
        self.timer_period = float(
            self.declare_parameter(
                "timer_period",
                0.05,
            ).value
        )

        if not self.csv_path:
            raise RuntimeError("参数 csv_path 不能为空")

        if self.timer_period <= 0.0:
            raise RuntimeError("timer_period 必须大于 0")

        self.tf_broadcaster = TransformBroadcaster(self)
        self.last_error: Optional[str] = None
        self.last_selected_confidence: Optional[float] = None

        self.create_timer(self.timer_period, self._on_timer)

        self.get_logger().info(
            "FusionVision CSV-TF 桥接节点已启动："
            f"csv={self.csv_path}, "
            f"camera_frame={self.camera_frame}, "
            f"bottom_center_frame={self.bottom_center_frame}, "
            f"target_class={self.target_class}, "
            f"confidence_threshold={self.confidence_threshold:.2f}, "
            f"max_file_age={self.max_file_age:.2f}s"
        )

    @staticmethod
    def _parse_float(row: Dict[str, str], key: str) -> float:
        if key not in row:
            raise KeyError(f"CSV 缺少字段: {key}")

        raw = row[key]
        if raw is None or not raw.strip():
            raise ValueError(f"CSV 字段为空: {key}")

        value = float(raw)
        if not math.isfinite(value):
            raise ValueError(f"{key} 不是有限数: {value}")

        return value

    def _read_current_rows(self) -> List[Dict[str, str]]:
        if not os.path.isfile(self.csv_path):
            raise FileNotFoundError(f"找不到 CSV: {self.csv_path}")

        file_age = time.time() - os.path.getmtime(self.csv_path)

        # max_file_age <= 0 时，不检查 CSV 修改时间。
        # 用于 YOLO 暂停后继续使用最后一次有效位姿。
        if self.max_file_age > 0.0 and file_age > self.max_file_age:
            raise RuntimeError(
                f"CSV 已过期: age={file_age:.3f}s "
                f"> max_file_age={self.max_file_age:.3f}s"
            )

        # FusionVision 可能正在覆盖写文件。
        # 若恰好读到空文件或半行，本次回调报错即可，下一周期会自动重试。
        with open(
            self.csv_path,
            "r",
            encoding="utf-8-sig",
            newline="",
        ) as csv_file:
            reader = csv.DictReader(csv_file)

            if reader.fieldnames is None:
                raise RuntimeError("CSV 没有表头，可能正在写入")

            missing_columns = [
                key
                for key in self.REQUIRED_COLUMNS
                if key not in reader.fieldnames
            ]
            if missing_columns:
                raise RuntimeError(
                    "CSV 缺少字段: " + ", ".join(missing_columns)
                )

            rows = [
                row
                for row in reader
                if row and any(
                    value is not None and value.strip()
                    for value in row.values()
                )
            ]

        if not rows:
            raise RuntimeError("CSV 当前没有检测结果，可能正在写入或未识别到箱子")

        return rows

    def _select_current_detection(self) -> Dict[str, str]:
        rows = self._read_current_rows()
        candidates = []

        for row in rows:
            class_name = row.get("class_name", "").strip()
            if class_name != self.target_class:
                continue

            confidence = self._parse_float(row, "confidence")
            if confidence < self.confidence_threshold:
                continue

            candidates.append((confidence, row))

        if not candidates:
            raise RuntimeError(
                f"当前 CSV 中没有 class_name={self.target_class} 且 "
                f"confidence>={self.confidence_threshold:.2f} 的检测结果"
            )

        # CSV 只保存最新一帧；如果当前帧有多个箱子，先选择置信度最高者作为 box1。
        confidence, selected_row = max(
            candidates,
            key=lambda item: item[0],
        )
        self.last_selected_confidence = confidence
        return selected_row

    @staticmethod
    def _normalize_quaternion(
        qx: float,
        qy: float,
        qz: float,
        qw: float,
    ):
        norm = math.sqrt(
            qx * qx
            + qy * qy
            + qz * qz
            + qw * qw
        )
        if norm < 1e-8:
            raise ValueError("四元数模长接近 0")

        return (
            qx / norm,
            qy / norm,
            qz / norm,
            qw / norm,
        )

    def _make_transform(
        self,
        stamp,
        child_frame: str,
        x: float,
        y: float,
        z: float,
        qx: float,
        qy: float,
        qz: float,
        qw: float,
    ) -> TransformStamped:
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.camera_frame
        transform.child_frame_id = child_frame

        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = z

        transform.transform.rotation.x = qx
        transform.transform.rotation.y = qy
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw

        return transform


    def _on_timer(self) -> None:
        try:
            row = self._select_current_detection()
            stamp = self.get_clock().now().to_msg()

            center_quaternion = self._normalize_quaternion(
                self._parse_float(row, "center_qx"),
                self._parse_float(row, "center_qy"),
                self._parse_float(row, "center_qz"),
                self._parse_float(row, "center_qw"),
            )

            center_tf = self._make_transform(
                stamp=stamp,
                child_frame=self.center_frame,
                x=self._parse_float(row, "center_x_m"),
                y=self._parse_float(row, "center_y_m"),
                z=self._parse_float(row, "center_z_m"),
                qx=center_quaternion[0],
                qy=center_quaternion[1],
                qz=center_quaternion[2],
                qw=center_quaternion[3],
            )

            self.tf_broadcaster.sendTransform(center_tf)

            if self.last_error is not None:
                self.get_logger().info(
                    "CSV 数据恢复，继续发布 cup_center TF"
                )
                self.last_error = None

        except Exception as exc:
            error = str(exc)

            if error != self.last_error:
                self.get_logger().warn(
                    f"本周期不发布 cup_center TF: {error}"
                )
                self.last_error = error

    # def _on_timer(self) -> None:
    #     try:
    #         row = self._select_current_detection()
    #         stamp = self.get_clock().now().to_msg()

    #         center_tf = self._make_transform(
    #             stamp=stamp,
    #             child_frame=self.center_frame,
    #             x=self._parse_float(row, "center_x_m"),
    #             y=self._parse_float(row, "center_y_m"),
    #             z=self._parse_float(row, "center_z_m"),
    #             qx=0.0,
    #             qy=0.0,
    #             qz=0.0,
    #             qw=1.0,
    #         )

    #         bottom_quaternion = self._normalize_quaternion(
    #             self._parse_float(row, "bottom_qx"),
    #             self._parse_float(row, "bottom_qy"),
    #             self._parse_float(row, "bottom_qz"),
    #             self._parse_float(row, "bottom_qw"),
    #         )
    #         bottom_center_tf = self._make_transform(
    #             stamp=stamp,
    #             child_frame=self.bottom_center_frame,
    #             x=self._parse_float(row, "bottom_center_x_m"),
    #             y=self._parse_float(row, "bottom_center_y_m"),
    #             z=self._parse_float(row, "bottom_center_z_m"),
    #             qx=bottom_quaternion[0],
    #             qy=bottom_quaternion[1],
    #             qz=bottom_quaternion[2],
    #             qw=bottom_quaternion[3],
    #         )

    #         left_quaternion = self._normalize_quaternion(
    #             self._parse_float(row, "left_grasp_qx"),
    #             self._parse_float(row, "left_grasp_qy"),
    #             self._parse_float(row, "left_grasp_qz"),
    #             self._parse_float(row, "left_grasp_qw"),
    #         )
    #         left_tf = self._make_transform(
    #             stamp=stamp,
    #             child_frame=self.left_frame,
    #             x=self._parse_float(row, "left_grasp_x_m"),
    #             y=self._parse_float(row, "left_grasp_y_m"),
    #             z=self._parse_float(row, "left_grasp_z_m"),
    #             qx=left_quaternion[0],
    #             qy=left_quaternion[1],
    #             qz=left_quaternion[2],
    #             qw=left_quaternion[3],
    #         )

    #         right_quaternion = self._normalize_quaternion(
    #             self._parse_float(row, "right_grasp_qx"),
    #             self._parse_float(row, "right_grasp_qy"),
    #             self._parse_float(row, "right_grasp_qz"),
    #             self._parse_float(row, "right_grasp_qw"),
    #         )
    #         right_tf = self._make_transform(
    #             stamp=stamp,
    #             child_frame=self.right_frame,
    #             x=self._parse_float(row, "right_grasp_x_m"),
    #             y=self._parse_float(row, "right_grasp_y_m"),
    #             z=self._parse_float(row, "right_grasp_z_m"),
    #             qx=right_quaternion[0],
    #             qy=right_quaternion[1],
    #             qz=right_quaternion[2],
    #             qw=right_quaternion[3],
    #         )

    #         self.tf_broadcaster.sendTransform(
    #             [
    #                 center_tf,
    #                 bottom_center_tf,
    #                 left_tf,
    #                 right_tf,
    #             ]
    #         )

    #         if self.last_error is not None:
    #             self.get_logger().info(
    #                 "CSV 数据恢复，继续发布抓取 TF；"
    #                 f"当前置信度={self.last_selected_confidence:.3f}"
    #             )
    #             self.last_error = None

    #     except Exception as exc:
    #         error = str(exc)

    #         # 避免 20 Hz 重复刷同一条警告。
    #         if error != self.last_error:
    #             self.get_logger().warn(
    #                 f"本周期不发布抓取 TF: {error}"
    #             )
    #             self.last_error = error


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FusionVisionGraspTFPublisher()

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
