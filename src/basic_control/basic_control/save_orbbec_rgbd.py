#!/usr/bin/env python3
import argparse
import csv
import time
from pathlib import Path

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args

from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from message_filters import Subscriber, ApproximateTimeSynchronizer


class OrbbecRGBDSaver(Node):
    def __init__(self, args):
        super().__init__("orbbec_rgbd_saver")

        self.color_topic = args.color_topic
        self.depth_topic = args.depth_topic
        self.duration = args.duration
        self.save_every_n = args.save_every_n

        self.bridge = CvBridge()
        self.start_time = time.monotonic()
        self.count = 0
        self.saved_count = 0
        self.stopped = False

        timestamp = time.strftime("%Y%m%d_%H%M%S")
        self.output_dir = Path(args.output_dir).expanduser() / f"orbbec_rgbd_{timestamp}"
        self.color_dir = self.output_dir / "color"
        self.depth_dir = self.output_dir / "depth"
        self.npy_dir = self.output_dir / "depth_npy"

        self.color_dir.mkdir(parents=True, exist_ok=True)
        self.depth_dir.mkdir(parents=True, exist_ok=True)
        self.npy_dir.mkdir(parents=True, exist_ok=True)

        self.csv_path = self.output_dir / "index.csv"
        self.csv_file = open(self.csv_path, "w", newline="")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "index",
            "color_stamp",
            "depth_stamp",
            "color_file",
            "depth_png_file",
            "depth_npy_file",
        ])

        self.get_logger().info(f"Color topic: {self.color_topic}")
        self.get_logger().info(f"Depth topic: {self.depth_topic}")
        self.get_logger().info(f"Output dir: {self.output_dir}")
        self.get_logger().info(f"Duration: {self.duration} s")

        self.color_sub = Subscriber(
            self,
            Image,
            self.color_topic,
            qos_profile=qos_profile_sensor_data,
        )

        self.depth_sub = Subscriber(
            self,
            Image,
            self.depth_topic,
            qos_profile=qos_profile_sensor_data,
        )

        # 近似时间同步，允许 RGB 和 Depth 时间戳有小误差
        self.sync = ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub],
            queue_size=30,
            slop=0.1,
        )
        self.sync.registerCallback(self.rgbd_callback)

        self.timer = self.create_timer(0.5, self.check_timeout)

    def msg_stamp_to_str(self, msg):
        return f"{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}"

    def check_timeout(self):
        if self.stopped:
            return

        elapsed = time.monotonic() - self.start_time
        if elapsed >= self.duration:
            self.stopped = True
            self.csv_file.close()
            self.get_logger().info(
                f"Finished. Saved {self.saved_count} RGB-D pairs to {self.output_dir}"
            )
            rclpy.shutdown()

    def rgbd_callback(self, color_msg, depth_msg):
        if self.stopped:
            return

        self.count += 1

        if self.count % self.save_every_n != 0:
            return

        elapsed = time.monotonic() - self.start_time
        if elapsed > self.duration:
            return

        try:
            # 彩色图转成 OpenCV BGR 格式
            color_img = self.bridge.imgmsg_to_cv2(
                color_msg,
                desired_encoding="bgr8",
            )

            # 深度图保持原始格式，一般是 uint16，单位通常是 mm
            depth_img = self.bridge.imgmsg_to_cv2(
                depth_msg,
                desired_encoding="passthrough",
            )

        except Exception as e:
            self.get_logger().error(f"cv_bridge convert failed: {e}")
            return

        if depth_img.ndim == 3:
            depth_img = depth_img[:, :, 0]

        # 如果深度图是 float32，通常单位是米，这里转成 mm 保存为 16-bit PNG
        if depth_img.dtype == np.float32 or depth_img.dtype == np.float64:
            depth_raw = depth_img.copy()
            depth_png = np.nan_to_num(depth_img, nan=0.0, posinf=0.0, neginf=0.0)
            depth_png = np.clip(depth_png * 1000.0, 0, 65535).astype(np.uint16)
        else:
            depth_raw = depth_img.copy()
            depth_png = depth_img.astype(np.uint16)

        color_stamp = self.msg_stamp_to_str(color_msg)
        depth_stamp = self.msg_stamp_to_str(depth_msg)

        idx = self.saved_count
        filename_base = f"{idx:06d}"

        color_path = self.color_dir / f"{filename_base}_color.png"
        depth_png_path = self.depth_dir / f"{filename_base}_depth.png"
        depth_npy_path = self.npy_dir / f"{filename_base}_depth.npy"

        ok_color = cv2.imwrite(str(color_path), color_img)
        ok_depth = cv2.imwrite(str(depth_png_path), depth_png)
        np.save(str(depth_npy_path), depth_raw)

        if not ok_color or not ok_depth:
            self.get_logger().error(f"Failed to save image index {idx}")
            return

        self.csv_writer.writerow([
            idx,
            color_stamp,
            depth_stamp,
            str(color_path),
            str(depth_png_path),
            str(depth_npy_path),
        ])
        self.csv_file.flush()

        self.saved_count += 1

        if self.saved_count % 30 == 0:
            self.get_logger().info(f"Saved {self.saved_count} RGB-D pairs")


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--color-topic",
        default="/top/top/color/image_rect",
        help="RGB image topic",
    )

    parser.add_argument(
        "--depth-topic",
        default="/top/top/depth/image_raw",
        help="Depth image topic",
    )

    parser.add_argument(
        "--output-dir",
        default="~/orbbec_capture",
        help="Output directory",
    )

    parser.add_argument(
        "--duration",
        type=float,
        default=60.0,
        help="Recording duration in seconds",
    )

    parser.add_argument(
        "--save-every-n",
        type=int,
        default=1,
        help="Save every N synchronized frames",
    )

    args = parser.parse_args(remove_ros_args()[1:])

    rclpy.init()
    node = OrbbecRGBDSaver(args)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if not node.csv_file.closed:
            node.csv_file.close()
        node.destroy_node()


if __name__ == "__main__":
    main()