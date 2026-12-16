#!/usr/bin/env python3

import math
import os
import struct

import rclpy
import yaml
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def read_pgm(path):
    with open(path, "rb") as f:
        magic = f.readline().strip()
        if magic not in (b"P2", b"P5"):
            raise ValueError(f"Unsupported pgm format: {path}")

        tokens = []
        while len(tokens) < 3:
            line = f.readline()
            if not line:
                raise ValueError(f"Incomplete pgm header: {path}")
            line = line.split(b"#", 1)[0]
            tokens.extend(line.split())

        width = int(tokens[0])
        height = int(tokens[1])
        max_value = int(tokens[2])
        pixel_count = width * height

        if magic == b"P5":
            if max_value < 256:
                data = list(f.read(pixel_count))
            else:
                raw = f.read(pixel_count * 2)
                data = list(struct.unpack(f">{pixel_count}H", raw))
        else:
            raw_tokens = []
            for line in f:
                line = line.split(b"#", 1)[0]
                raw_tokens.extend(line.split())
            data = [int(v) for v in raw_tokens[:pixel_count]]

        if len(data) != pixel_count:
            raise ValueError(f"PGM pixel count mismatch: expected {pixel_count}, got {len(data)}")

        if max_value != 255:
            data = [int(round(v * 255.0 / max_value)) for v in data]

        return width, height, data


def yaw_to_quaternion(yaw):
    half = yaw * 0.5
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(half)
    q.w = math.cos(half)
    return q


class InflatedMapPublisher(Node):
    def __init__(self):
        super().__init__("inflated_map_publisher")
        self.declare_parameter("map_yaml", "")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("inflated_topic", "/global_costmap_node/costmap")
        self.declare_parameter("inflation_radius", 0.3)
        self.declare_parameter("publish_rate", 1.0)

        map_yaml = self.get_parameter("map_yaml").get_parameter_value().string_value
        if not map_yaml:
            raise RuntimeError("map_yaml parameter is required")

        self.map_msg, self.inflated_msg = self.load_messages(map_yaml)

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_pub = self.create_publisher(
            OccupancyGrid,
            self.get_parameter("map_topic").get_parameter_value().string_value,
            qos,
        )
        self.inflated_pub = self.create_publisher(
            OccupancyGrid,
            self.get_parameter("inflated_topic").get_parameter_value().string_value,
            qos,
        )

        rate = self.get_parameter("publish_rate").get_parameter_value().double_value
        self.timer = self.create_timer(1.0 / max(rate, 0.1), self.publish_maps)
        self.publish_maps()

        self.get_logger().info(
            "publishing inflated map: topic=%s size=%dx%d resolution=%.3f"
            % (
                self.get_parameter("inflated_topic").get_parameter_value().string_value,
                self.inflated_msg.info.width,
                self.inflated_msg.info.height,
                self.inflated_msg.info.resolution,
            )
        )

    def load_messages(self, map_yaml):
        map_yaml = os.path.expanduser(map_yaml)
        with open(map_yaml, "r") as f:
            config = yaml.safe_load(f) or {}

        image_path = config["image"]
        if not os.path.isabs(image_path):
            image_path = os.path.join(os.path.dirname(map_yaml), image_path)

        width, height, pixels = read_pgm(image_path)
        resolution = float(config.get("resolution", 0.05))
        origin = config.get("origin", [0.0, 0.0, 0.0])
        negate = int(config.get("negate", 0))
        occupied_thresh = float(config.get("occupied_thresh", 0.65))
        free_thresh = float(config.get("free_thresh", 0.196))
        frame_id = self.get_parameter("frame_id").get_parameter_value().string_value

        base = OccupancyGrid()
        base.header.frame_id = frame_id
        base.info.resolution = resolution
        base.info.width = width
        base.info.height = height
        base.info.origin.position.x = float(origin[0])
        base.info.origin.position.y = float(origin[1])
        base.info.origin.position.z = 0.0
        base.info.origin.orientation = yaw_to_quaternion(float(origin[2]) if len(origin) > 2 else 0.0)

        data = []
        occupied = []
        for y in range(height):
            image_y = height - y - 1
            row_start = image_y * width
            for x in range(width):
                pixel = pixels[row_start + x]
                occ_prob = pixel / 255.0 if negate else (255 - pixel) / 255.0
                if occ_prob > occupied_thresh:
                    data.append(100)
                    occupied.append((x, y))
                elif occ_prob < free_thresh:
                    data.append(0)
                else:
                    data.append(-1)

        base.data = data

        inflated = OccupancyGrid()
        inflated.header.frame_id = frame_id
        inflated.info = base.info
        inflated.data = self.inflate(data, occupied, width, height, resolution)
        return base, inflated

    def inflate(self, data, occupied, width, height, resolution):
        radius = self.get_parameter("inflation_radius").get_parameter_value().double_value
        cell_radius = max(0, int(math.ceil(radius / resolution)))
        inflated = [0 if value >= 0 else -1 for value in data]
        if cell_radius == 0:
            for index in (y * width + x for x, y in occupied):
                inflated[index] = 100
            return inflated

        for x, y in occupied:
            min_y = max(0, y - cell_radius)
            max_y = min(height - 1, y + cell_radius)
            min_x = max(0, x - cell_radius)
            max_x = min(width - 1, x + cell_radius)
            for yy in range(min_y, max_y + 1):
                row = yy * width
                for xx in range(min_x, max_x + 1):
                    inflated[row + xx] = 100
        return inflated

    def publish_maps(self):
        now = self.get_clock().now().to_msg()
        self.map_msg.header.stamp = now
        self.inflated_msg.header.stamp = now
        self.map_pub.publish(self.map_msg)
        self.inflated_pub.publish(self.inflated_msg)


def main():
    rclpy.init()
    node = InflatedMapPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
