#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster


def quaternion_from_euler(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def make_transform(node, parent, child, xyz, rpy_rad):
    transform = TransformStamped()
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.header.frame_id = parent
    transform.child_frame_id = child
    transform.transform.translation.x = float(xyz[0])
    transform.transform.translation.y = float(xyz[1])
    transform.transform.translation.z = float(xyz[2])

    qx, qy, qz, qw = quaternion_from_euler(*rpy_rad)
    transform.transform.rotation.x = qx
    transform.transform.rotation.y = qy
    transform.transform.rotation.z = qz
    transform.transform.rotation.w = qw
    return transform


def main():
    rclpy.init()
    node = Node(
        "static_tf_from_params",
        allow_undeclared_parameters=True,
        automatically_declare_parameters_from_overrides=True,
    )

    if not node.has_parameter("lio.extrinsic.odom_robo"):
        node.declare_parameter(
            "lio.extrinsic.odom_robo",
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    odom_robo = node.get_parameter("lio.extrinsic.odom_robo").value

    if len(odom_robo) != 6:
        node.get_logger().error("Parameter lio.extrinsic.odom_robo must contain 6 values")
        rclpy.shutdown()
        return

    xyz = [float(v) for v in odom_robo[:3]]
    rpy_rad = [math.radians(float(v)) for v in odom_robo[3:6]]

    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(
        [
            make_transform(node, "robot", "imu", xyz, rpy_rad),
            make_transform(node, "map", "world", [0.0, 0.0, 2.0], [0.0, 0.0, 0.0]),
        ]
    )

    node.get_logger().info(
        f"Published static TF: map -> world, robot -> imu; odom_robo={odom_robo}"
    )
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
