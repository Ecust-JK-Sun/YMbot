import math

import rclpy
from rclpy.node import Node

from tf2_ros import Buffer, TransformListener, TransformException


class EESpeedMonitor(Node):

    def __init__(self):
        super().__init__("ee_speed_monitor")

        # 参数
        self.declare_parameter("base_frame", "Body_Link5")
        self.declare_parameter("left_frame", "Left_Arm_Link8")
        self.declare_parameter("right_frame", "Right_Arm_Link8")
        self.declare_parameter("rate", 50.0)

        self.base = self.get_parameter("base_frame").value
        self.left = self.get_parameter("left_frame").value
        self.right = self.get_parameter("right_frame").value
        rate = self.get_parameter("rate").value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.prev_left = None
        self.prev_right = None
        self.prev_time = None

        self.max_left_speed = 0.0
        self.max_right_speed = 0.0

        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

        self.get_logger().info("EE Speed Monitor Started.")

    def get_position(self, child_frame):

        tf = self.tf_buffer.lookup_transform(
            self.base,
            child_frame,
            rclpy.time.Time())

        t = tf.transform.translation

        return (t.x, t.y, t.z)

    @staticmethod
    def calc_speed(p1, p2, dt):

        dx = p2[0] - p1[0]
        dy = p2[1] - p1[1]
        dz = p2[2] - p1[2]

        return math.sqrt(dx * dx + dy * dy + dz * dz) / dt

    def timer_callback(self):

        try:
            left = self.get_position(self.left)
            right = self.get_position(self.right)

        except TransformException:
            return

        now = self.get_clock().now()

        if self.prev_time is None:
            self.prev_left = left
            self.prev_right = right
            self.prev_time = now
            return

        dt = (now - self.prev_time).nanoseconds * 1e-9

        if dt <= 0:
            return

        left_speed = self.calc_speed(self.prev_left, left, dt)
        right_speed = self.calc_speed(self.prev_right, right, dt)

        self.max_left_speed = max(self.max_left_speed, left_speed)
        self.max_right_speed = max(self.max_right_speed, right_speed)

        self.get_logger().info(
            f"Left: {left_speed:.3f} m/s "
            f"(max {self.max_left_speed:.3f}) | "
            f"Right: {right_speed:.3f} m/s "
            f"(max {self.max_right_speed:.3f})"
        )

        self.prev_left = left
        self.prev_right = right
        self.prev_time = now

    def destroy_node(self):

        self.get_logger().info("===========================")
        self.get_logger().info(f"Left Max Speed : {self.max_left_speed:.3f} m/s")
        self.get_logger().info(f"Right Max Speed: {self.max_right_speed:.3f} m/s")
        self.get_logger().info("===========================")

        super().destroy_node()


def main():

    rclpy.init()

    node = EESpeedMonitor()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()