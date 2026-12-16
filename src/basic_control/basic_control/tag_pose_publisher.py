import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener


def transform_to_pose_stamped(transform_stamped):
    pose = PoseStamped()
    pose.header.stamp = transform_stamped.header.stamp
    pose.header.frame_id = transform_stamped.header.frame_id
    pose.pose.position.x = transform_stamped.transform.translation.x
    pose.pose.position.y = transform_stamped.transform.translation.y
    pose.pose.position.z = transform_stamped.transform.translation.z
    pose.pose.orientation = transform_stamped.transform.rotation
    return pose


class TagPosePublisher(Node):
    def __init__(self):
        super().__init__("tag_pose_publisher")

        self.parent_frame = self.declare_parameter("parent_frame", "base_link").value
        self.tag_frames = self.declare_parameter(
            "tag_frames",
            ["tag_top_9", "tag_top_10", "tag_top_11"],
        ).value
        self.publish_rate = float(self.declare_parameter("publish_rate", 10.0).value)

        self.tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pose_publishers = {}
        for tag_frame in self.tag_frames:
            topic = f"/{tag_frame}/pose_in_base_link"
            self.pose_publishers[tag_frame] = self.create_publisher(PoseStamped, topic, 10)
            self.get_logger().info(f"publish {self.parent_frame} -> {tag_frame} on {topic}")

        timer_period = 1.0 / self.publish_rate
        self.create_timer(timer_period, self._on_timer)

    def _on_timer(self):
        for tag_frame in self.tag_frames:
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.parent_frame,
                    tag_frame,
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.01),
                )
            except TransformException as exc:
                self.get_logger().debug(
                    f"waiting for {self.parent_frame} -> {tag_frame}: {exc}"
                )
                continue

            pose = transform_to_pose_stamped(transform)
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = self.parent_frame
            self.pose_publishers[tag_frame].publish(pose)


def main(args=None):
    rclpy.init(args=args)
    node = TagPosePublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()