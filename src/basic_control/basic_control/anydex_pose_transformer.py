import rclpy
import tf2_geometry_msgs  # noqa: F401

from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


class AnydexPoseTransformer(Node):
    def __init__(self):
        super().__init__('anydex_pose_transformer')

        self.input_topic = self.declare_parameter(
            'input_topic', '/anydexgrasp/inspire_pose'
        ).value
        self.output_topic = self.declare_parameter(
            'output_topic', '/anydexgrasp/inspire_pose_body'
        ).value
        self.target_frame = self.declare_parameter(
            'target_frame', 'Body_Link5'
        ).value
        self.use_latest_tf = self.declare_parameter(
            'use_latest_tf', True
        ).value
        self.publish_tf = self.declare_parameter(
            'publish_tf', True
        ).value
        self.child_frame_id = self.declare_parameter(
            'child_frame_id', 'anydex_grasp_pose'
        ).value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.pub = self.create_publisher(PoseStamped, self.output_topic, 10)
        self.sub = self.create_subscription(
            PoseStamped,
            self.input_topic,
            self.pose_cb,
            10,
        )

        self.get_logger().info(
            f'Transforming {self.input_topic} -> {self.output_topic}, target_frame={self.target_frame}'
        )
        
        self.freeze_first_pose = self.declare_parameter(
            'freeze_first_pose', True
        ).value

        self.republish_rate = float(
            self.declare_parameter('republish_rate', 10.0).value
)

        self.frozen_pose = None
        
        self.republish_timer = self.create_timer(
            1.0 / self.republish_rate,
            self.republish_frozen_pose,
        )
        
    def publish_pose_and_tf(self, pose):
        # 数值保持不变，只更新时间戳，避免信号过期
        pose.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(pose)

        if self.publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header = pose.header
            tf_msg.child_frame_id = self.child_frame_id

            tf_msg.transform.translation.x = pose.pose.position.x
            tf_msg.transform.translation.y = pose.pose.position.y
            tf_msg.transform.translation.z = pose.pose.position.z
            tf_msg.transform.rotation = pose.pose.orientation

            self.tf_broadcaster.sendTransform(tf_msg)
            
    def republish_frozen_pose(self):
        if self.frozen_pose is None:
            return

        self.publish_pose_and_tf(self.frozen_pose)

    def pose_cb(self, msg: PoseStamped):
        if self.freeze_first_pose and self.frozen_pose is not None:
            # 已经保存第一帧，忽略后续相机坐标消息
            return
        if not msg.header.frame_id:
            self.get_logger().warn('Received pose without header.frame_id')
            return

        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose

        if self.use_latest_tf:
            pose.header.stamp = Time().to_msg()

        try:
            out = self.tf_buffer.transform(
                pose,
                self.target_frame,
                timeout=Duration(seconds=0.1),
            )
        except TransformException as exc:
            self.get_logger().warn(f'Failed to transform pose: {exc}')
            return

        if self.freeze_first_pose:
            # 保存第一次成功转换到 Body_Link5 下的位姿
            self.frozen_pose = out

            self.get_logger().info(
                'First transformed grasp pose frozen in '
                f'{out.header.frame_id}'
            )

        self.publish_pose_and_tf(out)


def main(args=None):
    rclpy.init(args=args)
    node = AnydexPoseTransformer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()