import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from ros2_aruco_interfaces.msg import ArucoMarkers

class ArucoTfPublisher(Node):
    def __init__(self):
        super().__init__('aruco_tf_publisher')
        self.declare_parameter('target_id', 582)
        self.declare_parameter('marker_frame', 'aruco_marker_582')
        self.declare_parameter('markers_topic', '/aruco_markers')
        self.declare_parameter('camera_frame', '')

        self.target_id = self.get_parameter('target_id').value
        self.marker_frame = self.get_parameter('marker_frame').value
        self.camera_frame = self.get_parameter('camera_frame').value
        markers_topic = self.get_parameter('markers_topic').value

        self.br = TransformBroadcaster(self)
        self.sub = self.create_subscription(
            ArucoMarkers,
            markers_topic,
            self.callback,
            10
        )

    def callback(self, msg):
        if self.target_id not in msg.marker_ids:
            return

        idx = list(msg.marker_ids).index(self.target_id)
        pose = msg.poses[idx]

        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self.camera_frame or msg.header.frame_id
        # t.header.frame_id = "left_color_optical_frame"
        t.child_frame_id = self.marker_frame

        t.transform.translation.x = pose.position.x
        t.transform.translation.y = pose.position.y
        t.transform.translation.z = pose.position.z

        t.transform.rotation.x = pose.orientation.x
        t.transform.rotation.y = pose.orientation.y
        t.transform.rotation.z = pose.orientation.z
        t.transform.rotation.w = pose.orientation.w

        self.br.sendTransform(t)

rclpy.init()
node = ArucoTfPublisher()
rclpy.spin(node)
node.destroy_node()
rclpy.shutdown()
