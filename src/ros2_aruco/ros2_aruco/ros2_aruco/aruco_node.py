"""
This node locates Aruco AR markers in images and publishes their ids and poses.

Subscriptions:
   /camera/image_raw (sensor_msgs.msg.Image)
   /camera/camera_info (sensor_msgs.msg.CameraInfo)
   /camera/camera_info (sensor_msgs.msg.CameraInfo)

Published Topics:
    /aruco_poses (geometry_msgs.msg.PoseArray)
       Pose of all detected markers (suitable for rviz visualization)

    /aruco_markers (ros2_aruco_interfaces.msg.ArucoMarkers)
       Provides an array of all poses along with the corresponding
       marker ids.

Parameters
----------
    marker_size - size of the markers in meters (default .0625)
    aruco_dictionary_id - dictionary that was used to generate markers
                          (default DICT_5X5_250)
    image_topic - image topic to subscribe to (default /camera/image_raw)
    camera_info_topic - camera info topic to subscribe to
                         (default /camera/camera_info)

Author: Nathan Sprague
Version: 10/26/2020

"""

import rclpy
import rclpy.node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
import cv2
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseArray, Pose, TransformStamped
from tf2_ros import TransformBroadcaster
from ros2_aruco_interfaces.msg import ArucoMarkers
from rcl_interfaces.msg import ParameterDescriptor, ParameterType


def quaternion_from_rotation_matrix(rot_matrix):
    trace = np.trace(rot_matrix)
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * scale
        qx = (rot_matrix[2, 1] - rot_matrix[1, 2]) / scale
        qy = (rot_matrix[0, 2] - rot_matrix[2, 0]) / scale
        qz = (rot_matrix[1, 0] - rot_matrix[0, 1]) / scale
    elif rot_matrix[0, 0] > rot_matrix[1, 1] and rot_matrix[0, 0] > rot_matrix[2, 2]:
        scale = np.sqrt(1.0 + rot_matrix[0, 0] - rot_matrix[1, 1] - rot_matrix[2, 2]) * 2.0
        qw = (rot_matrix[2, 1] - rot_matrix[1, 2]) / scale
        qx = 0.25 * scale
        qy = (rot_matrix[0, 1] + rot_matrix[1, 0]) / scale
        qz = (rot_matrix[0, 2] + rot_matrix[2, 0]) / scale
    elif rot_matrix[1, 1] > rot_matrix[2, 2]:
        scale = np.sqrt(1.0 + rot_matrix[1, 1] - rot_matrix[0, 0] - rot_matrix[2, 2]) * 2.0
        qw = (rot_matrix[0, 2] - rot_matrix[2, 0]) / scale
        qx = (rot_matrix[0, 1] + rot_matrix[1, 0]) / scale
        qy = 0.25 * scale
        qz = (rot_matrix[1, 2] + rot_matrix[2, 1]) / scale
    else:
        scale = np.sqrt(1.0 + rot_matrix[2, 2] - rot_matrix[0, 0] - rot_matrix[1, 1]) * 2.0
        qw = (rot_matrix[1, 0] - rot_matrix[0, 1]) / scale
        qx = (rot_matrix[0, 2] + rot_matrix[2, 0]) / scale
        qy = (rot_matrix[1, 2] + rot_matrix[2, 1]) / scale
        qz = 0.25 * scale
    return qx, qy, qz, qw


class ArucoNode(rclpy.node.Node):
    def __init__(self):
        super().__init__("aruco_node")

        # Declare and read parameters
        self.declare_parameter(
            name="marker_size",
            value=0.0625,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE,
                description="Size of the markers in meters.",
            ),
        )

        self.declare_parameter(
            name="aruco_dictionary_id",
            value="DICT_5X5_250",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Dictionary that was used to generate markers.",
            ),
        )

        self.declare_parameter(
            name="image_topic",
            value="/camera/image_raw",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Image topic to subscribe to.",
            ),
        )

        self.declare_parameter(
            name="camera_info_topic",
            value="/camera/camera_info",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Camera info topic to subscribe to.",
            ),
        )

        self.declare_parameter(
            name="camera_frame",
            value="",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Camera optical frame to use.",
            ),
        )

        self.declare_parameter("image_is_rectified", False)
        self.declare_parameter("charuco_squares_x", 5)
        self.declare_parameter("charuco_squares_y", 7)
        self.declare_parameter("charuco_square_length", 0.025)
        self.declare_parameter("charuco_marker_length", 0.018)
        self.declare_parameter("charuco_board_frame", "charuco_board")
        self.declare_parameter("min_charuco_corners", 12)
        self.declare_parameter("max_reprojection_rmse", 0.5)

        self.image_is_rectified = bool(
            self.get_parameter("image_is_rectified").value
        )

        self.charuco_squares_x = int(
            self.get_parameter("charuco_squares_x").value
        )
        self.charuco_squares_y = int(
            self.get_parameter("charuco_squares_y").value
        )
        self.charuco_square_length = float(
            self.get_parameter("charuco_square_length").value
        )
        self.charuco_marker_length = float(
            self.get_parameter("charuco_marker_length").value
        )
        self.charuco_board_frame = str(
            self.get_parameter("charuco_board_frame").value
        )
        self.min_charuco_corners = int(
            self.get_parameter("min_charuco_corners").value
        )
        self.max_reprojection_rmse = float(
            self.get_parameter("max_reprojection_rmse").value
        )

        self.total_charuco_corners = (
            (self.charuco_squares_x - 1) * (self.charuco_squares_y - 1)
        )
        if not 4 <= self.min_charuco_corners <= self.total_charuco_corners:
            raise ValueError(
                "min_charuco_corners must be between 4 and "
                f"{self.total_charuco_corners}"
            )
        if self.max_reprojection_rmse <= 0.0:
            raise ValueError("max_reprojection_rmse must be greater than zero")

        self.marker_size = (
            self.get_parameter("marker_size").get_parameter_value().double_value
        )
        self.get_logger().info(f"Marker size: {self.marker_size}")

        dictionary_id_name = (
            self.get_parameter("aruco_dictionary_id").get_parameter_value().string_value
        )
        self.get_logger().info(f"Marker type: {dictionary_id_name}")

        image_topic = (
            self.get_parameter("image_topic").get_parameter_value().string_value
        )
        self.get_logger().info(f"Image topic: {image_topic}")

        info_topic = (
            self.get_parameter("camera_info_topic").get_parameter_value().string_value
        )
        self.get_logger().info(f"Image info topic: {info_topic}")

        self.camera_frame = (
            self.get_parameter("camera_frame").get_parameter_value().string_value
        )

        # Make sure we have a valid dictionary id:
        try:
            dictionary_id = cv2.aruco.__getattribute__(dictionary_id_name)
            if not isinstance(dictionary_id, int):
                raise AttributeError
        except AttributeError:
            self.get_logger().error(
                "bad aruco_dictionary_id: {}".format(dictionary_id_name)
            )
            options = "\n".join([s for s in dir(cv2.aruco) if s.startswith("DICT")])
            self.get_logger().error("valid options: {}".format(options))
            raise ValueError(
                f"Unsupported ArUco dictionary: {dictionary_id_name}"
            )

        # Set up subscriptions
        self.info_sub = self.create_subscription(
            CameraInfo, info_topic, self.info_callback, qos_profile_sensor_data
        )

        self.create_subscription(
            Image, image_topic, self.image_callback, qos_profile_sensor_data
        )

        # Set up publishers
        self.poses_pub = self.create_publisher(PoseArray, "aruco_poses", 10)
        self.markers_pub = self.create_publisher(ArucoMarkers, "aruco_markers", 10)

        # Set up fields for camera parameters
        self.info_msg = None
        self.intrinsic_mat = None
        self.distortion = None
        self._logged_camera_info = False
        self._logged_image_stages = False
        self.charuco_detector = None
        self._last_status_log_ns = None
        self._logged_pnp_fallback = False
        self._logged_refine_fallback = False

        required_aruco_api = (
            "CharucoBoard",
            "CharucoDetector",
            "CharucoParameters",
            "DetectorParameters",
        )
        missing_api = [
            name for name in required_aruco_api if not hasattr(cv2.aruco, name)
        ]
        if missing_api:
            raise RuntimeError(
                f"OpenCV {cv2.__version__} does not provide the required "
                f"ChArUco API: {', '.join(missing_api)}"
            )

        self.aruco_dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        self.aruco_parameters = cv2.aruco.DetectorParameters()
        self.aruco_parameters.cornerRefinementMethod = (
            cv2.aruco.CORNER_REFINE_NONE
        )
        self.charuco_board = cv2.aruco.CharucoBoard(
            (self.charuco_squares_x, self.charuco_squares_y),
            self.charuco_square_length,
            self.charuco_marker_length,
            self.aruco_dictionary
        )

        self.get_logger().info(
            f"ChArUco board: {self.charuco_squares_x} columns x "
            f"{self.charuco_squares_y} rows, "
            f"{self.total_charuco_corners} internal corners"
        )
        self.get_logger().info(
            f"OpenCV: {cv2.__version__}, image calibration mode: "
            f"{'rectified P + zero distortion' if self.image_is_rectified else 'raw K + D'}"
        )

        # 发布 left_color_optical_frame -> charuco_board
        self.tf_broadcaster = TransformBroadcaster(self)

    def info_callback(self, info_msg):
        if not self._logged_camera_info:
            self.get_logger().info(
                f"Received camera info: {info_msg.width}x{info_msg.height}, "
                f"distortion_model={info_msg.distortion_model}"
            )

        if self.image_is_rectified:
            projection = np.asarray(info_msg.p, dtype=np.float64).reshape(3, 4)
            intrinsic_mat = projection[:, :3].copy()
            distortion = np.zeros((5, 1), dtype=np.float64)
        else:
            intrinsic_mat = np.asarray(info_msg.k, dtype=np.float64).reshape(3, 3)
            distortion = np.asarray(info_msg.d, dtype=np.float64).reshape(-1, 1)

        if (
            not np.all(np.isfinite(intrinsic_mat))
            or intrinsic_mat[0, 0] <= 0.0
            or intrinsic_mat[1, 1] <= 0.0
        ):
            self.get_logger().error("CameraInfo contains invalid camera intrinsics")
            self.charuco_detector = None
            return

        calibration_changed = (
            self.intrinsic_mat is None
            or not np.array_equal(self.intrinsic_mat, intrinsic_mat)
            or not np.array_equal(self.distortion, distortion)
        )
        self.info_msg = info_msg
        self.intrinsic_mat = intrinsic_mat
        self.distortion = distortion

        if calibration_changed:
            charuco_parameters = cv2.aruco.CharucoParameters()
            charuco_parameters.cameraMatrix = self.intrinsic_mat
            charuco_parameters.distCoeffs = self.distortion
            charuco_parameters.tryRefineMarkers = True
            self.charuco_detector = cv2.aruco.CharucoDetector(
                self.charuco_board,
                charuco_parameters,
                self.aruco_parameters,
            )

        if not self._logged_camera_info:
            self.get_logger().info(
                "Camera calibration configured: "
                f"fx={self.intrinsic_mat[0, 0]:.3f}, "
                f"fy={self.intrinsic_mat[1, 1]:.3f}, "
                f"cx={self.intrinsic_mat[0, 2]:.3f}, "
                f"cy={self.intrinsic_mat[1, 2]:.3f}"
            )
            self._logged_camera_info = True

    def log_detection_status(self, message, level="info"):
        """Log high-rate detection status at most once per second."""
        now_ns = self.get_clock().now().nanoseconds
        if (
            self._last_status_log_ns is not None
            and now_ns - self._last_status_log_ns < 1_000_000_000
        ):
            return
        getattr(self.get_logger(), level)(message)
        self._last_status_log_ns = now_ns

    def image_to_gray(self, img_msg):
        """Convert common 8-bit ROS image encodings without cv_bridge."""
        channels_by_encoding = {
            "mono8": 1,
            "8UC1": 1,
            "rgb8": 3,
            "bgr8": 3,
            "rgba8": 4,
            "bgra8": 4,
        }
        channels = channels_by_encoding.get(img_msg.encoding)
        if channels is None:
            raise ValueError(f"Unsupported image encoding: {img_msg.encoding}")

        row = np.frombuffer(img_msg.data, dtype=np.uint8).reshape(
            img_msg.height, img_msg.step
        )
        image = row[:, : img_msg.width * channels]
        if channels == 1:
            return image.reshape(img_msg.height, img_msg.width)

        image = image.reshape(img_msg.height, img_msg.width, channels)
        conversion = {
            "rgb8": cv2.COLOR_RGB2GRAY,
            "bgr8": cv2.COLOR_BGR2GRAY,
            "rgba8": cv2.COLOR_RGBA2GRAY,
            "bgra8": cv2.COLOR_BGRA2GRAY,
        }
        return cv2.cvtColor(image, conversion[img_msg.encoding])

    def publish_charuco_tf(self, charuco_corners, charuco_ids, img_msg):
        """Estimate a quality-controlled board pose and publish camera -> board."""
        corner_count = 0 if charuco_ids is None else int(len(charuco_ids))
        if corner_count < self.min_charuco_corners:
            self.log_detection_status(
                f"ChArUco rejected: corners={corner_count}/"
                f"{self.total_charuco_corners}, minimum={self.min_charuco_corners}"
            )
            return

        if self.charuco_board.checkCharucoCornersCollinear(charuco_ids):
            self.log_detection_status(
                f"ChArUco rejected: {corner_count} corners are collinear",
                level="warn",
            )
            return

        object_points, image_points = self.charuco_board.matchImagePoints(
            charuco_corners, charuco_ids
        )
        if object_points is None or image_points is None or len(object_points) < 4:
            self.log_detection_status(
                "ChArUco rejected: insufficient 2D/3D correspondences",
                level="warn",
            )
            return

        pnp_method = "IPPE"
        try:
            valid, rvec, tvec = cv2.solvePnP(
                object_points,
                image_points,
                self.intrinsic_mat,
                self.distortion,
                flags=cv2.SOLVEPNP_IPPE,
            )
        except cv2.error:
            valid = False

        if not valid:
            pnp_method = "ITERATIVE"
            if not self._logged_pnp_fallback:
                self.get_logger().warn(
                    "SOLVEPNP_IPPE failed; falling back to SOLVEPNP_ITERATIVE"
                )
                self._logged_pnp_fallback = True
            try:
                valid, rvec, tvec = cv2.solvePnP(
                    object_points,
                    image_points,
                    self.intrinsic_mat,
                    self.distortion,
                    flags=cv2.SOLVEPNP_ITERATIVE,
                )
            except cv2.error as exc:
                self.log_detection_status(
                    f"ChArUco rejected: solvePnP failed: {exc}", "warn"
                )
                return

        if not valid:
            self.log_detection_status("ChArUco rejected: solvePnP failed", "warn")
            return

        refine_method = "VVS"
        try:
            if not hasattr(cv2, "solvePnPRefineVVS"):
                raise AttributeError("solvePnPRefineVVS is unavailable")
            rvec, tvec = cv2.solvePnPRefineVVS(
                object_points,
                image_points,
                self.intrinsic_mat,
                self.distortion,
                rvec,
                tvec,
            )
        except (AttributeError, cv2.error):
            refine_method = "LM"
            if not self._logged_refine_fallback:
                self.get_logger().warn(
                    "solvePnPRefineVVS failed; falling back to solvePnPRefineLM"
                )
                self._logged_refine_fallback = True
            try:
                rvec, tvec = cv2.solvePnPRefineLM(
                    object_points,
                    image_points,
                    self.intrinsic_mat,
                    self.distortion,
                    rvec,
                    tvec,
                )
            except (AttributeError, cv2.error) as exc:
                self.log_detection_status(
                    f"ChArUco rejected: pose refinement failed: {exc}",
                    "warn",
                )
                return

        projected_points, _ = cv2.projectPoints(
            object_points,
            rvec,
            tvec,
            self.intrinsic_mat,
            self.distortion,
        )
        errors = np.linalg.norm(
            projected_points.reshape(-1, 2) - image_points.reshape(-1, 2),
            axis=1,
        )
        mean_error = float(np.mean(errors))
        rmse = float(np.sqrt(np.mean(np.square(errors))))
        max_error = float(np.max(errors))

        translation = tvec.reshape(3)
        if (
            not np.all(np.isfinite(rvec))
            or not np.all(np.isfinite(translation))
            or translation[2] <= 0.0
        ):
            self.log_detection_status(
                "ChArUco rejected: invalid pose solution", level="warn"
            )
            return

        if rmse > self.max_reprojection_rmse:
            self.log_detection_status(
                f"ChArUco rejected: corners={corner_count}/"
                f"{self.total_charuco_corners}, mean={mean_error:.3f}px, "
                f"RMSE={rmse:.3f}px, max={max_error:.3f}px"
            )
            return

        rotation_matrix = cv2.Rodrigues(rvec)[0]
        quaternion = np.asarray(
            quaternion_from_rotation_matrix(rotation_matrix), dtype=np.float64
        )
        quaternion_norm = np.linalg.norm(quaternion)
        if not np.isfinite(quaternion_norm) or quaternion_norm <= 0.0:
            self.log_detection_status(
                "ChArUco rejected: invalid rotation", level="warn"
            )
            return
        qx, qy, qz, qw = quaternion / quaternion_norm

        transform = TransformStamped()
        transform.header.stamp = img_msg.header.stamp

        if self.camera_frame:
            transform.header.frame_id = self.camera_frame
        else:
            transform.header.frame_id = self.info_msg.header.frame_id

        transform.child_frame_id = self.charuco_board_frame

        transform.transform.translation.x = float(translation[0])
        transform.transform.translation.y = float(translation[1])
        transform.transform.translation.z = float(translation[2])

        transform.transform.rotation.x = float(qx)
        transform.transform.rotation.y = float(qy)
        transform.transform.rotation.z = float(qz)
        transform.transform.rotation.w = float(qw)

        self.tf_broadcaster.sendTransform(transform)
        self.log_detection_status(
            f"ChArUco accepted: corners={corner_count}/"
            f"{self.total_charuco_corners}, mean={mean_error:.3f}px, "
            f"RMSE={rmse:.3f}px, max={max_error:.3f}px, "
            f"PnP={pnp_method}, refine={refine_method}"
        )

    def image_callback(self, img_msg):
        if self.info_msg is None or self.charuco_detector is None:
            self.log_detection_status(
                "No valid camera calibration has been received", level="warn"
            )
            return

        log_stages = not self._logged_image_stages
        if log_stages:
            self.get_logger().info(
                f"Processing first image: {img_msg.width}x{img_msg.height}, "
                f"encoding={img_msg.encoding}, step={img_msg.step}"
            )
        try:
            cv_image = self.image_to_gray(img_msg)
        except ValueError as exc:
            self.get_logger().error(str(exc))
            return
        if log_stages:
            self.get_logger().info("Image conversion completed")
        markers = ArucoMarkers()
        pose_array = PoseArray()
        if self.camera_frame == "":
            markers.header.frame_id = self.info_msg.header.frame_id
            pose_array.header.frame_id = self.info_msg.header.frame_id
        else:
            markers.header.frame_id = self.camera_frame
            pose_array.header.frame_id = self.camera_frame

        markers.header.stamp = img_msg.header.stamp
        pose_array.header.stamp = img_msg.header.stamp

        if log_stages:
            self.get_logger().info("Starting ChArUco board detection")
        try:
            charuco_corners, charuco_ids, corners, marker_ids = (
                self.charuco_detector.detectBoard(cv_image)
            )
        except cv2.error as exc:
            self.log_detection_status(
                f"ChArUco detection failed: {exc}", level="warn"
            )
            return
        if log_stages:
            count = 0 if marker_ids is None else len(marker_ids)
            self.get_logger().info(f"ChArUco detection completed: {count} marker(s)")
            self._logged_image_stages = True

        self.publish_charuco_tf(charuco_corners, charuco_ids, img_msg)

        if marker_ids is not None:
            half_size = self.marker_size / 2.0
            marker_object_points = np.array(
                [
                    [-half_size, half_size, 0.0],
                    [half_size, half_size, 0.0],
                    [half_size, -half_size, 0.0],
                    [-half_size, -half_size, 0.0],
                ],
                dtype=np.float32,
            )
            for marker_corners, marker_id in zip(corners, marker_ids):
                success, rvec, tvec = cv2.solvePnP(
                    marker_object_points,
                    marker_corners.reshape(4, 2),
                    self.intrinsic_mat,
                    self.distortion,
                    flags=cv2.SOLVEPNP_IPPE_SQUARE,
                )
                if not success:
                    continue

                translation = tvec.reshape(3)
                pose = Pose()
                pose.position.x = float(translation[0])
                pose.position.y = float(translation[1])
                pose.position.z = float(translation[2])

                rot_matrix = cv2.Rodrigues(rvec)[0]
                quat = quaternion_from_rotation_matrix(rot_matrix)

                pose.orientation.x = float(quat[0])
                pose.orientation.y = float(quat[1])
                pose.orientation.z = float(quat[2])
                pose.orientation.w = float(quat[3])

                pose_array.poses.append(pose)
                markers.poses.append(pose)
                markers.marker_ids.append(int(marker_id[0]))

            self.poses_pub.publish(pose_array)
            self.markers_pub.publish(markers)


def main():
    rclpy.init()
    node = ArucoNode()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
