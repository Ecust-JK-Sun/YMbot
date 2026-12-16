# import argparse
# import time
import numpy as np
import cv2
import open3d as o3d
# import pyrealsense2 as rs   ##原来的 pyrealsense2 as rs先保留，但 ROS 版本不再用它
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped
from cv_bridge import CvBridge
from tf2_ros import TransformBroadcaster
import message_filters
import math


# def get_color_K(profile):
#     color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
#     intr = color_profile.get_intrinsics()

#     K = np.array(
#         [
#             [intr.fx, 0.0, intr.ppx],
#             [0.0, intr.fy, intr.ppy],
#             [0.0, 0.0, 1.0],
#         ],
#         dtype=np.float32,
#     )
#     return K


# def start_realsense(serial, width, height, fps, warmup=15):
#     pipeline = rs.pipeline()
#     config = rs.config()

#     if serial:
#         config.enable_device(serial)

#     config.enable_stream(rs.stream.color, width, height, rs.format.rgb8, fps)
#     config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)

#     profile = pipeline.start(config)
#     align = rs.align(rs.stream.color)

#     depth_sensor = profile.get_device().first_depth_sensor()
#     depth_scale = float(depth_sensor.get_depth_scale())
#     K = get_color_K(profile)

#     print("[INFO] RealSense started")
#     print("[INFO] depth_scale:", depth_scale)
#     print("[INFO] K:\n", K)

#     last_packet = None

#     for _ in range(warmup):
#         frames = pipeline.wait_for_frames(5000)
#         aligned = align.process(frames)
#         color_frame = aligned.get_color_frame()
#         depth_frame = aligned.get_depth_frame()

#         if not color_frame or not depth_frame:
#             continue

#         rgb = np.asanyarray(color_frame.get_data()).copy()
#         depth = np.asanyarray(depth_frame.get_data()).astype(np.float32) * depth_scale
#         last_packet = rgb, depth

#     if last_packet is None:
#         pipeline.stop()
#         raise RuntimeError("No valid RealSense frame received.")

#     return pipeline, align, K, depth_scale, last_packet



##打开 OpenCV 窗口，用鼠标在 RGB 图上手动画多边形区域
def draw_polygon_mask(rgb):
    """
    左键加点，右键撤销，c 清空，Enter 确认，q 退出。
    """
    bgr = rgb[..., ::-1].copy()
    points = []
    finished = False
    cancelled = False

    win = "Draw box mask | left click add | right click undo | Enter confirm | c clear | q quit"

##draw_polygon_mask() 里面的内部函数。
##左键加点，右键撤销上一个点。它只服务于画 mask 的交互。
    def mouse_callback(event, x, y, flags, param):
        nonlocal points
        if event == cv2.EVENT_LBUTTONDOWN:
            points.append((x, y))
        elif event == cv2.EVENT_RBUTTONDOWN:
            if len(points) > 0:
                points.pop()

    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(win, mouse_callback)

    while True:
        show = bgr.copy()

        if len(points) > 0:
            for p in points:
                cv2.circle(show, p, 4, (0, 255, 0), -1)

        if len(points) > 1:
            cv2.polylines(
                show,
                [np.array(points, dtype=np.int32)],
                False,
                (0, 255, 0),
                2,
            )

        if len(points) > 2:
            overlay = show.copy()
            cv2.fillPoly(
                overlay,
                [np.array(points, dtype=np.int32)],
                (0, 255, 0),
            )
            show = cv2.addWeighted(overlay, 0.25, show, 0.75, 0)

        cv2.putText(
            show,
            "left click: add | right click: undo | Enter: confirm | c: clear | q: quit",
            (20, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 0, 255),
            2,
        )

        cv2.imshow(win, show)
        key = cv2.waitKey(20) & 0xFF

        if key == 13 or key == 10:
            finished = True
            break
        elif key == ord("c"):
            points = []
        elif key == ord("q"):
            cancelled = True
            break

    cv2.destroyWindow(win)

    if cancelled or (not finished) or len(points) < 3:
        return None

    mask = np.zeros(rgb.shape[:2], dtype=np.uint8)
    cv2.fillPoly(mask, [np.array(points, dtype=np.int32)], 255)
    return mask.astype(bool)


##根据 rgb + depth + mask + 相机内参 K 把画出来的区域反投影成 3D 点云
def make_point_cloud_from_mask(rgb, depth, mask, K, depth_min, depth_max, stride=1):
    """
    RGB-D + mask 反投影成点云。
    相机坐标系：
    x 向右，y 向下，z 向前。
    """
    H, W = depth.shape[:2]
    fx, fy = float(K[0, 0]), float(K[1, 1])
    cx, cy = float(K[0, 2]), float(K[1, 2])

    valid = mask.copy()
    valid &= np.isfinite(depth)
    valid &= depth > depth_min
    valid &= depth < depth_max

    ys, xs = np.where(valid)

    if stride > 1:
        xs = xs[::stride]
        ys = ys[::stride]

    if len(xs) < 30:
        raise RuntimeError(f"Too few valid depth points in mask: {len(xs)}")
    ##核心公式
    z = depth[ys, xs]
    x = (xs.astype(np.float32) - cx) * z / fx
    y = (ys.astype(np.float32) - cy) * z / fy

    points = np.stack([x, y, z], axis=1).astype(np.float64)
    colors = rgb[ys, xs].astype(np.float64) / 255.0

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    pcd.colors = o3d.utility.Vector3dVector(colors)

    return pcd

##对点云做预处理
def preprocess_pcd(pcd, voxel_size, remove_outlier=True):
    if voxel_size > 0:
        pcd = pcd.voxel_down_sample(voxel_size)

    if remove_outlier and len(pcd.points) > 50:
        pcd, _ = pcd.remove_statistical_outlier(
            nb_neighbors=20,
            std_ratio=2.0,
        )

    return pcd


def remove_largest_plane(pcd, distance_threshold=0.008, ransac_n=3, num_iterations=1000):
    """
    可选：去掉最大平面。
    注意：如果 mask 只包含箱子上表面，这一步可能会把箱子上表面删掉。
    所以默认不建议开启。
    """
    if len(pcd.points) < 100:
        return pcd, None

    plane_model, inliers = pcd.segment_plane(
        distance_threshold=distance_threshold,
        ransac_n=ransac_n,
        num_iterations=num_iterations,
    )

    outlier_cloud = pcd.select_by_index(inliers, invert=True)
    plane_cloud = pcd.select_by_index(inliers)

    return outlier_cloud, plane_cloud

##对点云拟合 Open3D 的有向包围盒
def fit_obb(pcd):
    if len(pcd.points) < 30:
        raise RuntimeError("Too few points for OBB fitting.")

    obb = pcd.get_oriented_bounding_box()
    obb.color = (0.0, 1.0, 0.0)

    return obb

def fit_oblique_visible_face_box_pose(pcd, args):
    """
    斜视前表面拟合：
    1. RANSAC 拟合你画出来的前表面平面；
    2. 在这个平面内做 2D 矩形拟合；
    3. 根据已知箱体尺寸补出完整箱体。
    """
    pts_all = np.asarray(pcd.points)
    if pts_all.shape[0] < 100:
        raise RuntimeError("Too few points for visible face fitting.")

    plane_model, inliers = pcd.segment_plane(
        distance_threshold=0.006,
        ransac_n=3,
        num_iterations=1000,
    )

    face_cloud = pcd.select_by_index(inliers)
    pts = np.asarray(face_cloud.points)

    if pts.shape[0] < 50:
        raise RuntimeError("Too few inlier points on visible face.")

    normal_to_camera = np.array(plane_model[:3], dtype=np.float64)
    normal_to_camera /= np.linalg.norm(normal_to_camera) + 1e-9

    center0 = pts.mean(axis=0)

    # 相机在原点，物体指向相机的方向大致是 -center0
    if np.dot(normal_to_camera, -center0) < 0.0:
        normal_to_camera = -normal_to_camera

    # 在前表面平面内建立 2D 坐标系 u/v
    ref = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    if abs(np.dot(ref, normal_to_camera)) > 0.9:
        ref = np.array([0.0, 1.0, 0.0], dtype=np.float64)

    u = ref - normal_to_camera * np.dot(ref, normal_to_camera)
    u /= np.linalg.norm(u) + 1e-9

    v = np.cross(normal_to_camera, u)
    v /= np.linalg.norm(v) + 1e-9

    pts_centered = pts - center0
    xy = np.stack([pts_centered @ u, pts_centered @ v], axis=1).astype(np.float32)

    rect = cv2.minAreaRect(xy)
    (cx2, cy2), (w2, h2), angle_deg = rect

    angle = np.deg2rad(angle_deg)
    axis_w_2d = np.array([np.cos(angle), np.sin(angle)], dtype=np.float64)
    axis_h_2d = np.array([-np.sin(angle), np.cos(angle)], dtype=np.float64)

    axis_w_3d = axis_w_2d[0] * u + axis_w_2d[1] * v
    axis_h_3d = axis_h_2d[0] * u + axis_h_2d[1] * v

    axis_w_3d /= np.linalg.norm(axis_w_3d) + 1e-9
    axis_h_3d /= np.linalg.norm(axis_h_3d) + 1e-9

    center_surface = center0 + cx2 * u + cy2 * v

    dims = {
        "length": float(args.box_length),
        "width": float(args.box_width),
        "height": float(args.box_height),
    }

    if w2 >= h2:
        long_axis = axis_w_3d
        short_axis = axis_h_3d
    else:
        long_axis = axis_h_3d
        short_axis = axis_w_3d

    if args.visible_face == "length_height":
        hidden_dim = dims["width"]

        if dims["length"] >= dims["height"]:
            length_axis = long_axis
            height_axis = short_axis
        else:
            length_axis = short_axis
            height_axis = long_axis

        camera_up = np.array([0.0, -1.0, 0.0], dtype=np.float64)
        if np.dot(height_axis, camera_up) < 0.0:
            height_axis = -height_axis

        y_box = -normal_to_camera
        z_box = height_axis
        x_box = np.cross(y_box, z_box)

        if np.dot(x_box, length_axis) < 0.0:
            x_box = -x_box

    elif args.visible_face == "width_height":
        hidden_dim = dims["length"]

        if dims["width"] >= dims["height"]:
            width_axis = long_axis
            height_axis = short_axis
        else:
            width_axis = short_axis
            height_axis = long_axis

        camera_up = np.array([0.0, -1.0, 0.0], dtype=np.float64)
        if np.dot(height_axis, camera_up) < 0.0:
            height_axis = -height_axis

        x_box = -normal_to_camera
        z_box = height_axis
        y_box = np.cross(z_box, x_box)

    elif args.visible_face == "length_width":
        hidden_dim = dims["height"]

        if dims["length"] >= dims["width"]:
            x_box = long_axis
            y_box = short_axis
        else:
            x_box = short_axis
            y_box = long_axis

        z_box = -normal_to_camera

    else:
        raise ValueError(f"Unsupported visible_face: {args.visible_face}")

    # 正交化，保证 x/y/z 是干净的右手系
    x_box /= np.linalg.norm(x_box) + 1e-9
    y_box = y_box - x_box * np.dot(x_box, y_box)
    y_box /= np.linalg.norm(y_box) + 1e-9
    z_box = np.cross(x_box, y_box)
    z_box /= np.linalg.norm(z_box) + 1e-9

    R_box = np.stack([x_box, y_box, z_box], axis=1)

    ext_box = np.array(
        [dims["length"], dims["width"], dims["height"]],
        dtype=np.float64,
    )

    # 前表面中心 -> 完整箱体中心
    center_full = center_surface - normal_to_camera * (hidden_dim / 2.0)

    face_extent = np.array(
        [dims["length"], 0.005, dims["height"]],
        dtype=np.float64,
    )

    face_obb = o3d.geometry.OrientedBoundingBox(center_surface, R_box, face_extent)
    face_obb.color = (0.0, 1.0, 0.0)

    return center_full, R_box, ext_box, face_obb, face_cloud

def make_right_handed_axes(R_raw, extents):
    """
    Open3D OBB 的 R 每列是一个轴，但轴顺序不一定满足我们想要的 box x/y/z。
    这里按 extent 从大到小：
    最大边作为 box x
    第二大边作为 box y
    最小边作为 box z
    """
    order = np.argsort(extents)[::-1]

    x_axis = R_raw[:, order[0]]
    y_axis = R_raw[:, order[1]]
    z_axis = np.cross(x_axis, y_axis)

    x_axis = x_axis / (np.linalg.norm(x_axis) + 1e-9)
    y_axis = y_axis / (np.linalg.norm(y_axis) + 1e-9)
    z_axis = z_axis / (np.linalg.norm(z_axis) + 1e-9)

    # 重新正交化 y
    y_axis = np.cross(z_axis, x_axis)
    y_axis = y_axis / (np.linalg.norm(y_axis) + 1e-9)

    R_box = np.stack([x_axis, y_axis, z_axis], axis=1)

    ext_box = np.array(
        [
            extents[order[0]],
            extents[order[1]],
            extents[order[2]],
        ],
        dtype=np.float64,
    )

    return R_box, ext_box


def make_T(R, t):
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = t
    return T

##旋转矩阵转四元数函数 
#把 3x3 旋转矩阵转换成四元数 [qx, qy, qz, qw]，用于 ROS TF 发布。
def quat_from_R(R):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s

    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    q /= np.linalg.norm(q) + 1e-9
    return q

##3. 新增 T 矩阵转 TF 消息函数

def make_transform_msg(T, parent_frame, child_frame, stamp):
    q = quat_from_R(T[:3, :3])

    msg = TransformStamped()
    msg.header.stamp = stamp
    msg.header.frame_id = parent_frame
    msg.child_frame_id = child_frame

    msg.transform.translation.x = float(T[0, 3])
    msg.transform.translation.y = float(T[1, 3])
    msg.transform.translation.z = float(T[2, 3])

    msg.transform.rotation.x = float(q[0])
    msg.transform.rotation.y = float(q[1])
    msg.transform.rotation.z = float(q[2])
    msg.transform.rotation.w = float(q[3])

    return msg


def complete_box_from_visible_face(center_surface, R_box_surface, ext_surface, args):
    """
    Use known box dimensions to complete a full cuboid from a visible face.

    R_box_surface columns:
    axis0: largest visible axis
    axis1: second visible axis
    axis2: face normal, forced to point toward camera in make_right_handed_axes()

    For a front visible face of a standing box:
    visible_face = length_height
    visible dimensions are length and height
    hidden dimension is width
    """
    dims = {
        "length": float(args.box_length),
        "width": float(args.box_width),
        "height": float(args.box_height),
    }

    a0 = R_box_surface[:, 0].copy()
    a1 = R_box_surface[:, 1].copy()
    normal_to_camera = R_box_surface[:, 2].copy()

    a0 = a0 / (np.linalg.norm(a0) + 1e-9)
    a1 = a1 / (np.linalg.norm(a1) + 1e-9)
    normal_to_camera = normal_to_camera / (np.linalg.norm(normal_to_camera) + 1e-9)
    ##法向量翻转  把完整箱体中心往箱子内部补，而不是往相机方向补
    if np.dot(normal_to_camera, -center_surface) < 0.0:
       normal_to_camera = -normal_to_camera

    # Make axis0 correspond to the larger visible physical dimension.
    # if args.visible_face == "length_height":
    #     visible_dims = [dims["height"], dims["length"]]
    #     hidden_dim = dims["width"]

    #     # For length_height face, the larger one is height.
    #     # axis0 is OBB largest visible axis, so assign it to height.
    #     z_box = a0
    #     x_box = a1
    #     y_box = -normal_to_camera  # box internal width direction, away from camera

    #     ext_box = np.array([dims["length"], dims["width"], dims["height"]], dtype=np.float64)
    #     R_box = np.stack([x_box, y_box, z_box], axis=1)
    
    if args.visible_face == "length_height":
        hidden_dim = dims["width"]

        if dims["length"] >= dims["height"]:
            x_box = a0
            z_box = a1
        else:
            z_box = a0
            x_box = a1

        y_box = -normal_to_camera

        ext_box = np.array([dims["length"], dims["width"], dims["height"]], dtype=np.float64)
        R_box = np.stack([x_box, y_box, z_box], axis=1)

    elif args.visible_face == "width_height":
        hidden_dim = dims["length"]

        z_box = a0
        y_box = a1
        x_box = -normal_to_camera  # internal length direction

        ext_box = np.array([dims["length"], dims["width"], dims["height"]], dtype=np.float64)
        R_box = np.stack([x_box, y_box, z_box], axis=1)

    elif args.visible_face == "length_width":
        hidden_dim = dims["height"]

        # If camera sees top face, visible axes are length and width,
        # hidden direction is height.
        x_box = a0
        y_box = a1
        z_box = -normal_to_camera

        ext_box = np.array([dims["length"], dims["width"], dims["height"]], dtype=np.float64)
        R_box = np.stack([x_box, y_box, z_box], axis=1)

    else:
        raise ValueError(args.visible_face)

    # Orthonormalize R_box
    x = R_box[:, 0]
    y = R_box[:, 1]
    x = x / (np.linalg.norm(x) + 1e-9)
    y = y - x * np.dot(x, y)
    y = y / (np.linalg.norm(y) + 1e-9)
    z = np.cross(x, y)
    z = z / (np.linalg.norm(z) + 1e-9)
    y = np.cross(z, x)
    y = y / (np.linalg.norm(y) + 1e-9)

    R_box = np.stack([x, y, z], axis=1)

    # Surface center -> full box center.
    # normal_to_camera points from object toward camera.
    # Object interior is -normal_to_camera.
    center_full = center_surface - normal_to_camera * (hidden_dim / 2.0)

    return center_full, R_box, ext_box



def make_grasp_pose(center, R_box, ext_box, side_sign, side_offset, z_offset, grasp_axis="x"):
    """
    生成左右抓取位姿。

    grasp_axis = "x":
        沿箱子 length 方向生成左右抓取点。
        对于 visible_face=length_height 的正面可见箱子，通常用这个。

    grasp_axis = "y":
        沿箱子 width 方向生成左右抓取点。
        这通常表示从前后方向夹箱子。
    """
    x_box = R_box[:, 0]
    y_box = R_box[:, 1]
    z_box = R_box[:, 2]

    if grasp_axis == "x":
        side_axis = x_box
        half_size = float(ext_box[0]) / 2.0
    elif grasp_axis == "y":
        side_axis = y_box
        half_size = float(ext_box[1]) / 2.0
    else:
        raise ValueError(f"Unsupported grasp_axis: {grasp_axis}")

    side_axis = side_axis / (np.linalg.norm(side_axis) + 1e-9)
    z_box = z_box / (np.linalg.norm(z_box) + 1e-9)

    # 抓取点：在指定轴的两侧，并可沿箱子高度方向加 z_offset
    p = center + side_sign * side_axis * (half_size + side_offset) + z_box * z_offset

    # 末端 x 轴朝向箱子中心
    approach_axis = -side_sign * side_axis
    approach_axis = approach_axis / (np.linalg.norm(approach_axis) + 1e-9)

    # 末端 z 轴尽量跟箱子高度方向一致
    gripper_z = z_box - approach_axis * np.dot(z_box, approach_axis)
    gripper_z = gripper_z / (np.linalg.norm(gripper_z) + 1e-9)

    # 右手系：x × y = z
    gripper_y = np.cross(gripper_z, approach_axis)
    gripper_y = gripper_y / (np.linalg.norm(gripper_y) + 1e-9)

    R_grasp = np.stack([approach_axis, gripper_y, gripper_z], axis=1)
    T_grasp = make_T(R_grasp, p)

    return T_grasp

def make_sphere(center, radius, color):
    mesh = o3d.geometry.TriangleMesh.create_sphere(radius=radius)
    mesh.translate(center)
    mesh.paint_uniform_color(color)
    return mesh


def make_frame(T, size=0.08):
    frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=size)
    frame.transform(T)
    return frame


def print_pose(name, T):
    np.set_printoptions(precision=5, suppress=True)
    print(f"\n{name}:")
    print(T)
    print(f"{name} xyz:", T[:3, 3])

##新增 ROS2 节点类
class BoxObbGraspNode(Node):
    def __init__(self):
        super().__init__("box_obb_grasp_node")

        self.color_topic = self.declare_parameter("color_topic", "/top/top/color/image_raw").value
        self.depth_topic = self.declare_parameter("depth_topic", "/top/top/depth/image_raw").value
        self.camera_info_topic = self.declare_parameter("camera_info_topic", "/top/top/color/camera_info").value
        self.camera_frame = self.declare_parameter("camera_frame", "top_color_optical_frame").value

        self.depth_scale = self.declare_parameter("depth_scale", 0.001).value
        self.depth_min = self.declare_parameter("depth_min", 0.08).value
        self.depth_max = self.declare_parameter("depth_max", 1.2).value
        self.voxel_size = self.declare_parameter("voxel_size", 0.003).value
        self.stride = self.declare_parameter("stride", 1).value

        self.side_offset = self.declare_parameter("side_offset", 0.04).value
        self.z_offset = self.declare_parameter("z_offset", 0.0).value
        self.grasp_axis = self.declare_parameter("grasp_axis", "x").value

        self.args = argparse.Namespace(
            known_box=self.declare_parameter("known_box", True).value,
            box_length=self.declare_parameter("box_length", 0.35).value,
            box_width=self.declare_parameter("box_width", 0.30).value,
            box_height=self.declare_parameter("box_height", 0.26).value,
            visible_face=self.declare_parameter("visible_face", "length_height").value,
        )

        self.run_once = self.declare_parameter("run_once", True).value
        self.show_debug = self.declare_parameter("show_debug", False).value

        self.bridge = CvBridge()
        self.tf_broadcaster = TransformBroadcaster(self)

        self.last_left_tf = None
        self.last_right_tf = None
        self.solved = False

        color_sub = message_filters.Subscriber(self, Image, self.color_topic)
        depth_sub = message_filters.Subscriber(self, Image, self.depth_topic)
        info_sub = message_filters.Subscriber(self, CameraInfo, self.camera_info_topic)

        self.sync = message_filters.ApproximateTimeSynchronizer(
            [color_sub, depth_sub, info_sub],
            queue_size=10,
            slop=0.1,
        )
        self.sync.registerCallback(self.on_rgbd)

        self.create_timer(0.05, self.publish_latest)

    def on_rgbd(self, color_msg, depth_msg, info_msg):
        if self.run_once and self.solved:
            return

        rgb = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding="rgb8")
        depth_raw = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
        depth = depth_raw.astype(np.float32) * float(self.depth_scale)

        K = np.array(info_msg.k, dtype=np.float32).reshape(3, 3)

        mask = draw_polygon_mask(rgb)
        if mask is None:
            self.get_logger().warn("Mask cancelled.")
            return

        pcd = make_point_cloud_from_mask(
            rgb=rgb,
            depth=depth,
            mask=mask,
            K=K,
            depth_min=self.depth_min,
            depth_max=self.depth_max,
            stride=self.stride,
        )

        pcd = preprocess_pcd(pcd, voxel_size=self.voxel_size, remove_outlier=True)

        # obb = fit_obb(pcd)
        # center = np.asarray(obb.center)
        # R_raw = np.asarray(obb.R)
        # extents = np.asarray(obb.extent)

        # R_box, ext_box = make_right_handed_axes(R_raw, extents)

        # if self.args.known_box:
        #     center, R_box, ext_box = complete_box_from_visible_face(
        #         center_surface=center,
        #         R_box_surface=R_box,
        #         ext_surface=ext_box,
        #         args=self.args,
        #     )


        if self.args.known_box:
            center, R_box, ext_box, obb, face_cloud = fit_oblique_visible_face_box_pose(
                pcd=pcd,
                args=self.args,
            )
        else:
            face_cloud = None

            obb = fit_obb(pcd)
            center = np.asarray(obb.center)
            R_raw = np.asarray(obb.R)
            extents = np.asarray(obb.extent)

            R_box, ext_box = make_right_handed_axes(R_raw, extents)
        
        
        T_cam_left = make_grasp_pose(
            center=center,
            R_box=R_box,
            ext_box=ext_box,
            side_sign=-1,
            side_offset=self.side_offset,
            z_offset=self.z_offset,
            grasp_axis=self.grasp_axis,
        )

        T_cam_right = make_grasp_pose(
            center=center,
            R_box=R_box,
            ext_box=ext_box,
            side_sign=+1,
            side_offset=self.side_offset,
            z_offset=self.z_offset,
            grasp_axis=self.grasp_axis,
        )

        T_cam_box = make_T(R_box, center)

        print_pose("T_camera_box", T_cam_box)
        print_pose("T_camera_left_grasp", T_cam_left)
        print_pose("T_camera_right_grasp", T_cam_right)
        
        parent_frame = self.camera_frame or color_msg.header.frame_id
        stamp = self.get_clock().now().to_msg()

        self.last_left_tf = make_transform_msg(T_cam_left, parent_frame, "box_left_grasp", stamp)
        self.last_right_tf = make_transform_msg(T_cam_right, parent_frame, "box_right_grasp", stamp)

        self.solved = True
        self.get_logger().info("Published OBB grasp TF: box_left_grasp, box_right_grasp")

        if self.show_debug:
            geoms = []

            pcd.paint_uniform_color([0.7, 0.7, 0.7])
            geoms.append(pcd)
            
            if face_cloud is not None:
                face_cloud.paint_uniform_color([0.3, 0.3, 1.0])
                geoms.append(face_cloud)

            if self.args.known_box:
                obb.color = (0.0, 1.0, 0.0)
                geoms.append(obb)

                completed_obb = o3d.geometry.OrientedBoundingBox(
                    center,
                    R_box,
                    ext_box,
                )
                completed_obb.color = (1.0, 0.0, 0.0)
                geoms.append(completed_obb)
            else:
                geoms.append(obb)

            geoms.append(make_frame(np.eye(4), size=0.08))
            geoms.append(make_frame(T_cam_box, size=0.10))
            geoms.append(make_frame(T_cam_left, size=0.08))
            geoms.append(make_frame(T_cam_right, size=0.08))

            geoms.append(make_sphere(T_cam_left[:3, 3], 0.015, [1.0, 0.0, 0.0]))
            geoms.append(make_sphere(T_cam_right[:3, 3], 0.015, [0.0, 0.0, 1.0]))

            print("\n[INFO] Open3D window:")
            print("  gray points: box point cloud")
            print("  green box: fitted OBB")
            print("  red box: completed known-size box")
            print("  coordinate frame at origin: camera frame")
            print("  coordinate frame at box center: estimated box pose")
            print("  red sphere/frame: left grasp")
            print("  blue sphere/frame: right grasp")

            o3d.visualization.draw_geometries(geoms)
        
        

    def publish_latest(self):
        if self.last_left_tf is None or self.last_right_tf is None:
            return

        stamp = self.get_clock().now().to_msg()
        self.last_left_tf.header.stamp = stamp
        self.last_right_tf.header.stamp = stamp
        self.tf_broadcaster.sendTransform([self.last_left_tf, self.last_right_tf])

# def main():
#     parser = argparse.ArgumentParser()

#     parser.add_argument("--serial", type=str, default="352122273846")
#     parser.add_argument("--width", type=int, default=1280)
#     parser.add_argument("--height", type=int, default=720)
#     parser.add_argument("--fps", type=int, default=15)

#     parser.add_argument("--depth_min", type=float, default=0.08)
#     parser.add_argument("--depth_max", type=float, default=1.2)
#     parser.add_argument("--voxel_size", type=float, default=0.003)
#     parser.add_argument("--stride", type=int, default=1)

#     parser.add_argument("--remove_plane", action="store_true")
#     parser.add_argument("--plane_dist", type=float, default=0.008)

#     parser.add_argument("--side_offset", type=float, default=0.04)
#     parser.add_argument(
#         "--grasp_axis",
#         type=str,
#         default="x",
#         choices=["x", "y"],
#         help="Which box axis to use for left/right grasp generation. Use x for front-visible length-height face.",
#     )
#     parser.add_argument(
#         "--z_offset",
#         type=float,
#         default=0.0,
#         help="Offset along OBB z axis for grasp point.",
#     )

#     # Known box completion mode.
#     # Useful when RGB-D sees only one face of the box.
#     parser.add_argument("--known_box", action="store_true")
#     parser.add_argument("--box_length", type=float, default=0.135)
#     parser.add_argument("--box_width", type=float, default=0.100)
#     parser.add_argument("--box_height", type=float, default=0.235)
#     parser.add_argument(
#         "--visible_face",
#         type=str,
#         default="length_height",
#         choices=["length_height", "width_height", "length_width"],
#         help="Which physical face is visible to the camera.",
#     )

#     parser.add_argument("--save_debug", action="store_true")

#     args = parser.parse_args()

#     pipeline = None

#     try:
#         pipeline, align, K, depth_scale, packet = start_realsense(
#             serial=args.serial,
#             width=args.width,
#             height=args.height,
#             fps=args.fps,
#             warmup=15,
#         )

#         rgb, depth = packet

#         print("[INFO] Draw box mask.")
#         mask = draw_polygon_mask(rgb)

#         if mask is None:
#             print("[INFO] Mask cancelled.")
#             return

#         if args.save_debug:
#             cv2.imwrite("box_rgb.png", rgb[..., ::-1])
#             cv2.imwrite("box_depth_mm.png", (depth * 1000).astype(np.uint16))
#             cv2.imwrite("box_mask.png", (mask * 255).astype(np.uint8))

#         pcd = make_point_cloud_from_mask(
#             rgb=rgb,
#             depth=depth,
#             mask=mask,
#             K=K,
#             depth_min=args.depth_min,
#             depth_max=args.depth_max,
#             stride=args.stride,
#         )

#         print("[INFO] raw points:", len(pcd.points))

#         pcd = preprocess_pcd(
#             pcd,
#             voxel_size=args.voxel_size,
#             remove_outlier=True,
#         )

#         print("[INFO] after preprocess points:", len(pcd.points))

#         plane_cloud = None
#         if args.remove_plane:
#             pcd_no_plane, plane_cloud = remove_largest_plane(
#                 pcd,
#                 distance_threshold=args.plane_dist,
#             )

#             # 如果删除后点太少，说明删错了，保留原点云
#             if len(pcd_no_plane.points) > 50:
#                 pcd = pcd_no_plane
#                 print("[INFO] after plane removal points:", len(pcd.points))
#             else:
#                 print("[WARNING] plane removal removed too many points, keep original pcd.")
#                 plane_cloud = None

#         obb = fit_obb(pcd)

#         center = np.asarray(obb.center)
#         R_raw = np.asarray(obb.R)
#         extents = np.asarray(obb.extent)

#         R_box, ext_box = make_right_handed_axes(R_raw, extents)

#         if args.known_box:
#             center_raw = center.copy()
#             R_raw_box = R_box.copy()
#             ext_raw_box = ext_box.copy()

#             center, R_box, ext_box = complete_box_from_visible_face(
#                 center_surface=center_raw,
#                 R_box_surface=R_raw_box,
#                 ext_surface=ext_raw_box,
#                 args=args,
#             )

#             print("\n========== Known Box Completion ==========")
#             print("visible surface center camera frame:", center_raw)
#             print("raw OBB extents:", extents)
#             print("completed box center camera frame:", center)
#             print("completed physical box extents [length, width, height]:", ext_box)

#         T_cam_box = make_T(R_box, center)

#         print("\n========== OBB Result ==========")
#         print("center camera frame:", center)
#         print("raw extents:", extents)
#         print("ordered box extents [L, W, H-like]:", ext_box)
#         print("T_camera_box:")
#         print(T_cam_box)

#         T_cam_left = make_grasp_pose(
#             center=center,
#             R_box=R_box,
#             ext_box=ext_box,
#             side_sign=+1,
#             side_offset=args.side_offset,
#             z_offset=args.z_offset,
#             grasp_axis=args.grasp_axis,
#         )

#         T_cam_right = make_grasp_pose(
#             center=center,
#             R_box=R_box,
#             ext_box=ext_box,
#             side_sign=-1,
#             side_offset=args.side_offset,
#             z_offset=args.z_offset,
#             grasp_axis=args.grasp_axis,
#         )

#         print_pose("T_camera_left_grasp", T_cam_left)
#         print_pose("T_camera_right_grasp", T_cam_right)

#         # 可视化
#         geoms = []

#         pcd.paint_uniform_color([0.7, 0.7, 0.7])
#         geoms.append(pcd)

#         if plane_cloud is not None:
#             plane_cloud.paint_uniform_color([0.3, 0.3, 1.0])
#             geoms.append(plane_cloud)

#         if args.known_box:
#             # Raw OBB: fitted from visible face, often a thin rectangle.
#             obb.color = (0.0, 1.0, 0.0)
#             geoms.append(obb)

#             # Completed OBB: full cuboid using known physical dimensions.
#             completed_obb = o3d.geometry.OrientedBoundingBox(
#                 center,
#                 R_box,
#                 ext_box,
#             )
#             completed_obb.color = (1.0, 0.0, 0.0)
#             geoms.append(completed_obb)
#         else:
#             geoms.append(obb)

#         geoms.append(make_frame(np.eye(4), size=0.08))
#         geoms.append(make_frame(T_cam_box, size=0.10))
#         geoms.append(make_frame(T_cam_left, size=0.08))
#         geoms.append(make_frame(T_cam_right, size=0.08))

#         geoms.append(make_sphere(T_cam_left[:3, 3], 0.015, [1.0, 0.0, 0.0]))
#         geoms.append(make_sphere(T_cam_right[:3, 3], 0.015, [0.0, 0.0, 1.0]))

#         print("\n[INFO] Open3D window:")
#         print("  gray points: box point cloud")
#         print("  green box: fitted OBB")
#         print("  coordinate frame at origin: camera frame")
#         print("  coordinate frame at box center: estimated box pose")
#         print("  red sphere/frame: left grasp")
#         print("  blue sphere/frame: right grasp")

#         o3d.visualization.draw_geometries(geoms)

#     finally:
#         if pipeline is not None:
#             pipeline.stop()


##新的 ROS2 入口
def main(args=None):
    rclpy.init(args=args)
    node = BoxObbGraspNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
