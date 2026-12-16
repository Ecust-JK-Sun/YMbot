#!/usr/bin/env python3
"""Synchronous Python client for the PNC base navigation topics."""

import argparse
import json
import math
import os
import sys
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path, Odometry
from lifecycle_msgs.srv import GetState
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String


class NavigationError(RuntimeError):
    """Raised when planning or following a navigation goal fails."""


class NavigationCanceled(NavigationError):
    """An explicit external stop canceled this goal."""


class _MoveToNode(Node):
    def __init__(self) -> None:
        super().__init__("moveto_client")
        self.goal_pub = self.create_publisher(
            PoseStamped, "/move_base_simple/goal", 10
        )
        self.start_pub = self.create_publisher(Bool, "/start", 10)
        self.heartbeat_pub = self.create_publisher(Bool, "/move_control/heartbeat", 1)
        self.zero_pubs = [self.create_publisher(Twist, topic, 1)
                          for topic in ("/key_cmd_vel", "/car1/cmd_vel")]
        self.fault_sub = self.create_subscription(String, "/move_control/fault", self._fault_callback, 1)
        self.cancel_sub = self.create_subscription(Bool, "/move_control/cancel", self._cancel_callback, 1)
        self.cancelled = False
        self.following = False
        self.fault = None
        self.supervisor_pid = None
        self.heartbeat_timer = self.create_timer(0.1, self._heartbeat)
        self.last_odom = None
        self.last_command = None
        self.odom_trace_sub = self.create_subscription(Odometry, "/lio/robo/odom", self._trace_odom, qos_profile_sensor_data)
        self.cmd_trace_sub = self.create_subscription(Twist, "/key_cmd_vel", self._trace_command, qos_profile_sensor_data)
        self.trace_timer = self.create_timer(0.2, self._trace_tick)
        self.path_sub = self.create_subscription(
            Path, "/astar_path", self._path_callback, 10
        )
        self.arrive_sub = self.create_subscription(
            Bool, "/arrive/finish", self._arrive_callback, 10
        )
        self.path_received = False
        self.arrived = False

    def require_active_maps(self, executor: SingleThreadedExecutor) -> None:
        names = ("map_server", "global_costmap_node", "local_costmap_node")
        clients = {name: self.create_client(GetState, f"/{name}/get_state") for name in names}
        futures, states = {}, {}
        try:
            until = time.monotonic() + 3.0
            while time.monotonic() < until and len(states) < len(names):
                for name, client in clients.items():
                    if name not in futures and client.service_is_ready():
                        futures[name] = client.call_async(GetState.Request())
                executor.spin_once(timeout_sec=0.05)
                for name, future in futures.items():
                    if future.done() and name not in states:
                        try:
                            states[name] = future.result().current_state.id
                        except Exception:
                            states[name] = None
            self._trace("map_preflight", states=states)
            if not all(states.get(name) == 3 for name in names):
                raise NavigationError(f"地图和代价地图服务未全部 active，拒绝发送移动目标：{states}")
        finally:
            for client in clients.values():
                self.destroy_client(client)

    def _trace(self, event: str, **values) -> None:
        print(json.dumps({"event": event, "time": time.time(), **values}, ensure_ascii=False), flush=True)

    def _trace_odom(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.last_odom = {"frame": msg.header.frame_id,
                          "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                          "x": p.x, "y": p.y,
                          "yaw_radians": math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))}

    def _trace_command(self, msg: Twist) -> None:
        self.last_command = {"received_at": time.time(), "linear_x": msg.linear.x, "angular_z": msg.angular.z}

    def _trace_tick(self) -> None:
        if self.following:
            self._trace("tracking", odom=self.last_odom, command=self.last_command)

    def _heartbeat(self) -> None:
        if self.cancelled:
            self.following = False
            self.fault = "收到外部停止请求"
        if self.supervisor_pid is not None and os.getppid() != self.supervisor_pid:
            self.following = False
            self.fault = "SSH 移动监控进程已退出"
        if self.following:
            self.heartbeat_pub.publish(Bool(data=True))

    def _fault_callback(self, msg: String) -> None:
        if self.following and msg.data:
            self.fault = msg.data
            if msg.data == "external stop requested":
                self.cancelled = True
                self.following = False

    def _cancel_callback(self, msg: Bool) -> None:
        if msg.data:
            self.cancelled = True
            self.following = False
            self.fault = "收到外部停止请求"

    def _path_callback(self, msg: Path) -> None:
        if msg.poses:
            self.path_received = True
            self._trace("path_received", frame=msg.header.frame_id,
                        points=[[p.pose.position.x, p.pose.position.y] for p in msg.poses])

    def _arrive_callback(self, msg: Bool) -> None:
        if msg.data:
            self.arrived = True

    def publish_start(self, value: bool) -> None:
        self._trace("start", enabled=value)
        msg = Bool()
        msg.data = value
        self.start_pub.publish(msg)

    def publish_goal(self, x: float, y: float, yaw: float) -> None:
        self._trace("goal", x=x, y=y, yaw_degrees=yaw)
        # The public API takes yaw in degrees; ROS quaternions use radians.
        half_yaw = math.radians(yaw) / 2.0
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0
        msg.pose.orientation.z = math.sin(half_yaw)
        msg.pose.orientation.w = math.cos(half_yaw)
        self.goal_pub.publish(msg)


def moveto(
    x: float,
    y: float,
    yaw: float,
    *,
    plan_timeout: float = 20.0,
    nav_timeout: float = 180.0,
    connection_timeout: float = 10.0,
    supervisor_pid: int | None = None,
) -> bool:
    """Navigate to ``(x, y, yaw)`` in the ``map`` frame.

    Args:
        x: Target x coordinate in meters.
        y: Target y coordinate in meters.
        yaw: Target heading in degrees, counterclockwise from map +X.
        plan_timeout: Seconds to wait for a non-empty ``/astar_path``.
        nav_timeout: Seconds to wait for ``/arrive/finish`` after starting.
        connection_timeout: Seconds to wait for navigation topics to connect.

    Returns:
        True once the controller reports arrival.

    Raises:
        NavigationError: If the stack is disconnected or planning/navigation
            does not complete before its timeout.

    This blocking function is intended to be called from a normal Python main
    thread, not from inside a ROS callback.
    """
    try:
        x, y, yaw = float(x), float(y), float(yaw)
        plan_timeout = float(plan_timeout)
        nav_timeout = float(nav_timeout)
        connection_timeout = float(connection_timeout)
    except (TypeError, ValueError) as exc:
        raise ValueError("x, y, yaw, and timeouts must be numbers") from exc

    values = (x, y, yaw, plan_timeout, nav_timeout, connection_timeout)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("x, y, yaw, and timeouts must be finite numbers")
    if plan_timeout <= 0.0 or nav_timeout <= 0.0 or connection_timeout <= 0.0:
        raise ValueError("timeouts must be greater than zero")

    initialized_here = not rclpy.ok()
    if initialized_here:
        rclpy.init(args=None)

    node: Optional[_MoveToNode] = None
    executor: Optional[SingleThreadedExecutor] = None
    try:
        node = _MoveToNode()
        node.supervisor_pid = supervisor_pid
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        # Require the planner, controller, path publisher, and arrival signal
        # before publishing a one-shot goal.
        connect_deadline = time.monotonic() + connection_timeout
        while time.monotonic() < connect_deadline:
            connected = (
                node.goal_pub.get_subscription_count() > 0
                and node.start_pub.get_subscription_count() > 0
                and node.path_sub.get_publisher_count() > 0
                and node.arrive_sub.get_publisher_count() > 0
                and node.heartbeat_pub.get_subscription_count() > 0
            )
            if connected:
                break
            executor.spin_once(timeout_sec=0.1)
        else:
            raise NavigationError(
                "导航话题未全部连接。请确认 navigation.launch.py 已启动，"
                "并检查 /move_base_simple/goal、/astar_path、/start、/arrive/finish。"
            )

        # Stop any prior path first. A successful new path also resets the
        # controller's start flag, so we only enable it after path reception.
        node.publish_start(False)
        executor.spin_once(timeout_sec=0.1)
        node.require_active_maps(executor)
        if node.cancelled:
            raise NavigationCanceled("规划前收到外部停止请求")
        node.publish_goal(x, y, yaw)

        plan_deadline = time.monotonic() + plan_timeout
        while not node.path_received and time.monotonic() < plan_deadline:
            executor.spin_once(timeout_sec=0.1)
            if node.cancelled:
                raise NavigationCanceled("等待路径期间收到外部停止请求")
        if not node.path_received:
            raise NavigationError(
                "等待规划路径超时；规划器可能未找到可行路径。机器人保持停止。"
            )

        # Let the controller consume the path callback before enabling it.
        settle_deadline = time.monotonic() + 0.2
        while time.monotonic() < settle_deadline:
            executor.spin_once(timeout_sec=0.05)

        node.arrived = False
        if node.cancelled:
            raise NavigationCanceled("收到外部停止请求，拒绝开始跟踪")
        node.fault = None
        node.following = True
        node._heartbeat()
        # Heartbeat and start travel on different topics. Allow discovery and
        # delivery of the lease before the one-shot start request.
        lease_deadline = time.monotonic() + 0.2
        while time.monotonic() < lease_deadline:
            executor.spin_once(timeout_sec=0.05)
        if node.fault:
            if node.cancelled:
                raise NavigationCanceled(node.fault)
            raise NavigationError(node.fault)
        node.publish_start(True)
        nav_deadline = time.monotonic() + nav_timeout
        while not node.arrived and time.monotonic() < nav_deadline:
            executor.spin_once(timeout_sec=0.1)
            if node.fault:
                if node.cancelled:
                    raise NavigationCanceled(node.fault)
                raise NavigationError(f"控制器停止跟踪：{node.fault}")
        if not node.arrived:
            raise NavigationError(
                "等待到达信号超时；机器人已发送停止跟踪指令。"
            )

        node.get_logger().info(
            f"已到达目标: x={float(x):.4f}, y={float(y):.4f}, yaw={float(yaw):.4f}°"
        )
        return True
    finally:
        if node is not None:
            node.following = False
            # Repeat the stop while DDS is still alive. Controller/base leases
            # cover abrupt SIGKILL or loss of the SSH connection.
            if rclpy.ok():
                deadline = time.monotonic() + 0.3
                while time.monotonic() < deadline:
                    node.publish_start(False)
                    node.heartbeat_pub.publish(Bool(data=False))
                    for pub in node.zero_pubs:
                        pub.publish(Twist())
                    if executor is not None:
                        executor.spin_once(timeout_sec=0.05)
            if executor is not None:
                executor.remove_node(node)
            node.destroy_node()
        if initialized_here and rclpy.ok():
            rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Navigate the base to a map-frame x, y, yaw goal. Yaw is in degrees."
    )
    parser.add_argument("x", type=float, help="target x in meters")
    parser.add_argument("y", type=float, help="target y in meters")
    parser.add_argument("yaw", type=float, help="target yaw in degrees")
    parser.add_argument("--plan-timeout", type=float, default=20.0)
    parser.add_argument("--nav-timeout", type=float, default=180.0)
    parser.add_argument("--connection-timeout", type=float, default=10.0)
    parser.add_argument("--supervisor-pid", type=int, help=argparse.SUPPRESS)
    args = parser.parse_args()

    try:
        moveto(
            args.x,
            args.y,
            args.yaw,
            plan_timeout=args.plan_timeout,
            nav_timeout=args.nav_timeout,
            connection_timeout=args.connection_timeout,
            supervisor_pid=args.supervisor_pid,
        )
    except NavigationCanceled as exc:
        print(f"moveto canceled: {exc}", file=sys.stderr)
        return 130
    except (NavigationError, ValueError) as exc:
        print(f"moveto failed: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("moveto interrupted", file=sys.stderr)
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
