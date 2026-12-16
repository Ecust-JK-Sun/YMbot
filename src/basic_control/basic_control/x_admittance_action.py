"""Short action goals with cancellation fences for one left-arm controller."""

import time
import uuid

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from rclpy.action import ActionClient
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectoryPoint
from unique_identifier_msgs.msg import UUID

from .x_admittance_core import LEFT_JOINTS


class ActionStream:
    """The node's RLock serializes all access, including these async callbacks.

    A goal accepted after stop is immediately cancelled, never adopted as active.
    No replacement can be submitted until the cancellation drain has completed.
    """

    def __init__(self, node, name, lock, failed, group, horizon, tolerance,
                 *, enforce_timing_limits=True, metrics=None, wait_on_cancel_rejection=False):
        self.node, self.lock, self.failed = node, lock, failed
        self.name = name
        self.client = ActionClient(node, FollowJointTrajectory, name, callback_group=group)
        self.horizon, self.tolerance = horizon, tolerance
        self.enforce_timing_limits = enforce_timing_limits
        self.wait_on_cancel_rejection = wait_on_cancel_rejection
        self.metrics = metrics
        self.epoch = self.sequence = 0
        self.pending = None
        self.handles = {}
        self.owned_ids = set()
        self.cancelled_at = None
        self.sent = 0

    @property
    def draining(self):
        return self.cancelled_at is not None and (self.pending is not None or bool(self.handles))

    @property
    def quiescent(self):
        return self.pending is None and not self.handles

    def submit(self, goal):
        if self.pending is not None or self.draining:
            return False
        if not self.client.server_is_ready():
            raise ValueError("left trajectory action server unavailable")
        self.cancelled_at = None
        message = FollowJointTrajectory.Goal()
        message.trajectory.joint_names = list(LEFT_JOINTS)
        # Let JTC interpolate from its current state. An explicit t=0 point
        # copied before asynchronous IK would pull the arm back to old feedback.
        point = JointTrajectoryPoint()
        point.positions = [float(x) for x in goal]
        point.time_from_start = Duration(seconds=self.horizon).to_msg()
        message.trajectory.points.append(point)
        for name in LEFT_JOINTS:
            message.path_tolerance.append(JointTolerance(name=name, position=self.tolerance))
            message.goal_tolerance.append(JointTolerance(name=name, position=self.tolerance))
        # Zero delegates timing to the controller; its own configuration is not
        # changed by this node's untimed mode.
        message.goal_time_tolerance = Duration(
            seconds=.2 if self.enforce_timing_limits else 0.).to_msg()
        identifier = UUID(uuid=list(uuid.uuid4().bytes))
        self.owned_ids.add(bytes(identifier.uuid))
        self.sequence += 1
        token = (self.epoch, self.sequence)
        self.pending = (token, time.monotonic())
        try:
            future = self.client.send_goal_async(message, goal_uuid=identifier)
            self.sent += 1
            if self.metrics is not None:
                self.metrics.record("joint_goal_submit", goal_sequence=self.sequence,
                                    action_name=self.name)
            future.add_done_callback(lambda result: self._accepted(token, result))
        except Exception:
            self.pending = None
            raise
        return True

    def _accepted(self, token, future):
        with self.lock:
            acceptance_wait_ms = None
            if self.pending is not None and self.pending[0] == token:
                acceptance_wait_ms = (time.monotonic()-self.pending[1])*1000
                self.pending = None
            try:
                handle = future.result()
                if not handle.accepted:
                    if token[0] == self.epoch:
                        self.failed("left controller rejected trajectory")
                    return
                self.handles[token] = handle
                if self.metrics is not None:
                    self.metrics.record("joint_goal_accepted", goal_sequence=token[1],
                                        acceptance_wait_ms=acceptance_wait_ms)
                result = handle.get_result_async()
                result.add_done_callback(lambda done: self._finished(token, done))
                if token[0] != self.epoch:
                    self._cancel_handle(handle)
            except Exception as exc:
                self.failed(f"trajectory acceptance error: {exc}")

    def _finished(self, token, future):
        with self.lock:
            self.handles.pop(token, None)
            try:
                wrapped = future.result()
                if token != (self.epoch, self.sequence):
                    return  # An older segment was replaced, or stop fenced it off.
                if (wrapped.status != GoalStatus.STATUS_SUCCEEDED
                        or wrapped.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
                    self.failed(f"trajectory failed: {wrapped.result.error_string}")
            except Exception as exc:
                self.failed(f"trajectory result error: {exc}")

    def _cancel_handle(self, handle):
        try:
            future = handle.cancel_goal_async()
            future.add_done_callback(self._cancel_response)
        except Exception as exc:
            self.failed(f"trajectory cancellation error: {exc}")

    def _cancel_response(self, future):
        with self.lock:
            try:
                response = future.result()
                code = response.return_code
                if code in (CancelGoal.Response.ERROR_NONE, CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID,
                            CancelGoal.Response.ERROR_GOAL_TERMINATED):
                    return
                if code == CancelGoal.Response.ERROR_REJECTED and self.wait_on_cancel_rejection:
                    # Keep draining until the original result arrives. The task
                    # owns the stop deadline and the subsequent settling check.
                    return
                self.failed(f"controller rejected cancellation: {code}")
            except Exception as exc:
                self.failed(f"trajectory cancellation response error: {exc}")

    def cancel(self):
        self.epoch += 1
        self.cancelled_at = time.monotonic()
        for handle in list(self.handles.values()):
            self._cancel_handle(handle)

    def check_deadlines(self, now, timeout):
        if not self.enforce_timing_limits:
            return
        if self.pending is not None and now - self.pending[1] > timeout:
            raise ValueError("trajectory acceptance timeout")
        if self.draining and now - self.cancelled_at > timeout:
            raise ValueError("trajectory cancellation/result timeout")
