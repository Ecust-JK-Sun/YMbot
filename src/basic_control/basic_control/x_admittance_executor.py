"""Bounded callback dispatch for the workspace's Jazzy rclpy executor.

Keep rclpy's DDS wait set, callback groups and coroutine handling.  Replace only
MultiThreadedExecutor's per-dispatch copy/scan of its submitted-Future list.
One Task may have at most one worker invocation queued/running, and completions
are reclaimed once via the worker Future's notification.
"""

from collections import deque
from threading import Condition
import time

from rclpy.exceptions import InvalidHandle
from rclpy.executors import (
    ConditionReachedException, ExternalShutdownException, MultiThreadedExecutor,
    ShutdownException, TimeoutException, TimeoutObject,
)


class ManagedMultiThreadedExecutor(MultiThreadedExecutor):
    """Use the existing worker pool without building an unbounded dispatch queue.

    Like rclpy's executor, spin_once must be called from only one thread.
    The small use of protected rclpy members is confined to this adapter; no
    installed ROS modules or Task methods are changed.
    """

    def __init__(self, num_threads=4, *, context=None):
        if not isinstance(num_threads, int) or isinstance(num_threads, bool) or num_threads < 1:
            raise ValueError("num_threads must be a positive integer")
        super().__init__(num_threads=num_threads, context=context)
        self._worker_limit = num_threads
        self._dispatch_condition = Condition()
        self._submitted = {}
        self._completed = deque()
        self._closing = False
        self._wait_condition = lambda: False
        self._ready_condition = self._completion_ready
        self._counts = dict(submitted=0, completed=0, yielded=0, cancelled=0,
                            duplicate_submissions_skipped=0, peak_in_flight=0)
        self._durations = {
            name: dict(count=0, total_sec=0., last_sec=0., max_sec=0.)
            for name in ("worker_queue_wait", "worker_run")
        }

    def wake(self):
        # Context shutdown must also wake a spin_once waiting for worker capacity.
        condition = getattr(self, "_dispatch_condition", None)
        if condition is not None:
            with condition:
                condition.notify_all()
        try:
            super().wake()
        except InvalidHandle:
            # The context can be shut down concurrently with a worker completing.
            pass

    def _record_duration(self, name, duration):
        with self._dispatch_condition:
            value = self._durations[name]
            value["count"] += 1
            value["total_sec"] += duration
            value["last_sec"] = duration
            value["max_sec"] = max(value["max_sec"], duration)

    def _run_task(self, task, submitted_at):
        started = time.monotonic()
        self._record_duration("worker_queue_wait", started - submitted_at)
        try:
            task()
        finally:
            self._record_duration("worker_run", time.monotonic() - started)

    def _worker_done(self, task, worker_future):
        with self._dispatch_condition:
            self._completed.append((task, worker_future))
            self._dispatch_condition.notify_all()
        self.wake()

    def _reap_completed(self):
        while True:
            with self._dispatch_condition:
                if not self._completed:
                    return
                task, worker_future = self._completed.popleft()
                _, entity, node = self._submitted.pop(task)
                self._counts["completed"] += 1
                if task.cancelled():
                    self._counts["cancelled"] += 1
                elif not task.done():
                    # A coroutine yielded: rclpy may resume it on a later dispatch.
                    self._counts["yielded"] += 1
            # Propagate both worker failures and callback exceptions on the spin
            # thread, including when no further DDS callback becomes ready.
            worker_future.result()
            if task.done():
                task.result()
            elif not task.cancelled():
                # Only suspended coroutines return to rclpy's ready-task list.
                # Queued/running worker invocations stay out of that list, so
                # the ready iterator doesn't repeatedly select the same Task.
                with self._tasks_lock:
                    self._tasks.append((task, entity, node))
                self.wake()

    def _completion_ready(self):
        with self._dispatch_condition:
            return bool(self._completed) or self._closing or self._wait_condition()

    def _submit_task(self, task, entity, node):
        with self._dispatch_condition:
            if self._closing or self._is_shutdown:
                return
            if task in self._submitted:
                self._counts["duplicate_submissions_skipped"] += 1
                return
            if task.cancelled():
                return
            if task.done():
                task.result()
                return
            with self._tasks_lock:
                self._tasks = [entry for entry in self._tasks if entry[0] is not task]
            future = self._executor.submit(self._run_task, task, time.monotonic())
            self._submitted[task] = (future, entity, node)
            self._counts["submitted"] += 1
            self._counts["peak_in_flight"] = max(
                self._counts["peak_in_flight"], len(self._submitted))
        # concurrent.futures callbacks don't create another rclpy Task. A Task's
        # own done callback would add work to the very queue being reclaimed.
        future.add_done_callback(lambda finished: self._worker_done(task, finished))

    def _spin_once_impl(self, timeout_sec=None, wait_condition=lambda: False):
        self._wait_condition = wait_condition
        self._reap_completed()
        timeout = timeout_sec.timeout if isinstance(timeout_sec, TimeoutObject) else timeout_sec
        if timeout is not None and timeout < 0:
            timeout = None
        with self._dispatch_condition:
            if self._closing or self._is_shutdown or wait_condition():
                return
            saturated = len(self._submitted) >= self._worker_limit
            if saturated:
                # Leave ready callbacks in rclpy/DDS until a worker is free.
                # Condition.wait releases the GIL; don't submit no-op duplicates
                # or keep scanning while all four callbacks are executing.
                self._dispatch_condition.wait_for(
                    lambda: (bool(self._completed) or self._closing or
                             not self.context.ok() or wait_condition()), timeout=timeout)
        if saturated:
            self._reap_completed()
            return
        try:
            task, entity, node = self.wait_for_ready_callbacks(
                timeout_sec, None, self._ready_condition)
        except (ExternalShutdownException, ShutdownException, TimeoutException,
                ConditionReachedException):
            pass
        else:
            self._submit_task(task, entity, node)
        self._reap_completed()

    def scheduling_status(self):
        with self._dispatch_condition:
            result = {
                "backend": "managed_multithreaded",
                "worker_threads": self._worker_limit,
                "in_flight": len(self._submitted),
                "completion_queue": len(self._completed),
                **self._counts,
            }
            for name, value in self._durations.items():
                result[name + "_ms"] = {
                    "count": value["count"], "last": value["last_sec"] * 1000.,
                    "mean": value["total_sec"] * 1000. / max(1, value["count"]),
                    "max": value["max_sec"] * 1000.,
                }
        with self._tasks_lock:
            result["rclpy_tasks"] = len(self._tasks)
        return result

    def shutdown(self, timeout_sec=None):
        with self._dispatch_condition:
            self._closing = True
            self._is_shutdown = True
            self._dispatch_condition.notify_all()
        self.wake()
        # Keep nodes/guards alive until running worker invocations have ended.
        # The application's stop phase drains Action cancellation before here.
        self._executor.shutdown(wait=True)
        try:
            self._reap_completed()
        finally:
            result = super().shutdown(timeout_sec=timeout_sec)
        return result
