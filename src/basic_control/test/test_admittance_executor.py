"""Real rclpy tasks and isolated DDS/Action lifecycle; never use robot endpoints."""

from pathlib import Path
import os
import sys
import threading
import time

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

pytestmark = pytest.mark.skipif(
    os.environ.get("YMBOT_RUN_ISOLATED_ROS_TESTS") != "1",
    reason="requires an explicitly isolated ROS domain")


def wait_for(predicate, timeout=3.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.002)
    assert predicate(), "isolated executor condition timed out"


@pytest.fixture
def executor():
    import rclpy
    from rclpy.context import Context
    from basic_control.x_admittance_executor import ManagedMultiThreadedExecutor

    assert os.environ.get("ROS_DOMAIN_ID") not in (None, "0", "7")
    context = Context()
    rclpy.init(args=[], context=context)
    value = ManagedMultiThreadedExecutor(num_threads=4, context=context)
    try:
        yield value
    finally:
        value.shutdown()
        rclpy.shutdown(context=context)


def test_task_burst_waits_for_worker_capacity_without_duplicate_execution(executor):
    release = threading.Event()
    calls, running, maximum = [], [0], [0]
    lock = threading.Lock()

    def callback(index):
        with lock:
            calls.append(index)
            running[0] += 1
            maximum[0] = max(maximum[0], running[0])
        assert release.wait(3.)
        with lock:
            running[0] -= 1
        return index

    tasks = [executor.create_task(callback, index) for index in range(64)]
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        wait_for(lambda: len(calls) == 4)
        time.sleep(.05)
        status = executor.scheduling_status()
        assert status["in_flight"] == status["submitted"] == 4
        assert len(calls) == 4  # Remaining unique work stays in rclpy, not the pool queue.
        release.set()
        wait_for(lambda: all(task.done() for task in tasks))
        wait_for(lambda: executor.scheduling_status()["in_flight"] == 0)
        assert [task.result() for task in tasks] == list(range(64))
        assert sorted(calls) == list(range(64)) and maximum[0] <= 4
        assert executor.scheduling_status()["peak_in_flight"] <= 4
    finally:
        release.set()
        executor.shutdown()
        thread.join(timeout=2.)
        assert not thread.is_alive()


def test_repeated_ready_notification_does_not_resubmit_running_task(executor, monkeypatch):
    entered, release = threading.Event(), threading.Event()
    calls = []

    def callback():
        calls.append(1)
        entered.set()
        assert release.wait(3.)

    task = executor.create_task(callback)
    # Force the ready-iterator race: a previously yielded task can still appear
    # in its cached snapshot before a worker has marked that task executing.
    monkeypatch.setattr(executor, "wait_for_ready_callbacks", lambda *args: (task, None, None))
    try:
        executor.spin_once(timeout_sec=0.)
        assert entered.wait(1.)
        for _ in range(100):
            executor.spin_once(timeout_sec=0.)
        status = executor.scheduling_status()
        assert status["submitted"] == 1 and status["duplicate_submissions_skipped"] == 100
        release.set()
        wait_for(task.done)
        executor.spin_once(timeout_sec=0.)
        assert calls == [1] and executor.scheduling_status()["in_flight"] == 0
    finally:
        release.set()


def test_cancelled_tasks_are_not_retained_as_unfinished_worker_futures(executor):
    task = executor.create_task(lambda: pytest.fail("cancelled callback executed"))
    task.cancel()
    for _ in range(5):
        executor.spin_once(timeout_sec=0.)
    assert task.cancelled() and not task.done()  # Jazzy cancellation differs from done().
    status = executor.scheduling_status()
    assert status["in_flight"] == status["completion_queue"] == status["submitted"] == 0
    assert status["rclpy_tasks"] == 0


def test_yielded_coroutine_resumes_and_its_done_callback_runs(executor):
    from rclpy.task import Future

    result = Future(executor=executor)
    callbacks = []

    async def callback():
        return (await result) + 1

    task = executor.create_task(callback)
    task.add_done_callback(lambda done: callbacks.append(done.result()))
    setter = threading.Timer(.05, lambda: result.set_result(41))
    setter.start()
    try:
        executor.spin_until_future_complete(task, timeout_sec=2.)
        deadline = time.monotonic() + 1.
        while not callbacks and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.01)
        assert task.done() and task.result() == 42 and callbacks == [42]
        assert executor.scheduling_status()["yielded"] >= 1
        assert executor.scheduling_status()["peak_in_flight"] <= 4
    finally:
        setter.join(timeout=1.)


def test_callback_exception_propagates_even_without_another_dds_message(executor):
    def callback():
        raise ValueError("isolated callback failed")

    executor.create_task(callback)
    with pytest.raises(ValueError, match="isolated callback failed"):
        # Completion must wake the ROS wait set and the exception must reach the
        # spin caller, rather than waiting indefinitely for unrelated DDS work.
        executor.spin()
    assert executor.scheduling_status()["in_flight"] == 0


def test_spin_once_timeout_is_respected_while_all_workers_are_busy(executor):
    release = threading.Event()
    tasks = [executor.create_task(lambda: release.wait(3.)) for _ in range(4)]
    try:
        for _ in range(4):
            executor.spin_once(timeout_sec=0.)
        wait_for(lambda: all(task.executing() for task in tasks))
        started = time.monotonic()
        executor.spin_once(timeout_sec=.02)
        elapsed = time.monotonic() - started
        assert .015 <= elapsed < .2
        assert executor.scheduling_status()["submitted"] == 4
    finally:
        release.set()


def test_shutdown_joins_callbacks_before_their_node_is_destroyed(executor):
    from rclpy.node import Node

    node = Node("isolated_executor_shutdown", context=executor.context)
    executor.add_node(node)
    entered, release, finished = threading.Event(), threading.Event(), threading.Event()

    def callback():
        entered.set()
        assert release.wait(3.)
        assert node.get_clock().now().nanoseconds > 0  # ROS entities still alive.
        finished.set()

    executor.create_task(callback)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    closer = None
    try:
        assert entered.wait(1.)
        closer = threading.Thread(target=executor.shutdown)
        closer.start()
        time.sleep(.03)
        assert closer.is_alive() and not finished.is_set()
        release.set()
        closer.join(timeout=2.)
        spinner.join(timeout=2.)
        assert finished.is_set() and not closer.is_alive() and not spinner.is_alive()
        assert executor.scheduling_status()["in_flight"] == 0
    finally:
        release.set()
        if closer is not None:
            closer.join(timeout=2.)
        executor.shutdown()
        spinner.join(timeout=2.)
        node.destroy_node()


@pytest.mark.parametrize("stop_before_acceptance", [False, True])
def test_stop_service_drains_real_action_including_late_acceptance(executor, stop_before_acceptance):
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.node import Node
    from std_srvs.srv import Trigger
    from basic_control.x_admittance_action import ActionStream

    node = Node("isolated_executor_action", context=executor.context)
    executor.add_node(node)
    lock = threading.RLock()
    goal_received, allow_acceptance = threading.Event(), threading.Event()
    executed, cancelled, failures, ticks = [], [], [], []
    if not stop_before_acceptance:
        allow_acceptance.set()

    def goal_callback(_request):
        goal_received.set()
        assert allow_acceptance.wait(3.)
        return GoalResponse.ACCEPT

    def execute_callback(handle):
        executed.append(1)
        deadline = time.monotonic() + 3.
        while not handle.is_cancel_requested and time.monotonic() < deadline:
            time.sleep(.002)
        if handle.is_cancel_requested:
            cancelled.append(1)
            handle.canceled()
        else:
            handle.abort()
        return FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.SUCCESSFUL)

    action = "/isolated_executor_action/follow_joint_trajectory"
    server = ActionServer(node, FollowJointTrajectory, action, execute_callback,
        callback_group=ReentrantCallbackGroup(), goal_callback=goal_callback,
        cancel_callback=lambda request: CancelResponse.ACCEPT)
    stream = ActionStream(node, action, lock, failures.append, ReentrantCallbackGroup(),
                          .15, .03, enforce_timing_limits=False)

    def stop_callback(_request, response):
        with lock:
            stream.cancel()
        response.success = True
        return response

    service = node.create_service(Trigger, "/isolated_executor_action/stop", stop_callback,
                                  callback_group=ReentrantCallbackGroup())
    client = node.create_client(Trigger, "/isolated_executor_action/stop",
                                callback_group=ReentrantCallbackGroup())
    timer = node.create_timer(.02, lambda: ticks.append(time.monotonic()),
                              callback_group=ReentrantCallbackGroup())
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        wait_for(lambda: stream.client.server_is_ready() and client.service_is_ready())
        with lock:
            assert stream.submit([0.] * 7)
        assert goal_received.wait(1.)
        if not stop_before_acceptance:
            wait_for(lambda: bool(stream.handles) and bool(executed))
        before = len(ticks)
        response = client.call_async(Trigger.Request())
        wait_for(response.done)
        assert response.result().success
        if stop_before_acceptance:
            with lock:
                assert stream.draining and not stream.submit([.01] * 7)
            # A blocked Action callback must leave other workers available for
            # the stop service, watchdog/timer and the late cancel response.
            wait_for(lambda: len(ticks) >= before + 3)
        allow_acceptance.set()
        wait_for(lambda: stream.quiescent and not stream.draining)
        assert executed == cancelled == [1] and failures == [] and stream.sent == 1
        assert executor.scheduling_status()["peak_in_flight"] <= 4
    finally:
        allow_acceptance.set()
        with lock:
            stream.cancel()
        executor.shutdown()
        spinner.join(timeout=2.)
        assert not spinner.is_alive()
        timer.cancel()
        stream.client.destroy()
        server.destroy()
        node.destroy_node()
