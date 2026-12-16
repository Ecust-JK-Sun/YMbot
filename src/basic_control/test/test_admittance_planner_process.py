"""Process isolation, error propagation and cancellation without ROS or motion."""

from concurrent.futures import ThreadPoolExecutor
import ctypes
import os
from pathlib import Path
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from basic_control.x_admittance_planner_process import ProcessPlanner  # noqa: E402
from basic_control.x_admittance_ik import JointSegmentLimitError  # noqa: E402


class StubChecker:
    def _perform_collision_check(self, q):
        return bool(q[0] > 9.)

    def status(self):
        return {"backend": "test_only"}

    def shutdown(self):
        pass


class StubPlanner:
    def __init__(self, node, q, parameters, config):
        if parameters.get("initialization_error"):
            raise ValueError("invalid robot model")
        self.p = parameters
        self.checker = StubChecker()

    def verify_model_feedback(self, snapshot):
        return snapshot["q"].copy()

    def plan(self, snapshot, target, reference, direction):
        self.diagnostics_callback({"stage": "joint_path_validation", "worker_pid": os.getpid()})
        if self.p.get("crash"):
            os._exit(23)
        if self.p.get("hold_gil_sec"):
            # PyDLL retains the GIL during this native call. In the old in-process
            # worker, even a private TF thread could not run during this delay.
            libc = ctypes.PyDLL(None)
            libc.usleep(ctypes.c_uint(int(self.p["hold_gil_sec"] * 1e6)))
        error = self.p.get("error")
        if error == "joint":
            raise JointSegmentLimitError("IK joint step too large")
        if error:
            raise ValueError(error)
        self.diagnostics_callback({"stage": "complete", "worker_pid": os.getpid()})
        return snapshot["q"][:7] + .005


@pytest.fixture
def make_planner():
    planners = []

    def create(**parameters):
        planner = ProcessPlanner(__name__, "StubPlanner", np.zeros(20), parameters, None)
        planners.append(planner)
        planner.initialize()
        return planner

    yield create
    for planner in planners:
        planner.close()
        assert not planner._process.is_alive()


def wait_for(predicate, timeout=3.):
    end = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < end, "timed out waiting for test worker"
        time.sleep(.01)


def test_worker_has_its_own_pid_and_returns_validated_results(make_planner):
    planner = make_planner()
    q = np.linspace(-.1, .1, 20)
    assert planner.is_available() and planner.status()["pid"] != os.getpid()
    np.testing.assert_array_equal(planner.verify_model_feedback({"q": q}), q)
    assert not planner.checker._perform_collision_check(q)
    np.testing.assert_allclose(planner.plan({"q": q}, None, None, None), q[:7] + .005)
    assert planner.last_diagnostics["worker_pid"] != os.getpid()
    assert planner.last_diagnostics["stage"] == "complete"


@pytest.mark.parametrize("error", ["robot self-collision on joint segment",
                                   "URDF FK and feedback TF disagree", "joint"])
def test_failed_validation_never_returns_an_unchecked_goal(make_planner, error):
    planner = make_planner(error=error)
    expected = JointSegmentLimitError if error == "joint" else ValueError
    with pytest.raises(expected):
        planner.plan({"q": np.zeros(20)}, None, None, None)


def test_native_gil_hold_in_worker_does_not_block_parent_callbacks(make_planner):
    planner = make_planner(hold_gil_sec=.5)
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(planner.plan, {"q": np.zeros(20)}, None, None, None)
        wait_for(lambda: planner.last_diagnostics is not None)
        assert planner.last_diagnostics["stage"] == "joint_path_validation"
        ticks = [time.monotonic()]
        while not future.done():
            time.sleep(.01)
            ticks.append(time.monotonic())
        assert len(ticks) >= 10
        assert max(b-a for a, b in zip(ticks, ticks[1:])) < .25
        np.testing.assert_allclose(future.result(), np.full(7, .005))


def test_close_interrupts_an_inflight_request_and_reaps_worker(make_planner):
    planner = make_planner(hold_gil_sec=3.)
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(planner.plan, {"q": np.zeros(20)}, None, None, None)
        wait_for(lambda: planner.last_diagnostics is not None)
        planner.close()
        with pytest.raises(RuntimeError, match="planner"):
            future.result(timeout=2.)
    assert not planner.is_alive()
    planner.close()  # Teardown remains idempotent after an interrupted request.


def test_worker_crash_is_a_failure_and_invalidates_the_cached_planner(make_planner):
    planner = make_planner(crash=True)
    with pytest.raises(RuntimeError, match="planner"):
        planner.plan({"q": np.zeros(20)}, None, None, None)
    assert not planner.is_available()


def test_initialization_error_is_reported_before_any_planning(make_planner):
    with pytest.raises(ValueError, match="invalid robot model"):
        make_planner(initialization_error=True)
