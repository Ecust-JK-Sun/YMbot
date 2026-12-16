"""Spawned numerical planner with no ROS context or robot command interfaces."""

from importlib import import_module
import logging
import multiprocessing
import signal
import threading
import time
from types import SimpleNamespace

import numpy as np

from .x_admittance_ik import JointSegmentLimitError


def _planner_worker(connection, module_name, class_name, q, parameters, config):
    # Ctrl+C belongs to the ROS parent, which cancels motion before closing us.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    planner = None
    request_id = None
    try:
        planner_type = getattr(import_module(module_name), class_name)
        node = SimpleNamespace(get_logger=lambda: logging.getLogger("admittance_planner_worker"))
        planner = planner_type(node, q, parameters, config)

        def diagnostics(value):
            connection.send({"kind": "diagnostics", "id": request_id, "value": value})

        planner.diagnostics_callback = diagnostics
        planner.timing_callback = lambda value: connection.send(
            {"kind": "timing", "id": request_id, "value": value})
        collision_status = getattr(planner.checker, "status", lambda: None)()
        connection.send({"kind": "ready", "collision_check": collision_status})
        while True:
            request = connection.recv()
            if request["method"] == "close":
                break
            request_id = request["id"]
            try:
                method, args = request["method"], request["args"]
                if method == "plan":
                    value = planner.plan(*args)
                elif method == "verify_model_feedback":
                    value = planner.verify_model_feedback(*args)
                elif method == "collision_check":
                    value = planner.checker._perform_collision_check(*args)
                else:
                    raise ValueError(f"unknown planner operation: {method}")
                connection.send({"kind": "result", "id": request_id, "value": value})
            except Exception as exc:
                connection.send({"kind": "error", "id": request_id,
                                 "error_type": type(exc).__name__, "message": str(exc)})
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        try:
            connection.send({"kind": "error", "id": request_id,
                             "error_type": type(exc).__name__, "message": str(exc)})
        except (OSError, EOFError):
            pass
    finally:
        if planner is not None:
            close = getattr(planner, "close", planner.checker.shutdown)
            close()
        connection.close()


class _RemoteCollisionChecker:
    def __init__(self, planner):
        self.planner = planner

    def _perform_collision_check(self, q):
        return self.planner._call("collision_check", q)


class ProcessPlanner:
    """One persistent spawn process; the parent alone validates and sends motion.

    Waiting on the pipe releases the parent's GIL. There is no fallback to an
    unchecked goal on worker failure. Existing generation/feedback/path guards
    still fence every returned result before the parent's Action submission.
    """

    def __init__(self, module_name, class_name, q, parameters, config):
        context = multiprocessing.get_context("spawn")
        self._connection, child = context.Pipe()
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self._ready = False
        self._sequence = 0
        self._collision_status = None
        self.last_diagnostics = None
        self.timing_callback = None
        self.last_rpc_duration_sec = None
        self.locked_body_neck = np.asarray(q[14:], dtype=float).copy()
        self.checker = _RemoteCollisionChecker(self)
        self._process = context.Process(
            target=_planner_worker,
            args=(child, module_name, class_name, q, parameters, config),
            name="admittance-numerical-planner", daemon=True)
        try:
            self._process.start()
        except Exception:
            self._connection.close()
            raise
        finally:
            child.close()

    def _receive(self):
        while not self._closed.is_set():
            try:
                if self._connection.poll(.02):
                    return self._connection.recv()
            except (OSError, EOFError) as exc:
                raise RuntimeError("numerical planner connection closed") from exc
            if not self._process.is_alive():
                raise RuntimeError(
                    f"numerical planner exited: exitcode={self._process.exitcode}")
        raise RuntimeError("numerical planner is closed")

    @staticmethod
    def _raise_error(message):
        error = message["message"]
        if message.get("error_type") == "JointSegmentLimitError":
            raise JointSegmentLimitError(error)
        if message.get("error_type") in ("ValueError", "TypeError", "FloatingPointError"):
            raise ValueError(error)
        raise RuntimeError(f"numerical planner: {error}")

    def initialize(self):
        with self._lock:
            self._initialize_locked()

    def _initialize_locked(self):
        if self._closed.is_set():
            raise RuntimeError("numerical planner is closed")
        if self._ready:
            return
        message = self._receive()
        if message["kind"] == "error":
            self._raise_error(message)
        if message["kind"] != "ready":
            raise RuntimeError("unexpected numerical planner initialization reply")
        self._collision_status = message.get("collision_check")
        self._ready = True

    def _call(self, method, *args):
        with self._lock:
            self._initialize_locked()
            self._sequence += 1
            request_id = self._sequence
            started = time.monotonic()
            try:
                self._connection.send({"id": request_id, "method": method, "args": args})
                while True:
                    message = self._receive()
                    if message.get("id") != request_id:
                        raise RuntimeError("unexpected numerical planner request identifier")
                    if message["kind"] == "diagnostics":
                        self.last_diagnostics = message["value"]
                    elif message["kind"] == "timing":
                        if self.timing_callback is not None:
                            self.timing_callback(message["value"])
                    elif message["kind"] == "result":
                        return message["value"]
                    elif message["kind"] == "error":
                        self._raise_error(message)
                    else:
                        raise RuntimeError("unexpected numerical planner reply")
            except (OSError, EOFError) as exc:
                raise RuntimeError("numerical planner connection failed") from exc
            finally:
                self.last_rpc_duration_sec = time.monotonic() - started

    def verify_model_feedback(self, snapshot):
        return self._call("verify_model_feedback", snapshot)

    def is_alive(self):
        return not self._closed.is_set() and self._process.is_alive()

    def is_available(self):
        return self._ready and self.is_alive()

    def plan(self, snapshot, target, reference, direction):
        return self._call("plan", snapshot, target, reference, direction)

    def status(self):
        return {"backend": "spawn_process", "pid": self._process.pid,
                "ready": self._ready, "alive": self._process.is_alive(),
                "exitcode": self._process.exitcode,
                "last_rpc_duration_sec": self.last_rpc_duration_sec,
                "collision_check": self._collision_status}

    def close(self):
        if self._closed.is_set():
            return
        self._closed.set()
        acquired = self._lock.acquire(blocking=False)
        try:
            if acquired and self._process.is_alive():
                try:
                    self._connection.send({"method": "close"})
                except (OSError, EOFError):
                    pass
                self._process.join(timeout=.5)
            if self._process.is_alive():
                self._process.terminate()
                self._process.join(timeout=.5)
            if self._process.is_alive():
                self._process.kill()
                self._process.join(timeout=.5)
            self._connection.close()
        finally:
            if acquired:
                self._lock.release()
