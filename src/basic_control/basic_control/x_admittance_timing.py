"""Bounded callback timing counters; no logging or ROS operations."""

from contextlib import contextmanager
from threading import Lock
from time import perf_counter


class CallbackTimings:
    def __init__(self):
        self._lock = Lock()
        self._values = {}

    @contextmanager
    def measure(self, name):
        started = perf_counter()
        try:
            yield
        finally:
            elapsed = perf_counter() - started
            with self._lock:
                old = self._values.get(name, {})
                self._values[name] = {
                    "count": old.get("count", 0) + 1,
                    "last_sec": elapsed,
                    "max_sec": max(elapsed, old.get("max_sec", 0.)),
                }

    def snapshot(self):
        with self._lock:
            return {name: values.copy() for name, values in self._values.items()}
