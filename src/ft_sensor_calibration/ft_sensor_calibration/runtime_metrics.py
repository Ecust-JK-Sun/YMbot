"""Bounded monotonic performance records; callers log outside control locks."""

from collections import deque
import json
import math
from threading import Lock
from time import monotonic


class RuntimeMetrics:
    def __init__(self, *, enabled=False, each_sample=True, period_sec=1., capacity=4096):
        self.enabled, self.each_sample = enabled, each_sample
        self.period = float(period_sec)
        self.capacity = capacity
        self._lock = Lock()
        self._started = self._last_summary = monotonic()
        self._stages = {}
        self._events = deque(maxlen=capacity)
        self._dropped = 0

    def _stage(self, name):
        if name not in self._stages:
            self._stages[name] = dict(count=0, timed_count=0, total_sec=0., max_sec=0.,
                                      last_sec=None, arrivals=deque(maxlen=self.capacity))
        return self._stages[name]

    def register(self, *stages):
        with self._lock:
            for name in stages:
                self._stage(name)

    def record(self, stage, duration_sec=None, *, now=None, **fields):
        now = monotonic() if now is None else now
        if duration_sec is not None and (not math.isfinite(duration_sec) or duration_sec < 0):
            raise ValueError("duration must be finite and nonnegative")
        with self._lock:
            data = self._stage(stage)
            previous = data['arrivals'][-1] if data['arrivals'] else None
            data['count'] += 1
            data['arrivals'].append(now)
            while data['arrivals'] and data['arrivals'][0] <= now-self.period:
                data['arrivals'].popleft()
            if duration_sec is not None:
                data['timed_count'] += 1
                data['total_sec'] += duration_sec
                data['last_sec'] = duration_sec
                data['max_sec'] = max(data['max_sec'], duration_sec)
            if self.enabled and self.each_sample:
                if len(self._events) == self.capacity:
                    self._dropped += 1
                event = dict(stage=stage, sequence=data['count'], **fields)
                if duration_sec is not None:
                    event['duration_ms'] = duration_sec*1000
                if previous is not None:
                    event['interval_ms'] = (now-previous)*1000
                self._events.append(event)

    def _snapshot(self, now):
        window = min(self.period, max(0., now-self._started))
        result = {}
        for name, data in self._stages.items():
            recent = sum(now-self.period < t <= now for t in data['arrivals'])
            result[name] = dict(count=data['count'], window_count=recent,
                                rate_hz=recent/window if window else 0.)
            if data['timed_count']:
                result[name].update(last_ms=data['last_sec']*1000,
                                    mean_ms=data['total_sec']/data['timed_count']*1000,
                                    max_ms=data['max_sec']*1000)
        return dict(window_sec=window, stages=result, dropped_log_events=self._dropped)

    def snapshot(self, now=None):
        with self._lock:
            return self._snapshot(monotonic() if now is None else now)

    def log_lines(self, now=None):
        if not self.enabled:
            return []
        now = monotonic() if now is None else now
        with self._lock:
            events = list(self._events)
            self._events.clear()
            summary = None
            if now-self._last_summary >= self.period:
                summary = self._snapshot(now)
                self._last_summary = now
        lines = ['[PERF] '+json.dumps(event, ensure_ascii=False, allow_nan=False) for event in events]
        if summary is not None:
            lines.append('[PERF_SUMMARY] '+json.dumps(summary, ensure_ascii=False, allow_nan=False))
        return lines
