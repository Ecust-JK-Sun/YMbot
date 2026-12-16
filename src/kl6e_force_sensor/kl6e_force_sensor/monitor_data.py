"""Bounded, thread-safe wrench history and asynchronous CSV recording."""

from collections import deque
import csv
from dataclasses import dataclass
from datetime import datetime
import math
from pathlib import Path
from queue import Empty, Full, Queue
import threading
import time

import numpy as np


SOURCES = ('raw', 'aligned', 'compensated', 'zeroed', 'filtered', 'base')
AXES = {'raw': 'sensor measurement axes', 'aligned': 'TF sensor axes',
        'compensated': 'TF sensor axes', 'zeroed': 'TF sensor axes (fixed startup mean subtracted)',
        'filtered': 'sensor measurement axes (low-pass filtered)',
        'base': 'base axes; moment at sensor origin'}


@dataclass(frozen=True)
class Sample:
    stamp_ns: int
    received_ros_ns: int
    received_mono: float
    frame_id: str
    values: tuple


class CsvRecorder:
    """Disk I/O runs on a worker; a full queue is reported, never blocks ROS."""

    FIELDS = ('source', 'topic', 'axes', 'frame_id', 'stamp_ns', 'received_ros_ns',
              'received_monotonic_sec', 'Fx_N', 'Fy_N', 'Fz_N', 'Mx_Nm', 'My_Nm', 'Mz_Nm')

    def __init__(self, queue_size=8192):
        self.lock = threading.Lock()
        self.queue_size = queue_size
        self.thread = None
        self.starting = False
        self.accepting = False
        self.path = ''
        self.error = ''
        self.written = self.dropped = 0

    def start(self, directory):
        with self.lock:
            if self.starting or (self.thread is not None and self.thread.is_alive()):
                raise ValueError('上一次记录尚未结束')
            self.starting = True
        # Slow directory access must not hold the lock used by ROS submit().
        try:
            root = Path(directory).expanduser().resolve()
            root.mkdir(parents=True, exist_ok=True)
            path = root / ('wrench_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.csv')
            stream = path.open('x', newline='', encoding='utf-8')
            try:
                writer = csv.writer(stream)
                writer.writerow(self.FIELDS)
                stream.flush()
            except Exception:
                stream.close()
                raise
        except Exception:
            with self.lock:
                self.starting = False
            raise
        with self.lock:
            self.path, self.error = str(path), ''
            self.written = self.dropped = 0
            self.queue = Queue(maxsize=self.queue_size)
            self.stop_event = threading.Event()
            self.accepting = True
            self.starting = False
            self.thread = threading.Thread(target=self._write, args=(stream, writer), daemon=True)
            self.thread.start()
            return self.path

    def submit(self, source, topic, sample):
        with self.lock:
            if not self.accepting:
                return
            try:
                self.queue.put_nowait((source, topic, sample))
            except Full:
                self.dropped += 1

    def _write(self, stream, writer):
        last_flush = time.monotonic()
        try:
            while not self.stop_event.is_set() or not self.queue.empty():
                try:
                    source, topic, sample = self.queue.get(timeout=.1)
                except Empty:
                    stream.flush()
                    continue
                writer.writerow((source, topic, AXES[source], sample.frame_id, sample.stamp_ns,
                                 sample.received_ros_ns, sample.received_mono, *sample.values))
                with self.lock:
                    self.written += 1
                if time.monotonic()-last_flush >= 1.:
                    stream.flush()
                    last_flush = time.monotonic()
            stream.flush()
        except (OSError, ValueError, csv.Error) as exc:
            with self.lock:
                self.error = str(exc)
        finally:
            try:
                stream.close()
            except OSError as exc:
                with self.lock:
                    self.error = str(exc)
            with self.lock:
                self.accepting = False

    def stop(self):
        with self.lock:
            self.accepting = False
            if self.thread is not None:
                self.stop_event.set()

    def status(self):
        with self.lock:
            return dict(active=self.accepting, busy=self.thread is not None and self.thread.is_alive(),
                        path=self.path, written=self.written, dropped=self.dropped, error=self.error)

    def close(self, timeout=5.):
        self.stop()
        if self.thread is not None:
            self.thread.join(timeout=timeout)
        return not self.status()['busy']


class WrenchHistory:
    def __init__(self, topics, capacity=20000, horizon=62.):
        self.topics = dict(topics)
        self.history = {key: deque(maxlen=capacity) for key in SOURCES}
        self.invalid = {key: 0 for key in SOURCES}
        self.latest = {key: None for key in SOURCES}
        self.latest_valid = {key: False for key in SOURCES}
        self.last_seen = {key: None for key in SOURCES}
        self.last_clock = None
        self.horizon = horizon
        self.lock = threading.Lock()
        self.recorder = CsvRecorder()

    def ingest(self, source, sample):
        valid = (sample.stamp_ns > 0 and bool(sample.frame_id.strip()) and len(sample.values) == 6
                 and all(math.isfinite(v) for v in sample.values))
        with self.lock:
            if self.last_clock is not None and sample.received_ros_ns < self.last_clock:
                # ROS time jumped backwards: do not match messages from two epochs.
                self._clear()
            self.last_clock = sample.received_ros_ns
            self.last_seen[source] = sample.received_mono
            self.latest_valid[source] = valid
            if not valid:
                self.invalid[source] += 1
                return False
            previous = self.latest[source]
            if previous is not None and sample.frame_id != previous.frame_id:
                self.history[source].clear()
            self.latest[source] = sample
            queue = self.history[source]
            queue.append(sample)
            while queue and queue[0].received_mono < sample.received_mono-self.horizon:
                queue.popleft()
            self.recorder.submit(source, self.topics[source], sample)
        return True

    def _clear(self):
        for key in SOURCES:
            self.history[key].clear()
            self.latest[key] = None
            self.latest_valid[key] = False
            self.last_seen[key] = None

    def clear(self):
        with self.lock:
            # Invalid counters and the CSV recording remain intact.
            self._clear()

    def clear_source(self, source):
        """Start a new display epoch without touching other streams or CSV files."""
        with self.lock:
            self.history[source].clear()
            self.latest[source] = None
            self.latest_valid[source] = False
            self.last_seen[source] = None

    def snapshot(self, now, seconds):
        with self.lock:
            rows = {k: [s for s in q if s.received_mono >= now-seconds]
                    for k, q in self.history.items()}
            return rows, dict(self.latest), dict(self.latest_valid), dict(self.invalid)


def paired(aligned, compensated):
    """Only compare identical timestamps and frames; never nearest/latest match."""
    lookup = {(s.stamp_ns, s.frame_id): s for s in aligned}
    other = {(s.stamp_ns, s.frame_id): s for s in compensated}
    keys = sorted(lookup.keys() & other.keys())
    return [lookup[k] for k in keys], [other[k] for k in keys]


def statistics(samples):
    if not samples:
        return None
    values = np.asarray([s.values for s in samples])
    return dict(count=len(values), mean=values.mean(axis=0),
                std=values.std(axis=0, ddof=1) if len(values) > 1 else np.full(6, np.nan),
                force_rms=float(np.sqrt(np.mean(np.sum(values[:, :3]**2, axis=1)))),
                torque_rms=float(np.sqrt(np.mean(np.sum(values[:, 3:]**2, axis=1)))))


def receive_rate(samples, now, seconds=5.):
    times = [s.received_mono for s in samples if s.received_mono >= now-seconds]
    return (len(times)-1)/(times[-1]-times[0]) if len(times) >= 2 and times[-1] > times[0] else None
