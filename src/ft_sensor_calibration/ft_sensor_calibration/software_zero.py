"""Learn one startup wrench offset, then subtract it without adapting to loads."""

from collections import deque
import math

import numpy as np


class StartupZero:
    def __init__(self, warmup_sec=3., window_sec=4., min_samples=20,
                 max_gap_sec=.5, force_std_max=.5, torque_std_max=.05):
        if not math.isfinite(warmup_sec) or warmup_sec < 0:
            raise ValueError('warmup_sec must be finite and nonnegative')
        for name, value in dict(window_sec=window_sec, max_gap_sec=max_gap_sec,
                                force_std_max=force_std_max,
                                torque_std_max=torque_std_max).items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name+' must be finite and positive')
        if max_gap_sec >= window_sec or min_samples < 2 or int(min_samples) != min_samples:
            raise ValueError('require max_gap_sec < window_sec and integer min_samples >= 2')
        self.warmup_ns = round(warmup_sec*1e9)
        self.window_ns = round(window_sec*1e9)
        self.max_gap_ns = round(max_gap_sec*1e9)
        self.min_samples = min_samples
        self.std_limits = np.array([force_std_max]*3+[torque_std_max]*3)
        self.offset = None
        self.std = None
        self.window_stamps = None
        self.sample_count = 0
        self.frame = ''
        self.last_stamp = None
        self.started = None
        self.rows = deque(maxlen=10000)
        self.phase = 'waiting'

    def reject(self):
        """Invalid/gapped data cannot contribute to a startup average."""
        if self.offset is None:
            self.rows.clear()
            self.last_stamp = self.started = None
            self.frame = ''
            self.phase = 'waiting'

    def add(self, stamp, frame, values):
        values = np.asarray(values, dtype=float)
        if (stamp <= 0 or not frame.strip() or values.shape != (6,)
                or not np.isfinite(values).all()):
            self.reject()
            raise ValueError('invalid stamp, frame, or six-axis wrench')
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.reject()
            raise ValueError('input stamps must increase; restart after a clock reset')
        if self.frame and frame != self.frame:
            self.reject()
            raise ValueError('input frame changed; restart to learn a new offset')
        if (self.offset is None and self.last_stamp is not None
                and stamp-self.last_stamp > self.max_gap_ns):
            self.reject()
        self.frame = frame
        self.last_stamp = stamp
        if self.offset is not None:
            return values-self.offset
        if self.started is None:
            self.started = stamp
        if stamp-self.started < self.warmup_ns:
            self.phase = 'warmup'
            return None
        self.phase = 'averaging'
        self.rows.append((stamp, values.copy()))
        cutoff = stamp-self.window_ns
        # Retain one sample at/before the boundary to require a full time window.
        while len(self.rows) > 1 and self.rows[1][0] <= cutoff:
            self.rows.popleft()
        if len(self.rows) < self.min_samples or self.rows[0][0] > cutoff:
            return None
        window = np.array([row[1] for row in self.rows])
        std = window.std(axis=0, ddof=1)
        if np.any(std > self.std_limits):
            self.phase = 'unstable'
            return None
        self.offset = window.mean(axis=0)
        self.std = std
        self.sample_count = len(window)
        self.window_stamps = (self.rows[0][0], self.rows[-1][0])
        self.rows.clear()
        self.phase = 'ready'
        return values-self.offset
