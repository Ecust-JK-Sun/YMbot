"""Time-aware first-order smoothing for six axes, independent of ROS/hardware."""

import math


class WrenchLowPass:
    def __init__(self, cutoff_hz=1.0, reset_gap_sec=0.5):
        if not math.isfinite(cutoff_hz) or cutoff_hz <= 0:
            raise ValueError('lowpass_cutoff_hz must be finite and positive')
        if not math.isfinite(reset_gap_sec) or reset_gap_sec <= 0:
            raise ValueError('lowpass_reset_gap_sec must be finite and positive')
        self.cutoff_hz = cutoff_hz
        self.reset_gap_sec = reset_gap_sec
        self.values = None
        self.stamp_sec = None
        self.alpha = 1.0
        self.gap_resets = 0

    def update(self, values, stamp_sec):
        values = tuple(values)
        if len(values) != 6 or not all(math.isfinite(v) for v in values):
            raise ValueError('six finite force/torque values are required')
        if not math.isfinite(stamp_sec):
            raise ValueError('filter monotonic timestamp must be finite')
        dt = None if self.stamp_sec is None else stamp_sec-self.stamp_sec
        if dt is not None and dt <= 0:
            raise ValueError('filter monotonic timestamp must strictly increase')
        if dt is None or dt > self.reset_gap_sec:
            # Start from a real measurement; never initialize or fill gaps with zeros.
            filtered, alpha = values, 1.0
            if dt is not None:
                self.gap_resets += 1
        else:
            alpha = -math.expm1(-math.tau*self.cutoff_hz*dt)
            filtered = tuple((1.0-alpha)*old+alpha*new
                             for old, new in zip(self.values, values))
        self.values, self.stamp_sec, self.alpha = filtered, stamp_sec, alpha
        return filtered
