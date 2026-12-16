"""Deterministic one-axis, zero-stiffness admittance; no ROS or robot I/O."""

from dataclasses import dataclass
import math

import numpy as np


LEFT_JOINTS = tuple(f"Left_Arm_Joint{i}" for i in range(1, 8))
RIGHT_JOINTS = tuple(f"Right_Arm_Joint{i}" for i in range(1, 8))
JOINTS = LEFT_JOINTS + RIGHT_JOINTS + tuple(
    f"Body_Joint{i}" for i in range(1, 5)
) + ("Neck_Joint1", "Neck_Joint2")


def vector(values, size, name):
    result = np.asarray(values, dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f"{name}: require {size} finite values")
    return result.copy()


def rotation_xyzw(values):
    x, y, z, w = vector(values, 4, "quaternion")
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        raise ValueError("zero quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def angle_between(first, second):
    cosine = (np.trace(first @ second.T) - 1.) / 2.
    return math.acos(float(np.clip(cosine, -1., 1.)))


@dataclass(frozen=True)
class AdmittanceConfig:
    # M=10 and normalized velocity damping=5 in the UR5 reference imply D=50.
    mass_kg: float = 10.
    damping_ns_m: float = 50.
    force_deadband_n: float = .3
    max_speed_m_s: float = .001
    max_acceleration_m_s2: float = .001
    max_displacement_m: float = .01
    max_command_lead_m: float = .001
    max_dt_sec: float = .1
    max_lateral_error_m: float = .002
    max_orientation_error_rad: float = .02
    # Zero triplets mean unconfigured, permitted for preview ONLY.
    force_limits_n: tuple = (0., 0., 0.)
    torque_limits_nm: tuple = (0., 0., 0.)

    def __post_init__(self):
        for name in (
            "mass_kg", "damping_ns_m", "max_speed_m_s",
            "max_acceleration_m_s2", "max_displacement_m",
            "max_command_lead_m", "max_dt_sec", "max_lateral_error_m",
            "max_orientation_error_rad",
        ):
            if not math.isfinite(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if not math.isfinite(self.force_deadband_n) or self.force_deadband_n < 0:
            raise ValueError("force_deadband_n must be finite and nonnegative")
        if self.max_command_lead_m > self.max_displacement_m:
            raise ValueError("command lead must not exceed displacement limit")
        for name in ("force_limits_n", "torque_limits_nm"):
            limits = vector(getattr(self, name), 3, name)
            if not (np.all(limits == 0) or np.all(limits > 0)):
                raise ValueError(f"{name}: use three positive limits or three zeros")
            object.__setattr__(self, name, tuple(float(x) for x in limits))

    @property
    def limits_configured(self):
        return all(x > 0 for x in self.force_limits_n + self.torque_limits_nm)


class AxisAdmittance:
    """Positive external force produces positive motion along a frozen axis.

    Force and torque inputs use the TF sensor axes, at the SENSOR origin. The
    sensor-to-base rotation must correspond to the force acquisition timestamp.
    At release, bounded deceleration reaches exact zero; there is no home spring.
    """

    def __init__(self, config):
        self.config = config
        self.state = "idle"
        self.reason = "not started"
        self.speed = self.displacement = self.projected_force = 0.
        self.position0 = self.rotation0 = self.direction = None

    def guard_wrench(self, wrench):
        wrench = vector(wrench, 6, "wrench")
        for values, limits, label in (
            (wrench[:3], self.config.force_limits_n, "force"),
            (wrench[3:], self.config.torque_limits_nm, "torque"),
        ):
            if any(x > 0 for x in limits) and np.any(np.abs(values) >= limits):
                raise ValueError(f"{label} limit at sensor origin")
        return wrench

    def start(self, position, tcp_rotation, sensor_rotation, wrench):
        if self.state == "fault":
            raise ValueError("reset the latched fault before starting")
        wrench = self.guard_wrench(wrench)
        # All three force axes must be quiet before establishing a new reference.
        if np.linalg.norm(wrench[:3]) > self.config.force_deadband_n:
            raise ValueError("release external force before start")
        self.position0 = vector(position, 3, "TCP position")
        self.rotation0 = self._rotation(tcp_rotation).copy()
        self.direction = self._rotation(sensor_rotation)[:, 0].copy()
        self.speed = self.displacement = self.projected_force = 0.
        self.state, self.reason = "holding", "started at current TCP"

    @staticmethod
    def _rotation(value):
        result = np.asarray(value, dtype=float)
        if (result.shape != (3, 3) or not np.isfinite(result).all()
                or not np.allclose(result.T @ result, np.eye(3), atol=1e-6)
                or not np.isclose(np.linalg.det(result), 1., atol=1e-6)):
            raise ValueError("invalid rotation matrix")
        return result

    def fault(self, reason):
        self.speed = 0.
        self.state, self.reason = "fault", str(reason)

    def stop(self):
        self.speed = 0.
        if self.state != "fault":
            self.state, self.reason = "idle", "operator stop"

    def reset(self):
        self.__init__(self.config)

    def step(self, wrench, sensor_rotation, position, tcp_rotation, dt):
        if self.state not in ("holding", "following"):
            raise ValueError(f"controller is {self.state}")
        try:
            return self._step(wrench, sensor_rotation, position, tcp_rotation, dt)
        except (ValueError, TypeError, FloatingPointError) as exc:
            self.fault(exc)
            raise ValueError(self.reason) from exc

    def _step(self, wrench, sensor_rotation, position, tcp_rotation, dt):
        c = self.config
        if not math.isfinite(dt) or not 0 < dt <= c.max_dt_sec:
            raise ValueError(
                f"control time jump or missed control deadline: dt={dt:.6f} s, "
                f"allowed=(0, {c.max_dt_sec:.6f}] s")
        wrench = self.guard_wrench(wrench)
        position = vector(position, 3, "TCP position")
        delta = position - self.position0
        measured = float(self.direction @ delta)
        lateral = float(np.linalg.norm(delta - self.direction * measured))
        angle = angle_between(self._rotation(tcp_rotation), self.rotation0)
        if abs(measured) >= c.max_displacement_m:
            raise ValueError("measured travel limit")
        if lateral > c.max_lateral_error_m or angle > c.max_orientation_error_rad:
            raise ValueError("TCP lateral or orientation tracking error")
        if abs(self.displacement - measured) > c.max_command_lead_m + 1e-9:
            raise ValueError("command/feedback separation exceeded")
        force_base = self._rotation(sensor_rotation) @ wrench[:3]
        self.projected_force = float(self.direction @ force_base)
        effective = math.copysign(
            max(abs(self.projected_force) - c.force_deadband_n, 0.),
            self.projected_force,
        )
        old_speed = self.speed
        max_change = c.max_acceleration_m_s2 * dt
        if effective == 0.:
            candidate = math.copysign(max(abs(old_speed) - max_change, 0.), old_speed)
        else:
            # Exact zero-order-hold discretization, including strongly damped cases.
            decay = math.exp(-c.damping_ns_m * dt / c.mass_kg)
            candidate = decay * old_speed + (1 - decay) * effective / c.damping_ns_m
        candidate = float(np.clip(candidate, old_speed - max_change, old_speed + max_change))
        self.speed = float(np.clip(candidate, -c.max_speed_m_s, c.max_speed_m_s))
        released = effective == 0. and self.speed == 0.
        was_moving = self.state == "following"
        if released:
            # Discard pending positional lead: the ROS adapter cancels the old goal.
            self.displacement = measured
            self.state = "holding"
        else:
            proposed = self.displacement + self.speed * dt
            if abs(proposed) >= c.max_displacement_m:
                raise ValueError("commanded travel limit")
            if abs(proposed - measured) > c.max_command_lead_m:
                raise ValueError("command lead limit; feedback is not following")
            self.displacement = proposed
            self.state = "following"
        self.reason = "force released" if released else "external force follow"
        return {
            "position": self.position0 + self.direction * self.displacement,
            "rotation": self.rotation0.copy(),
            "speed_m_s": self.speed,
            "s_cmd_m": self.displacement,
            "s_measured_m": measured,
            "projected_force_n": self.projected_force,
            "lateral_error_m": lateral,
            "orientation_error_rad": angle,
            "release_stop": released and was_moving,
        }
