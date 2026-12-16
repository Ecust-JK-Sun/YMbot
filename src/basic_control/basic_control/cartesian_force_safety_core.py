"""Six-axis compliant target correction for compensated KL6E wrenches.

No ROS, IK or hardware I/O. Poses may be 4x4 transforms or [x,y,z,rx,ry,rz]
arrays (rotation vectors in radians); extra target fields are preserved.
"""

from dataclasses import dataclass
import math

import numpy as np

from .x_admittance_core import AxisAdmittance, angle_between, vector


def rotvec_to_matrix(values):
    value = vector(values, 3, "rotation vector")
    angle = float(np.linalg.norm(value))
    skew = np.array([[0., -value[2], value[1]],
                     [value[2], 0., -value[0]], [-value[1], value[0], 0.]])
    if angle < 1e-8:
        return np.eye(3) + skew + .5 * skew @ skew
    return (np.eye(3) + math.sin(angle) / angle * skew
            + (1. - math.cos(angle)) / angle ** 2 * skew @ skew)


def matrix_to_quaternion(rotation):
    """Return a unit xyzw quaternion, including rotations close to pi."""
    r = AxisAdmittance._rotation(rotation)
    # Choose the largest quaternion component to avoid dividing by small values.
    candidates = np.array([1 + r[0, 0] - r[1, 1] - r[2, 2],
                           1 - r[0, 0] + r[1, 1] - r[2, 2],
                           1 - r[0, 0] - r[1, 1] + r[2, 2], 1 + np.trace(r)])
    index = int(np.argmax(candidates))
    q = np.zeros(4)
    q[index] = .5 * math.sqrt(max(float(candidates[index]), 0.))
    denominator = 4 * q[index]
    if index == 3:
        q[:3] = [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]
        q[:3] /= denominator
    else:
        j, k = (index + 1) % 3, (index + 2) % 3
        q[j] = (r[j, index] + r[index, j]) / denominator
        q[k] = (r[k, index] + r[index, k]) / denominator
        q[3] = (r[k, j] - r[j, k]) / denominator
    q /= np.linalg.norm(q)
    return -q if q[3] < 0 else q


def matrix_to_rotvec(rotation):
    q = matrix_to_quaternion(rotation)
    norm = float(np.linalg.norm(q[:3]))
    if norm < 1e-10:
        return 2. * q[:3]
    return q[:3] * (2. * math.atan2(norm, float(q[3])) / norm)


def pose_matrix(value):
    value = np.asarray(value, dtype=float)
    if not np.isfinite(value).all():
        raise ValueError("pose must be finite")
    if value.shape == (4, 4):
        if not np.allclose(value[3], [0., 0., 0., 1.], atol=1e-9):
            raise ValueError("invalid homogeneous pose")
        AxisAdmittance._rotation(value[:3, :3])
        return value.copy()
    if value.ndim != 1 or value.size < 6:
        raise ValueError("pose requires a 4x4 transform or at least six values")
    result = np.eye(4)
    result[:3, 3] = value[:3]
    result[:3, :3] = rotvec_to_matrix(value[3:6])
    return result


def validate_workspace(pose, reference, config):
    if np.linalg.norm(pose[:3, 3] - reference[:3, 3]) >= config.max_displacement_m:
        raise ValueError("Cartesian travel limit from startup TCP")
    if angle_between(pose[:3, :3], reference[:3, :3]) >= config.max_orientation_displacement_rad:
        raise ValueError("Cartesian orientation travel limit from startup TCP")


@dataclass(frozen=True)
class CartesianSafetyConfig:
    # Example gains, not measured robot limits. Damping/stiffness are the
    # normalized coefficients in a = sign*inv_mass*excess - D*v - K*offset.
    force_threshold_n: tuple = (2., 2., 2.)
    torque_threshold_nm: tuple = (.2, .2, .2)
    force_limits_n: tuple = (0., 0., 0.)
    torque_limits_nm: tuple = (0., 0., 0.)
    force_deadband_n: float = .3
    torque_deadband_nm: float = .03
    force_inv_mass: float = .1
    torque_inv_inertia: float = 1.
    force_damping: float = 5.
    torque_damping: float = 5.
    force_stiffness: float = 10.
    torque_stiffness: float = 10.
    force_response_sign: float = -1.
    torque_response_sign: float = -1.
    max_speed_m_s: float = .001
    max_angular_speed_rad_s: float = .01
    max_correction_m: float = .01
    max_correction_rad: float = .05
    max_displacement_m: float = .02
    max_orientation_displacement_rad: float = .15
    max_command_lead_m: float = .002
    max_command_angle_rad: float = .03
    max_dt_sec: float = .1
    enforce_timing_limits: bool = True

    def __post_init__(self):
        arrays = ("force_threshold_n", "torque_threshold_nm",
                  "force_limits_n", "torque_limits_nm")
        for name in arrays:
            values = vector(getattr(self, name), 3, name)
            if name.endswith("limits_n") or name.endswith("limits_nm"):
                valid = np.all(values == 0) or np.all(values > 0)
            else:
                valid = np.all(values > 0)
            if not valid:
                raise ValueError(f"{name}: use three positive values (or all-zero hard limits)")
            object.__setattr__(self, name, tuple(float(x) for x in values))
        for name in self.__dataclass_fields__:
            if name in arrays:
                continue
            value = getattr(self, name)
            if name == "enforce_timing_limits":
                if not isinstance(value, bool):
                    raise ValueError("enforce_timing_limits must be a boolean")
                continue
            if not math.isfinite(value):
                raise ValueError(f"{name} must be finite")
            if name.endswith("response_sign"):
                if value not in (-1., 1.):
                    raise ValueError(f"{name} must be -1 or +1")
            elif name.endswith(("deadband_n", "deadband_nm", "stiffness")):
                if value < 0:
                    raise ValueError(f"{name} must be nonnegative")
            elif value <= 0:
                raise ValueError(f"{name} must be positive")
        for limits, threshold, deadband in (
            (self.force_limits_n, self.force_threshold_n, self.force_deadband_n),
            (self.torque_limits_nm, self.torque_threshold_nm, self.torque_deadband_nm),
        ):
            if any(limits) and np.any(np.asarray(limits) <= np.asarray(threshold) + deadband):
                raise ValueError("hard limits must exceed soft threshold plus deadband")
        if self.max_command_lead_m > self.max_displacement_m:
            raise ValueError("command lead must not exceed travel limit")

    @property
    def limits_configured(self):
        return all(x > 0 for x in self.force_limits_n + self.torque_limits_nm)


class CartesianForceSafetyController:
    """Adaptation of the reference controller to TF-aligned KL6E data.

    Input wrench is already compensated/zeroed in sensor_frame at the sensor
    origin. T_base_sensor and the TCP pose at acquisition time determine both
    rotation and lever arm; no manufacturer axis preset or extra tool offset.
    Soft correction uses BASE axes at the TCP. The same configured hard ceilings
    protect sensor-axis input and base-axis TCP wrench. A hard stop is latched.
    """

    def __init__(self, config=None, dt=.02):
        self.config = config or CartesianSafetyConfig()
        if (not math.isfinite(dt) or dt <= 0
                or (self.config.enforce_timing_limits and dt > self.config.max_dt_sec)):
            raise ValueError("invalid default control dt")
        self.dt = float(dt)
        c = self.config
        self.threshold = np.array(c.force_threshold_n + c.torque_threshold_nm)
        self.hard_stop = np.array(c.force_limits_n + c.torque_limits_nm)
        self.deadband = np.array([c.force_deadband_n] * 3 + [c.torque_deadband_nm] * 3)
        self.inv_mass = np.array([c.force_inv_mass] * 3 + [c.torque_inv_inertia] * 3)
        self.damping = np.array([c.force_damping] * 3 + [c.torque_damping] * 3)
        self.stiffness = np.array([c.force_stiffness] * 3 + [c.torque_stiffness] * 3)
        self.response_sign = np.array([c.force_response_sign] * 3 + [c.torque_response_sign] * 3)
        self.max_vel = np.array([c.max_speed_m_s] * 3 + [c.max_angular_speed_rad_s] * 3)
        self.max_correction = np.array([c.max_correction_m] * 3 + [c.max_correction_rad] * 3)
        self.reset()

    def reset(self):
        self.offset = np.zeros(6)
        self.velocity = np.zeros(6)
        self.state, self.reason = "idle", "not started"

    def fault(self, reason):
        self.offset.fill(0.)
        self.velocity.fill(0.)
        self.state, self.reason = "fault", str(reason)

    def stop(self):
        self.offset.fill(0.)
        self.velocity.fill(0.)
        if self.state != "fault":
            self.state, self.reason = "idle", "operator stop"

    def guard_wrench(self, wrench):
        wrench = vector(wrench, 6, "wrench")
        exceeded = np.flatnonzero((self.hard_stop > 0) & (np.abs(wrench) >= self.hard_stop))
        if exceeded.size:
            axis = int(exceeded[0])
            name = ("Fx", "Fy", "Fz", "Tx", "Ty", "Tz")[axis]
            unit = "N" if axis < 3 else "N*m"
            raise ValueError(
                f"force/torque hard limit at sensor origin: {name}={wrench[axis]:.6g} {unit} "
                f"(absolute limit {self.hard_stop[axis]:g} {unit})")
        return wrench

    def start(self, position, tcp_rotation, sensor_rotation, wrench):
        if self.state == "fault":
            raise ValueError("reset the latched fault before starting")
        vector(position, 3, "TCP position")
        AxisAdmittance._rotation(tcp_rotation)
        AxisAdmittance._rotation(sensor_rotation)
        wrench = self.guard_wrench(wrench)
        force_norm = float(np.linalg.norm(wrench[:3]))
        torque_norm = float(np.linalg.norm(wrench[3:]))
        if (force_norm > self.config.force_deadband_n
                or torque_norm > self.config.torque_deadband_nm):
            raise ValueError(
                "release external force and torque before start: "
                f"|F|={force_norm:.6g} N (limit {self.config.force_deadband_n:g} N), "
                f"|T|={torque_norm:.6g} N*m (limit {self.config.torque_deadband_nm:g} N*m)")
        self.reset()
        self.state, self.reason = "holding", "started at current TCP"

    def _wrench_in_base(self, force_torque, current_tcp, sensor_transform):
        raw = vector(force_torque, 6, "wrench")
        tcp, sensor = pose_matrix(current_tcp), pose_matrix(sensor_transform)
        force = sensor[:3, :3] @ raw[:3]
        # tau_TCP = tau_sensor + (p_sensor - p_TCP) cross F, all in base axes.
        torque = sensor[:3, :3] @ raw[3:] + np.cross(sensor[:3, 3] - tcp[:3, 3], force)
        return vector(np.concatenate([force, torque]), 6, "TCP wrench in base")

    def update(self, force_torque, current_tcp, sensor_transform, dt=None, *, integrate=True):
        try:
            elapsed = self.dt if dt is None else float(dt)
            if (not math.isfinite(elapsed) or elapsed <= 0
                    or (self.config.enforce_timing_limits and elapsed > self.config.max_dt_sec)):
                raise ValueError("control time jump or missed control deadline")
            # Untimed operation advances one nominal cycle per NEW input batch;
            # a scheduling pause must not turn into a single large motion step.
            interval = elapsed if self.config.enforce_timing_limits else self.dt
            raw = vector(force_torque, 6, "wrench")
            wrench = self._wrench_in_base(raw, current_tcp, sensor_transform)
            if self.state == "fault":
                return self.offset.copy(), True, wrench
            if np.any((self.hard_stop > 0) & (
                    (np.abs(raw) >= self.hard_stop) | (np.abs(wrench) >= self.hard_stop))):
                self.fault("force/torque hard limit at sensor or TCP")
                return self.offset.copy(), True, wrench
            if not integrate:
                # A busy IK/action pipeline cannot consume a new target yet.
                # Continue evaluating loads without accumulating unsent motion.
                return self.offset.copy(), False, wrench
            active = np.abs(wrench) > (self.threshold + self.deadband)
            excess = np.where(active, np.sign(wrench) * (np.abs(wrench) - self.threshold), 0.)
            # Implicit Euler is stable for positive gains even with scheduling
            # jitter; it preserves the reference mass/damping/spring equation.
            acceleration = self.response_sign * self.inv_mass * excess
            velocity = ((self.velocity + interval * (acceleration - self.stiffness * self.offset))
                        / (1. + interval * self.damping + interval ** 2 * self.stiffness))
            self.velocity = np.clip(velocity, -self.max_vel, self.max_vel)
            proposed = self.offset + interval * self.velocity
            self.offset = np.clip(proposed, -self.max_correction, self.max_correction)
            # Discard outward velocity at saturation instead of accumulating it.
            saturated = (np.abs(self.offset) >= self.max_correction) & (self.velocity * self.offset > 0)
            self.velocity[saturated] = 0.
            if not np.isfinite(self.offset).all() or not np.isfinite(self.velocity).all():
                raise ValueError("nonfinite admittance state")
            if not active.any() and np.max(np.abs(self.offset)) < 1e-9 and np.max(np.abs(self.velocity)) < 1e-9:
                self.offset.fill(0.)
                self.velocity.fill(0.)
            self.state = "following" if np.any(self.offset) or np.any(self.velocity) else "holding"
            self.reason = "compliant correction" if self.state == "following" else "below soft threshold"
            return self.offset.copy(), False, wrench
        except (ValueError, TypeError, FloatingPointError) as exc:
            self.fault(exc)
            raise ValueError(self.reason) from exc

    def correct_target(self, current_tcp, target_tcp, force_torque, sensor_transform,
                       dt=None, *, wrench_tcp=None, integrate=True):
        try:
            current, target = pose_matrix(current_tcp), pose_matrix(target_tcp)
            correction, hard_stop, wrench = self.update(
                force_torque, current if wrench_tcp is None else wrench_tcp, sensor_transform, dt,
                integrate=integrate)
            if hard_stop:
                corrected = current.copy()  # No compliant offset may survive a hard stop.
            else:
                corrected = target.copy()
                corrected[:3, 3] += correction[:3]
                corrected[:3, :3] = rotvec_to_matrix(correction[3:]) @ target[:3, :3]
            if np.asarray(target_tcp).shape != (4, 4):
                result = np.asarray(target_tcp, dtype=float).copy()
                result[:3], result[3:6] = corrected[:3, 3], matrix_to_rotvec(corrected[:3, :3])
                corrected = result
            return corrected, hard_stop, correction, wrench
        except (ValueError, TypeError, FloatingPointError) as exc:
            self.fault(exc)
            raise ValueError(self.reason) from exc
