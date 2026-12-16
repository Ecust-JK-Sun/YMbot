"""Load an offline fit and remove its wrench prediction in consistent TF axes."""

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np
import yaml


def vector(value, name):
    result = np.asarray(value, dtype=float)
    if result.shape != (3,) or not np.isfinite(result).all():
        raise ValueError(f'{name} must be a finite 3-vector')
    return result


def proper_rotation(value):
    result = np.asarray(value, dtype=float)
    if (result.shape != (3, 3) or not np.isfinite(result).all()
            or not np.allclose(result.T @ result, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(result), 1., atol=1e-6)):
        raise ValueError('axis rotation must be a proper rotation matrix')
    return result


@dataclass
class GravityModel:
    mass: float
    force_bias: np.ndarray
    center: np.ndarray
    torque_bias: np.ndarray
    gravity_base: np.ndarray
    axis_rotation: np.ndarray  # C: recorded TF sensor axes -> measurement axes
    base_frame: str
    sensor_frame: str
    raw_topic: str
    report_path: str
    variant: str
    axes_confirmed: bool

    def predict_measurement_axes(self, R_base_sensor):
        R = proper_rotation(R_base_sensor)
        force_g = self.mass * (self.axis_rotation @ R.T @ self.gravity_base)
        return force_g+self.force_bias, np.cross(self.center, force_g)+self.torque_bias

    def compensate(self, force_raw, torque_raw, R_base_sensor):
        force = vector(force_raw, 'raw force')
        torque = vector(torque_raw, 'raw torque')
        predicted_f, predicted_t = self.predict_measurement_axes(R_base_sensor)
        # Publish in the axes represented by the existing TF sensor_frame. All
        # wrenches use the sensor origin; no translation/TCP shift is performed.
        back = self.axis_rotation.T
        compensated = back @ (force-predicted_f), back @ (torque-predicted_t)
        aligned_raw = back @ force, back @ torque
        prediction = back @ predicted_f, back @ predicted_t
        return compensated, prediction, aligned_raw


def load_model(path, variant='auto'):
    path = Path(path).expanduser().resolve()
    content = path.read_text(encoding='utf-8')
    try:
        report = yaml.safe_load(content) if path.suffix.lower() in ('.yaml', '.yml') else json.loads(content)
    except yaml.YAMLError as exc:
        raise ValueError(f'invalid calibration YAML: {exc}') from exc
    if not isinstance(report, dict) or report.get('schema_version') not in (1, 2):
        raise ValueError('unsupported gravity fit report schema')
    version = report['schema_version']
    if variant == 'auto':
        variant = 'document_fit' if version == 2 else 'current_fit'
    params = report['source_parameters']
    if variant == 'document_fit':
        if version != 2 or report.get('calibration_method') != 'document':
            raise ValueError('document_fit requires a schema 2 document-method calibration')
        if report.get('reference_frame') != params.get('sensor_frame'):
            raise ValueError('recorded orientation reference must equal TF sensor_frame; do not relabel wrist poses')
        fit = report['document_fit']
        Q = proper_rotation(fit['rotation_sensor_to_reference'])
        C = Q.T
        if 'gravity_axis_rotation' in fit and not np.allclose(
                proper_rotation(fit['gravity_axis_rotation']), C, atol=1e-8):
            raise ValueError('installation Q and gravity-axis correction C must be transposes')
        center_value = fit['com_sensor_m']
        force_bias, torque_bias = fit['bias_force_N'], fit['bias_torque_Nm']
        confirmed = bool(fit.get('axes_confirmed', False))
    elif version != 1:
        raise ValueError('schema 2 requires fit_variant=auto or document_fit; legacy variants are not interchangeable')
    elif variant == 'current_fit':
        fit = report['current_fit']
        C = report['current_gravity_axis_rotation']
        confirmed = report['source_parameters'].get('axis_sign_convention', 'UNVERIFIED') != 'UNVERIFIED'
    elif variant == 'axis_candidate':
        fit = report['axis_diagnostic_best_candidate']
        if fit is None:
            raise ValueError('report has no axis candidate')
        C = fit['gravity_axis_rotation']
        confirmed = bool(fit.get('confirmed', False))
    else:
        raise ValueError('fit_variant must be auto, document_fit, current_fit or axis_candidate')
    if version == 1:
        center_value = fit['center_of_mass_sensor_m']
        force_bias, torque_bias = fit['force_bias_N'], fit['torque_bias_Nm']
    mass = float(fit['mass_kg'])
    if not np.isfinite(mass) or mass <= 0:
        raise ValueError('selected fit has nonpositive mass; explicitly select a valid fit variant')
    center = vector(center_value, 'COM in measurement axes')
    if 'first_moment_kg_m' in fit and not np.allclose(
            vector(fit['first_moment_kg_m'], 'first moment'), mass*center, atol=1e-8):
        raise ValueError('report mass, COM and first moment are inconsistent')
    base, sensor = params['base_frame'], params['sensor_frame']
    if not isinstance(base, str) or not isinstance(sensor, str) or not base or not sensor or base == sensor:
        raise ValueError('report must specify distinct base_frame and sensor_frame')
    gravity = vector(report['gravity_base_m_s2'], 'gravity_base_m_s2')
    if np.linalg.norm(gravity) == 0:
        raise ValueError('gravity must be nonzero')
    return GravityModel(
        mass=mass, force_bias=vector(force_bias, 'force bias'),
        center=center, torque_bias=vector(torque_bias, 'torque bias'),
        gravity_base=gravity, axis_rotation=proper_rotation(C),
        base_frame=base, sensor_frame=sensor, raw_topic=params['wrench_topic'],
        report_path=str(path), variant=variant, axes_confirmed=confirmed,
    )
