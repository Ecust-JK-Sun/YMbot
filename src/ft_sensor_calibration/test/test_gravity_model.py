import json

import numpy as np
import pytest

from ft_sensor_calibration.gravity_model import GravityModel, load_model
from ft_sensor_calibration.samples import rotation


def report_data():
    fit = dict(
        mass_kg=1.2, force_bias_N=[.2, -.1, .3],
        center_of_mass_sensor_m=[.01, .02, -.08],
        first_moment_kg_m=[.012, .024, -.096], torque_bias_Nm=[.01, -.02, .005],
        gravity_axis_rotation=np.diag([-1., 1., -1.]).tolist(), confirmed=False,
    )
    return dict(
        schema_version=1, gravity_base_m_s2=[0., 0., -9.80665],
        source_parameters=dict(base_frame='test_base', sensor_frame='test_sensor',
                               wrench_topic='/ft_comp_test/raw', axis_sign_convention='UNVERIFIED'),
        current_gravity_axis_rotation=np.eye(3).tolist(),
        current_fit=dict(fit, mass_kg=-.2), axis_diagnostic_best_candidate=fit,
    )


def save_report(tmp_path, data=None):
    path = tmp_path/'fit_report.json'
    path.write_text(json.dumps(report_data() if data is None else data))
    return path


def test_removes_gravity_bias_and_moment_at_unseen_orientations(tmp_path):
    model = load_model(save_report(tmp_path), 'axis_candidate')
    rng = np.random.default_rng(111)
    for _ in range(20):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        R = rotation(q)
        g = model.axis_rotation @ R.T @ [0., 0., -9.80665]
        f = 1.2*g + [.2, -.1, .3]
        t = np.cross([.01, .02, -.08], 1.2*g) + [.01, -.02, .005]
        compensated, prediction, aligned = model.compensate(f, t, R)
        np.testing.assert_allclose(compensated, np.zeros((2, 3)), atol=1e-12)
        np.testing.assert_allclose(np.array(compensated)+prediction, aligned, atol=1e-12)


def test_preserves_external_wrench_and_expresses_it_in_tf_axes(tmp_path):
    model = load_model(save_report(tmp_path), 'axis_candidate')
    fg, tg = model.predict_measurement_axes(np.eye(3))
    compensated, _, _ = model.compensate(fg+[1, 2, 3], tg+[.1, .2, .3], np.eye(3))
    np.testing.assert_allclose(compensated[0], [-1, 2, -3], atol=1e-12)
    np.testing.assert_allclose(compensated[1], [-.1, .2, -.3], atol=1e-12)


def test_rejects_negative_mass_without_silently_switching_candidate(tmp_path):
    with pytest.raises(ValueError, match='nonpositive mass'):
        load_model(save_report(tmp_path), 'current_fit')


@pytest.mark.parametrize('failure', ['rotation', 'bias', 'center', 'moment', 'gravity'])
def test_invalid_parameters_rejected(tmp_path, failure):
    report = report_data()
    fit = report['axis_diagnostic_best_candidate']
    if failure == 'rotation':
        fit['gravity_axis_rotation'] = np.diag([-1., 1., 1.]).tolist()
    elif failure == 'bias':
        fit['force_bias_N'][0] = float('nan')
    elif failure == 'center':
        fit['center_of_mass_sensor_m'] = [1., 2.]
    elif failure == 'moment':
        fit['first_moment_kg_m'] = [1., 2., 3.]
    elif failure == 'gravity':
        report['gravity_base_m_s2'] = [0., 0., 0.]
    with pytest.raises(ValueError):
        load_model(save_report(tmp_path, report), 'axis_candidate')
