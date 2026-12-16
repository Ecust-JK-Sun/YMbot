import hashlib
import json

import numpy as np
import pytest

from ft_sensor_calibration.fit_gravity_compensation import (
    analyze, axis_candidates, evaluate, load_dataset, rpy_rotation, validate_arrays,
)
from ft_sensor_calibration.samples import rotation


def synthetic():
    rng = np.random.default_rng(307)
    qs = rng.normal(size=(15, 4))
    qs /= np.linalg.norm(qs, axis=1)[:, None]
    R = np.array([rotation(q) for q in qs])
    g = np.einsum('nji,j->ni', R, [0., 0., -9.80665])
    mass, center = 1.2, np.array([0.01, 0.02, -0.08])
    bf, bt = np.array([0.2, -0.1, 0.3]), np.array([0.01, -0.02, 0.005])
    return R, g, mass*g+bf, np.cross(center, mass*g)+bt


def snapshot(path, n=15):
    path.mkdir(parents=True)
    R, _, F, T = synthetic()
    file = path/'gravity_samples_test.npz'
    np.savez_compressed(
        file, force_mean=F[:n], torque_mean=T[:n], rotation_base_sensor=R[:n],
        force_std=np.full((n, 3), .01), torque_std=np.full((n, 3), .001),
        sample_count=np.full(n, 40), operator_no_contact=np.ones(n, dtype=bool),
        capture_timestamp_ns=np.arange(n, dtype=np.int64)*1_000_000_000,
    )
    file.with_suffix('.json').write_text(json.dumps({
        'capture_count': n, 'force_unit': 'N', 'torque_unit': 'Nm',
        'parameters': {'gravity_base': [0, 0, -9.80665], 'axis_sign_convention': 'UNVERIFIED'},
    }))
    return file


def test_recovers_known_mass_com_and_bias_with_pose_cross_validation():
    _, g, F, T = synthetic()
    result = evaluate(g, F, T)
    assert result['mass_kg'] == pytest.approx(1.2)
    np.testing.assert_allclose(result['center_of_mass_sensor_m'], [0.01, .02, -.08], atol=1e-12)
    np.testing.assert_allclose(result['force_bias_N'], [.2, -.1, .3], atol=1e-12)
    np.testing.assert_allclose(result['torque_bias_Nm'], [.01, -.02, .005], atol=1e-12)
    assert result['force']['vector_rmse'] < 1e-12
    assert result['torque']['vector_rmse'] < 1e-12
    assert result['leave_one_pose_out']['force']['vector_rmse'] < 1e-12


def test_axis_diagnostics_recognize_y_half_turn():
    _, g, _, _ = synthetic()
    C = np.diag([-1., 1., -1.])
    corrected = g @ C.T
    F = 1.2*corrected + [.2, -.1, .3]
    T = np.cross([.01, .02, -.08], 1.2*corrected) + [.01, -.02, .005]
    candidate, fit = axis_candidates(g, F, T)[0]
    np.testing.assert_allclose(candidate, C)
    assert fit['mass_kg'] == pytest.approx(1.2)
    assert fit['force']['vector_rmse'] < 1e-12
    np.testing.assert_allclose(rpy_rotation([0, 180, 0]), C, atol=1e-12)


def test_cumulative_session_uses_latest_snapshot_without_duplication(tmp_path):
    session = tmp_path/'session'
    snapshot(session/'capture_01', 10)
    latest = snapshot(session/'capture_15')
    (session/'capture_16').mkdir()  # Incomplete snapshot is not selected.
    source, _, arrays, _ = load_dataset(session)
    assert source == latest
    assert len(arrays['force_mean']) == 15


def test_report_keeps_raw_data_and_does_not_enable_online_use(tmp_path):
    source = snapshot(tmp_path/'session'/'capture_15')
    before = hashlib.sha256(source.read_bytes()).hexdigest()
    output, report = analyze(source, tmp_path/'report', load_unchanged=True, plot=False)
    assert report['operator_confirmed_unchanged_load_gripper_and_zero']
    assert report['online_use_ready'] is False
    assert report['axis_diagnostic_best_candidate']['confirmed'] is False
    assert (output/'gravity_fit_report.json').exists()
    assert len((output/'pose_residuals.csv').read_text().splitlines()) == 16
    assert hashlib.sha256(source.read_bytes()).hexdigest() == before
    with pytest.raises(FileExistsError):
        analyze(source, output, plot=False)


def test_rank_deficient_data_is_rejected():
    g = np.tile([0., 0., -9.80665], (15, 1))
    with pytest.raises(ValueError, match='rank deficient'):
        evaluate(g, np.zeros((15, 3)), np.zeros((15, 3)))


def test_left_handed_or_nonfinite_rotations_rejected():
    R, _, F, T = synthetic()
    R[0] = np.diag([-1., 1., 1.])
    with pytest.raises(ValueError, match='right-handed'):
        validate_arrays(F, T, R)
    R[0, 0, 0] = np.nan
    with pytest.raises(ValueError, match='nonfinite'):
        validate_arrays(F, T, R)


def test_no_contact_confirmation_is_required(tmp_path):
    source = snapshot(tmp_path/'capture_15')
    with np.load(source) as data:
        arrays = dict(data)
    arrays['operator_no_contact'][0] = False
    np.savez_compressed(source, **arrays)
    with pytest.raises(ValueError, match='no-contact'):
        load_dataset(source)
