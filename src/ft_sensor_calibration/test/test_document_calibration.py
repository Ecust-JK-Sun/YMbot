"""Independent physical models for COM and arbitrary installation calibration."""

import hashlib
import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

from ft_sensor_calibration.document_calibration import (
    analyze_document, estimate_com, evaluate_document, fit_document,
)
from ft_sensor_calibration.fit_gravity_compensation import axis_candidates, main
from ft_sensor_calibration.gravity_model import load_model


def synthetic(angles=(17., 164., -11.), noise=False):
    rng = np.random.default_rng(771)
    R = Rotation.random(15, random_state=rng).as_matrix()
    g = np.einsum('nji,j->ni', R, [0., 0., -9.80665])
    Q = Rotation.from_euler('xyz', angles, degrees=True).as_matrix()
    center = np.array([.012, -.006, .093])
    bf, bt = np.array([.4, -.2, 1.3]), np.array([.02, -.01, .006])
    gravity_force = 1.2*(g@Q)
    F, T = gravity_force+bf, np.cross(center, gravity_force)+bt
    if noise:
        F += rng.normal(0., .02, F.shape)
        T += rng.normal(0., .0005, T.shape)
    return R, g, F, T, Q, center, bf, bt


def snapshot(tmp_path, noise=False):
    R, _, F, T, *_ = synthetic(noise=noise)
    capture = tmp_path/'session'/'capture_15'
    capture.mkdir(parents=True)
    path = capture/'gravity_samples.npz'
    np.savez_compressed(path, force_mean=F, torque_mean=T, rotation_base_sensor=R,
                        force_std=np.full((15, 3), .03), torque_std=np.full((15, 3), .001),
                        sample_count=np.full(15, 35), operator_no_contact=np.ones(15, dtype=bool),
                        capture_timestamp_ns=np.arange(15, dtype=np.int64)*1_000_000_000)
    path.with_suffix('.json').write_text(json.dumps(dict(
        capture_count=15, force_unit='N', torque_unit='Nm', parameters=dict(
            gravity_base=[0., 0., -9.80665], base_frame='base_link', sensor_frame='sensor_frame',
            wrench_topic='/kl6e/wrench', axis_sign_convention='UNVERIFIED', load_description='test tool'))))
    return path


def test_com_is_independent_of_fixed_bias_mass_and_pose():
    _, _, F, T, _, center, bf, bt = synthetic()
    actual, k, metrics = estimate_com(F, T)
    np.testing.assert_allclose(actual, center, atol=1e-12)
    np.testing.assert_allclose(k, bt-np.cross(center, bf), atol=1e-12)
    assert metrics['rank'] == 6
    shifted, new_k, _ = estimate_com(F+[2., -1., .5], T+[.2, .1, -.3])
    np.testing.assert_allclose(shifted, center, atol=1e-12)
    np.testing.assert_allclose(new_k, k+[.2, .1, -.3]-np.cross(center, [2., -1., .5]), atol=1e-12)


@pytest.mark.parametrize('angles', [(17., 164., -11.), (0., 180., 0.), (-33., 42., 71.), (0., 0., 0.)])
def test_recovers_arbitrary_proper_rotation_and_all_parameters(angles):
    _, g, F, T, Q, center, bf, bt = synthetic(angles)
    fit = fit_document(g, F, T)
    np.testing.assert_allclose(fit['rotation_sensor_to_reference'], Q, atol=1e-9)
    np.testing.assert_allclose(fit['gravity_axis_rotation'], Q.T, atol=1e-9)
    np.testing.assert_allclose(fit['com_sensor_m'], center, atol=1e-12)
    np.testing.assert_allclose(fit['bias_force_N'], bf, atol=1e-9)
    np.testing.assert_allclose(fit['bias_torque_Nm'], bt, atol=1e-9)
    assert fit['mass_kg'] == pytest.approx(1.2, abs=1e-9)
    assert fit['force']['vector_rmse'] < 1e-9 and fit['torque']['vector_rmse'] < 1e-9
    assert fit['refinement']['jacobian_rank'] == 7


def test_continuous_rotation_resolves_misalignment_missed_by_axis_permutations():
    _, g, F, T, *_ = synthetic()
    _, old_fit = axis_candidates(g, F, T)[0]
    new_fit = fit_document(g, F, T)
    assert old_fit['force']['vector_rmse'] > .1
    assert new_fit['force']['vector_rmse'] < 1e-9


def test_noisy_refinement_and_leave_one_out_refit_every_stage():
    _, g, F, T, Q, center, *_ = synthetic(noise=True)
    fit = evaluate_document(g, F, T)
    assert fit['force']['vector_rmse'] <= fit['initialization']['force_vector_rmse_N']+1e-10
    np.testing.assert_allclose(fit['com_sensor_m'], center, atol=.001)
    assert fit['mass_kg'] == pytest.approx(1.2, abs=.01)
    delta = np.asarray(fit['rotation_sensor_to_reference']).T@Q
    assert Rotation.from_matrix(delta).magnitude() < np.deg2rad(.5)
    fold = fit_document(g[1:], F[1:], T[1:])
    fg = fold['mass_kg']*(np.asarray(fold['gravity_axis_rotation'])@g[0])
    expected = T[0]-np.cross(fold['com_sensor_m'], fg)-fold['bias_torque_Nm']
    np.testing.assert_allclose(fit['leave_one_pose_out']['torque_residual_Nm'][0], expected)
    assert not fit['leave_one_pose_out']['independent_new_pose_validation']


@pytest.mark.parametrize('case', ['constant', 'collinear', 'nan', 'shape'])
def test_bad_com_data_rejected(case):
    _, _, F, T, *_ = synthetic()
    if case == 'constant':
        F[:] = F[0]
    elif case == 'collinear':
        F = np.outer(np.arange(15), [1., 2., 3.])
    elif case == 'nan':
        T[0, 0] = np.nan
    else:
        T = T[:, :2]
    with pytest.raises(ValueError):
        estimate_com(F, T)


def test_planar_gravity_coverage_rejected_before_continuous_calibration():
    a = np.linspace(0., 2*np.pi, 15, endpoint=False)
    g = 9.80665*np.column_stack((np.cos(a), np.sin(a), np.zeros(15)))
    F = 1.2*g+[.4, -.2, 1.3]
    T = np.cross([.012, -.006, .093], 1.2*g)+[.02, -.01, .006]
    with pytest.raises(ValueError, match='three-dimensional'):
        fit_document(g, F, T)


def test_reports_preserve_data_and_both_formats_compensate_unseen_poses(tmp_path):
    source = snapshot(tmp_path)
    before = hashlib.sha256(source.read_bytes()).hexdigest()
    output, report = analyze_document(source, tmp_path/'report', load_unchanged=True, plot=False)
    assert report['schema_version'] == 2 and report['reference_frame'] == 'sensor_frame'
    assert report['online_use_ready'] is False
    assert not report['document_fit']['axes_confirmed']
    assert report['source_sha256'] == before == hashlib.sha256(source.read_bytes()).hexdigest()
    assert len((output/'pose_residuals.csv').read_text().splitlines()) == 16
    _, _, _, _, Q, center, bf, bt = synthetic()
    R = Rotation.from_euler('xyz', [21., -55., 82.], degrees=True).as_matrix()
    fg = 1.2*(Q.T@R.T@[0., 0., -9.80665])
    raw_f = fg+bf+[1., 2., 3.]
    raw_t = np.cross(center, fg)+bt+[.1, .2, .3]
    for file in ('gravity_fit_report.json', 'gravity_calibration.yaml'):
        model = load_model(output/file)
        assert model.variant == 'document_fit'
        (f, t), prediction, aligned = model.compensate(raw_f, raw_t, R)
        np.testing.assert_allclose(f, Q@[1., 2., 3.], atol=1e-9)
        np.testing.assert_allclose(t, Q@[.1, .2, .3], atol=1e-9)
        np.testing.assert_allclose(np.array((f, t))+prediction, aligned, atol=1e-9)
    with pytest.raises(FileExistsError):
        analyze_document(source, output, plot=False)
    with pytest.raises(ValueError, match='legacy variants'):
        load_model(output/'gravity_calibration.yaml', 'axis_candidate')


@pytest.mark.parametrize('bad', ['reflected_Q', 'mismatched_C', 'reference', 'negative_mass'])
def test_document_loader_checks_coordinate_and_parameter_consistency(tmp_path, bad):
    output, _ = analyze_document(snapshot(tmp_path), tmp_path/'report', plot=False)
    file = output/'gravity_calibration.yaml'
    data = yaml.safe_load(file.read_text())
    fit = data['document_fit']
    if bad == 'reflected_Q':
        fit['rotation_sensor_to_reference'] = np.diag([-1., 1., 1.]).tolist()
    elif bad == 'mismatched_C':
        fit['gravity_axis_rotation'] = np.eye(3).tolist()
    elif bad == 'reference':
        data['reference_frame'] = 'unrecorded_wrist'
    else:
        fit['mass_kg'] = -1.
    file.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        load_model(file)


def test_cli_defaults_to_document_and_rejects_double_axis_correction(tmp_path, capsys):
    source = snapshot(tmp_path)
    output = tmp_path/'cli_report'
    main([str(source), '--output-dir', str(output), '--no-plot'])
    assert json.loads((output/'gravity_fit_report.json').read_text())['schema_version'] == 2
    assert '文档方法' in capsys.readouterr().out
    with pytest.raises(SystemExit):
        main([str(source), '--gravity-axis-rpy-deg', '0', '180', '0'])
