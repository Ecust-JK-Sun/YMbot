"""Document method: independent COM, affine/SVD initialization, SO(3) refinement.

E is the rigid TF frame recorded in rotation_base_sensor. S is the manufacturer's
measurement axes, which need not agree with that nominal TF frame. Q maps S to E.
No sensor-origin translation is needed; every torque stays at the sensor origin.
"""

import csv
from datetime import datetime
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import yaml

from .fit_gravity_compensation import cross_matrix, load_dataset, residual_metrics
from .gravity_model import proper_rotation


def estimate_com(force, torque):
    """Solve tau = r x F + k without mass, pose, or prior bias removal."""
    force, torque = np.asarray(force, dtype=float), np.asarray(torque, dtype=float)
    if (force.ndim != 2 or force.shape[1] != 3 or torque.shape != force.shape
            or len(force) < 3 or not np.isfinite(force).all() or not np.isfinite(torque).all()):
        raise ValueError('COM fit needs at least three finite [N,3] force/torque pairs')
    design = np.column_stack((np.vstack([-cross_matrix(f) for f in force]),
                              np.tile(np.eye(3), (len(force), 1))))
    coef, _, rank, singular = np.linalg.lstsq(design, torque.reshape(-1), rcond=None)
    if rank != 6:
        raise ValueError('COM fit rank deficient: vary force directions; translations alone are insufficient')
    center, k = coef[:3], coef[3:]
    residual = torque-(np.cross(center, force)+k)
    return center, k, dict(
        rank=int(rank), design_singular_values=singular.tolist(),
        force_variation_singular_values_N=np.linalg.svd(force-force.mean(axis=0), compute_uv=False).tolist(),
        torque=residual_metrics(residual), torque_residual_Nm=residual.tolist(),
        k_Nm=k.tolist(),
        model='tau=r cross F+k; k=b_tau-r cross b_F',
    )


def fit_document(gravity_reference, force, torque):
    """Fit one pose set; positive mass and proper rotation are constrained."""
    u, force, torque = (np.asarray(a, dtype=float) for a in (gravity_reference, force, torque))
    if (u.ndim != 2 or u.shape[1] != 3 or force.shape != u.shape or torque.shape != u.shape
            or not np.isfinite(u).all()):
        raise ValueError('expected matching finite gravity/force/torque [N,3] arrays')
    center, k, com = estimate_com(force, torque)
    design = np.column_stack((u, np.ones(len(u))))
    affine, _, rank, singular = np.linalg.lstsq(design, force, rcond=None)
    if rank != 4:
        raise ValueError('installation fit rank deficient: gravity samples need three-dimensional coverage')
    linear = affine[:3].T  # Document C=m*Q.T; not a pure rotation.
    U, scales, Vt = np.linalg.svd(linear)
    D = np.diag([1., 1., np.linalg.det(U@Vt)])
    A0 = proper_rotation(U@D@Vt)  # A=Q.T maps reference E -> measurement S.
    uc, fc = u-u.mean(axis=0), force-force.mean(axis=0)
    denominator = float(np.sum(uc**2))
    if denominator <= np.finfo(float).eps:
        raise ValueError('gravity direction variation is zero')
    mass0 = float(np.sum(fc*(uc@A0.T))/denominator)
    if not np.isfinite(mass0) or mass0 <= 0:
        raise ValueError('SVD initialization has nonpositive mass; check wrench sign and units')
    bias0 = force.mean(axis=0)-mass0*(A0@u.mean(axis=0))
    start = np.r_[Rotation.from_matrix(A0).as_rotvec(), np.log(mass0), bias0]
    # Very broad numerical bounds prevent exp overflow; these are not payload ratings.
    lower = np.array([-np.inf]*3+[-30.]+[-np.inf]*3)
    upper = np.array([np.inf]*3+[30.]+[np.inf]*3)
    if not lower[3] < start[3] < upper[3]:
        raise ValueError('initial mass scale is outside numerical bounds; verify units')

    def residual(parameters):
        A = Rotation.from_rotvec(parameters[:3]).as_matrix()
        mass = np.exp(parameters[3])
        return (mass*(u@A.T)+parameters[4:]-force).reshape(-1)

    optimized = least_squares(residual, start, bounds=(lower, upper), loss='linear',
                              ftol=1e-12, xtol=1e-12, gtol=1e-12, max_nfev=1000)
    if not optimized.success or not np.isfinite(optimized.x).all():
        raise ValueError('installation refinement failed: '+optimized.message)
    jac_rank = int(np.linalg.matrix_rank(optimized.jac))
    if jac_rank != 7:
        raise ValueError('refined mass/rotation/bias are not fully observable')
    A = proper_rotation(Rotation.from_rotvec(optimized.x[:3]).as_matrix())
    mass = float(np.exp(optimized.x[3]))
    force_bias = optimized.x[4:]
    torque_bias = k+np.cross(center, force_bias)
    force_g = mass*(u@A.T)
    fp = force_g+force_bias
    tp = np.cross(center, force_g)+torque_bias
    return dict(
        mass_kg=mass, com_sensor_m=center.tolist(),
        first_moment_kg_m=(mass*center).tolist(),
        bias_force_N=force_bias.tolist(), bias_torque_Nm=torque_bias.tolist(),
        rotation_sensor_to_reference=A.T.tolist(), gravity_axis_rotation=A.tolist(),
        rotation_sensor_to_reference_quaternion_xyzw=Rotation.from_matrix(A.T).as_quat().tolist(),
        axes_confirmed=False, independent_com_fit=com,
        initialization=dict(affine_matrix_m_QT=linear.tolist(), affine_bias_N=affine[3].tolist(),
                            affine_rank=int(rank), affine_design_singular_values=singular.tolist(),
                            affine_scale_singular_values=scales.tolist(),
                            affine_determinant=float(np.linalg.det(linear)), mass_kg=mass0,
                            force_vector_rmse_N=float(np.sqrt(np.mean(residual(start).reshape(-1, 3)**2)*3))),
        refinement=dict(success=True, jacobian_rank=jac_rank, evaluations=int(optimized.nfev),
                        message=str(optimized.message), loss='linear; no samples removed or downweighted'),
        force=residual_metrics(force-fp), torque=residual_metrics(torque-tp),
        force_residual_N=(force-fp).tolist(), torque_residual_Nm=(torque-tp).tolist(),
        force_prediction_N=fp.tolist(), torque_prediction_Nm=tp.tolist(),
    )


def evaluate_document(gravity_reference, force, torque):
    gravity_reference, force, torque = (np.asarray(a, dtype=float) for a in (gravity_reference, force, torque))
    result = fit_document(gravity_reference, force, torque)
    fe, te = [], []
    # Refit ALL stages, including COM and installation rotation, on each training fold.
    for i in range(len(force)):
        keep = np.arange(len(force)) != i
        fit = fit_document(gravity_reference[keep], force[keep], torque[keep])
        g = fit['mass_kg']*(np.asarray(fit['gravity_axis_rotation'])@gravity_reference[i])
        fe.append(force[i]-g-np.asarray(fit['bias_force_N']))
        te.append(torque[i]-np.cross(fit['com_sensor_m'], g)-np.asarray(fit['bias_torque_Nm']))
    result['leave_one_pose_out'] = dict(
        force=residual_metrics(np.asarray(fe)), torque=residual_metrics(np.asarray(te)),
        force_residual_N=np.asarray(fe).tolist(), torque_residual_Nm=np.asarray(te).tolist(),
        independent_new_pose_validation=False,
        refit_stages='COM, affine/SVD initialization, SO(3)/positive-mass refinement, torque bias',
    )
    return result


def write_document_plot(path, fit):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True, constrained_layout=True)
    for ax, key, unit in zip(axes, ('force_residual_N', 'torque_residual_Nm'), ('N', 'Nm')):
        poses = np.arange(1, len(fit[key])+1)
        ax.plot(poses, np.linalg.norm(fit[key], axis=1), 'o-', label='Full gravity model fit')
        ax.plot(poses, np.linalg.norm(fit['leave_one_pose_out'][key], axis=1), 's--', label='Leave-one-pose-out')
        if key == 'torque_residual_Nm':
            ax.plot(poses, np.linalg.norm(fit['independent_com_fit'][key], axis=1), 'x:',
                    label='Independent COM fit (raw force)')
        ax.set_ylabel(f'Vector residual ({unit})')
        ax.grid(alpha=.3)
        ax.legend()
    axes[0].set_title('Document method: independent COM and continuous installation rotation')
    axes[-1].set_xlabel('Pose number')
    fig.savefig(path, dpi=180)
    plt.close(fig)


def analyze_document(source, output=None, load_unchanged=False, plot=True):
    source, metadata, arrays, gravity = load_dataset(source)
    params = metadata['parameters']
    for key in ('base_frame', 'sensor_frame', 'wrench_topic'):
        if not isinstance(params.get(key), str) or not params[key].strip():
            raise ValueError(f'document calibration requires recorded {key}')
    if params['base_frame'] == params['sensor_frame']:
        raise ValueError('base and reference frames must differ')
    force, torque = arrays['force_mean'], arrays['torque_mean']
    u = np.einsum('nji,j->ni', arrays['rotation_base_sensor'], gravity)
    fit = evaluate_document(u, force, torque)
    singular = np.linalg.svd(u-u.mean(axis=0), compute_uv=False)
    warnings = ['Validate on independent, stationary, no-contact poses before online use.',
                'SO(3) installation estimate is not a physical-axis verification.',
                'Reference E is the recorded TF sensor_frame; manufacturer measurement axes S are distinct.']
    if not load_unchanged:
        warnings.append('Unchanged load, gripper state and zero settings were not confirmed.')
    if fit['initialization']['affine_determinant'] <= 0:
        warnings.append('Affine map contains reflection: verify force/torque action sign and axis conventions.')
    scales = np.asarray(fit['initialization']['affine_scale_singular_values'])
    if scales.min() < .8*scales.max():
        warnings.append('Affine singular values differ by more than 20%; inspect units, noise, pose definitions and contacts.')
    if singular[-1] < .05*singular[0]:
        warnings.append('Gravity directions have weak three-dimensional coverage.')
    for name, unit, threshold in (('force', 'N', .5), ('torque', 'Nm', .05)):
        if fit[name]['vector_rmse'] > threshold:
            warnings.append(f'{name} vector RMSE exceeds diagnostic reference {threshold:g} {unit}; not an acceptance limit.')
    report = dict(
        schema_version=2, calibration_method='document', created_at=datetime.now().astimezone().isoformat(),
        source_npz=str(source), source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        pose_count=len(force), source_parameters=params, reference_frame=params['sensor_frame'],
        operator_confirmed_unchanged_load_gripper_and_zero=bool(load_unchanged),
        source_capture_timestamp_ns=arrays['capture_timestamp_ns'].tolist(),
        gravity_base_m_s2=gravity.tolist(), document_fit=fit,
        model='F=m*Q.T*R_BE.T*g_B+b_F; tau=r cross (m*Q.T*R_BE.T*g_B)+b_tau',
        rotation_convention='Q=rotation_sensor_to_reference maps measurement axes S to recorded TF reference E; C=Q.T',
        output_convention='Rotate residuals by Q into the existing TF sensor_frame; origin remains the sensor origin',
        weighting='equal weight per pose mean; linear loss; no samples removed or downweighted',
        gravity_direction_singular_values=singular.tolist(),
        sample_count_range=[int(arrays['sample_count'].min()), int(arrays['sample_count'].max())],
        online_use_ready=False, warnings=warnings,
    )
    target = Path(output).expanduser().resolve() if output else source.parent.parent / (
        'gravity_document_fit_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    target.mkdir(parents=True, exist_ok=False)
    core_keys = ('mass_kg', 'com_sensor_m', 'first_moment_kg_m', 'bias_force_N', 'bias_torque_Nm',
                 'rotation_sensor_to_reference', 'gravity_axis_rotation', 'axes_confirmed')
    calibration = {k: report[k] for k in (
        'schema_version', 'calibration_method', 'created_at', 'source_npz', 'source_sha256',
        'source_parameters', 'reference_frame', 'gravity_base_m_s2',
        'operator_confirmed_unchanged_load_gripper_and_zero', 'online_use_ready', 'warnings')}
    calibration['document_fit'] = {k: fit[k] for k in core_keys}
    calibration['report_file'] = str(target/'gravity_fit_report.json')
    with (target/'gravity_calibration.yaml').open('x', encoding='utf-8') as stream:
        yaml.safe_dump(calibration, stream, allow_unicode=True, sort_keys=False)
    with (target/'pose_residuals.csv').open('x', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('pose', 'sample_count', 'com_torque_error_Nm', 'force_error_N',
                         'torque_error_Nm', 'loo_force_error_N', 'loo_torque_error_Nm'))
        for i in range(len(force)):
            writer.writerow((i+1, int(arrays['sample_count'][i]),
                             float(np.linalg.norm(fit['independent_com_fit']['torque_residual_Nm'][i])),
                             float(np.linalg.norm(fit['force_residual_N'][i])),
                             float(np.linalg.norm(fit['torque_residual_Nm'][i])),
                             float(np.linalg.norm(fit['leave_one_pose_out']['force_residual_N'][i])),
                             float(np.linalg.norm(fit['leave_one_pose_out']['torque_residual_Nm'][i]))))
    if plot:
        write_document_plot(target/'residuals.png', fit)
    with (target/'gravity_fit_report.json').open('x', encoding='utf-8') as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
    return target, report
