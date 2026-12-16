"""Offline gravity fitting and axis diagnostics; never changes URDF or ROS data."""

import argparse
import csv
from datetime import datetime
import hashlib
from itertools import permutations, product
import json
from pathlib import Path

import numpy as np


def cross_matrix(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def rpy_rotation(degrees):
    r, p, y = np.radians(degrees)
    Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def validate_arrays(force, torque, rotations):
    n = len(force)
    if force.shape != (n, 3) or torque.shape != (n, 3) or rotations.shape != (n, 3, 3):
        raise ValueError('expected force/torque [N,3], rotation [N,3,3]')
    if not all(np.isfinite(a).all() for a in (force, torque, rotations)):
        raise ValueError('nonfinite force, torque or rotation')
    if not np.allclose(rotations.transpose(0, 2, 1) @ rotations, np.eye(3), atol=1e-5):
        raise ValueError('rotation matrices are not orthonormal')
    if not np.allclose(np.linalg.det(rotations), 1, atol=1e-5):
        raise ValueError('rotation matrices must be right-handed')


def solve(gravity_sensor, force, torque):
    n = len(force)
    A = np.column_stack((gravity_sensor.reshape(-1), np.tile(np.eye(3), (n, 1))))
    force_coef, _, force_rank, _ = np.linalg.lstsq(A, force.reshape(-1), rcond=None)
    B = np.column_stack((np.vstack([-cross_matrix(g) for g in gravity_sensor]),
                         np.tile(np.eye(3), (n, 1))))
    moment_coef, _, moment_rank, _ = np.linalg.lstsq(B, torque.reshape(-1), rcond=None)
    if force_rank < 4 or moment_rank < 6:
        raise ValueError('pose set is rank deficient; vary gravity direction further')
    return force_coef, moment_coef


def predict(gravity_sensor, force_coef, moment_coef):
    force = force_coef[0]*gravity_sensor + force_coef[1:]
    # Fit first moment h=m*r directly: tau=h x g+b_M. Avoid division by small m.
    torque = np.cross(np.broadcast_to(moment_coef[:3], gravity_sensor.shape), gravity_sensor)
    return force, torque + moment_coef[3:]


def residual_metrics(residual):
    norms = np.linalg.norm(residual, axis=1)
    return {
        'vector_rmse': float(np.sqrt(np.mean(norms**2))),
        'max_vector_error': float(norms.max()),
        'axis_rmse': np.sqrt(np.mean(residual**2, axis=0)).tolist(),
    }


def evaluate(gravity_sensor, force, torque, cross_validate=True):
    fcoef, tcoef = solve(gravity_sensor, force, torque)
    fp, tp = predict(gravity_sensor, fcoef, tcoef)
    mass = float(fcoef[0])
    result = {
        'mass_kg': mass, 'force_bias_N': fcoef[1:].tolist(),
        'first_moment_kg_m': tcoef[:3].tolist(),
        'center_of_mass_sensor_m': (tcoef[:3]/mass).tolist() if abs(mass) > 1e-8 else None,
        'torque_bias_Nm': tcoef[3:].tolist(),
        'positive_mass': mass > 0,
        'force': residual_metrics(force-fp), 'torque': residual_metrics(torque-tp),
        'force_residual_N': (force-fp).tolist(),
        'torque_residual_Nm': (torque-tp).tolist(),
        'force_prediction_N': fp.tolist(), 'torque_prediction_Nm': tp.tolist(),
    }
    if cross_validate:
        fe, te = [], []
        for i in range(len(force)):
            keep = np.arange(len(force)) != i
            fc, tc = solve(gravity_sensor[keep], force[keep], torque[keep])
            f, t = predict(gravity_sensor[i:i+1], fc, tc)
            fe.append(force[i]-f[0])
            te.append(torque[i]-t[0])
        result['leave_one_pose_out'] = {
            'force': residual_metrics(np.array(fe)),
            'torque': residual_metrics(np.array(te)),
            'force_residual_N': np.asarray(fe).tolist(),
            'torque_residual_Nm': np.asarray(te).tolist(),
            'independent_new_pose_validation': False,
        }
    return result


def axis_candidates(gravity_sensor, force, torque):
    """Rank 24 proper signed axis permutations for diagnosis only."""
    candidates = []
    for order in permutations(range(3)):
        for signs in product((-1., 1.), repeat=3):
            C = np.eye(3)[list(order)] * np.array(signs)[:, None]
            if np.linalg.det(C) < 0:
                continue
            fit = evaluate(gravity_sensor @ C.T, force, torque, cross_validate=False)
            if fit['positive_mass']:
                candidates.append((C, fit))
    candidates.sort(key=lambda item: item[1]['force']['vector_rmse'])
    return candidates


def load_dataset(source):
    source = Path(source).expanduser().resolve()
    if source.is_dir():
        # A session snapshot is cumulative: select latest, never concatenate them.
        if not list(source.glob('*.npz')):
            captures = sorted(source.glob('capture_[0-9][0-9]'))
            complete = [p for p in captures if len(list(p.glob('*.npz'))) == 1
                        and len(list(p.glob('*.json'))) == 1]
            if not complete:
                raise ValueError('no complete capture snapshots found')
            source = complete[-1]
        paths = list(source.glob('*.npz'))
        if len(paths) != 1:
            raise ValueError('specify a snapshot containing exactly one NPZ')
        source = paths[0]
    metadata = json.loads(source.with_suffix('.json').read_text(encoding='utf-8'))
    with np.load(source, allow_pickle=False) as data:
        arrays = {k: data[k].copy() for k in (
            'force_mean', 'torque_mean', 'rotation_base_sensor', 'force_std',
            'torque_std', 'sample_count', 'operator_no_contact', 'capture_timestamp_ns')}
    force, torque, rotations = (arrays[k] for k in ('force_mean', 'torque_mean', 'rotation_base_sensor'))
    validate_arrays(force, torque, rotations)
    n = len(force)
    if not 10 <= n <= 20 or metadata['capture_count'] != n:
        raise ValueError('need 10..20 poses with matching JSON capture_count')
    if not np.all(arrays['operator_no_contact']):
        raise ValueError('every pose must have operator no-contact confirmation')
    for key in ('force_std', 'torque_std'):
        if arrays[key].shape != (n, 3) or not np.isfinite(arrays[key]).all() or np.any(arrays[key] < 0):
            raise ValueError(f'invalid {key}')
    if arrays['sample_count'].shape != (n,) or np.any(arrays['sample_count'] < 3):
        raise ValueError('invalid sample counts')
    if metadata.get('force_unit') != 'N' or metadata.get('torque_unit') != 'Nm':
        raise ValueError('expected N/Nm units')
    gravity = np.array(metadata['parameters']['gravity_base'], dtype=float)
    if gravity.shape != (3,) or not np.isfinite(gravity).all() or np.linalg.norm(gravity) == 0:
        raise ValueError('invalid gravity_base')
    return source, metadata, arrays, gravity


def write_plot(path, current, candidate):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True, constrained_layout=True)
    for ax, key, unit in zip(axes, ('force_residual_N', 'torque_residual_Nm'), ('N', 'Nm')):
        for fit, label, style in ((current, 'Current frame convention', 'o-'),
                                  (candidate, 'Diagnostic axis hypothesis', 's--')):
            if fit is not None:
                norm = np.linalg.norm(fit[key], axis=1)
                ax.plot(np.arange(1, len(norm)+1), norm, style, label=label)
        ax.set_ylabel(f'Vector residual ({unit})')
        ax.grid(alpha=0.3)
        ax.legend()
    axes[0].set_title('Static gravity fit: axis hypothesis is unconfirmed')
    axes[-1].set_xlabel('Pose number')
    fig.savefig(path, dpi=180)
    plt.close(fig)


def analyze(source, output=None, correction=None, load_unchanged=False, plot=True):
    source, metadata, arrays, gravity = load_dataset(source)
    force, torque = arrays['force_mean'], arrays['torque_mean']
    g_recorded = np.einsum('nji,j->ni', arrays['rotation_base_sensor'], gravity)
    correction = np.eye(3) if correction is None else np.asarray(correction, dtype=float)
    validate_arrays(np.zeros((1, 3)), np.zeros((1, 3)), correction[None])
    g_current = g_recorded @ correction.T
    current = evaluate(g_current, force, torque)
    candidates = axis_candidates(g_recorded, force, torque)
    best = None
    if candidates:
        C, _ = candidates[0]
        best = evaluate(g_recorded @ C.T, force, torque)
        best['gravity_axis_rotation'] = C.tolist()
        best['axis_mapping'] = [('-' if C[i].sum() < 0 else '+') + 'XYZ'[int(abs(C[i]).argmax())]
                                for i in range(3)]
        best['confirmed'] = False
        best['selection_used_all_poses'] = True
    singular = np.linalg.svd(g_recorded-g_recorded.mean(axis=0), compute_uv=False)
    warnings = []
    if not current['positive_mass']:
        warnings.append('Nonpositive mass: check sensor axes, force sign and gravity reference.')
    if current['force']['vector_rmse'] > 0.5:
        warnings.append('Force fit vector RMSE exceeds the diagnostic reference 0.5 N.')
    if current['torque']['vector_rmse'] > 0.05:
        warnings.append('Torque fit vector RMSE exceeds the diagnostic reference 0.05 Nm.')
    if metadata['parameters'].get('axis_sign_convention', 'UNVERIFIED') == 'UNVERIFIED':
        warnings.append('Physical sensor axes/signs are unverified.')
    if not load_unchanged:
        warnings.append('Unchanged load, gripper state and zero settings were not confirmed.')
    if singular[-1] < singular[0]*0.05:
        warnings.append('Gravity directions have weak three-dimensional coverage.')
    warnings.append('Validate on additional poses before online compensation.')
    report = {
        'schema_version': 1, 'created_at': datetime.now().astimezone().isoformat(),
        'source_npz': str(source), 'source_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
        'pose_count': len(force), 'source_parameters': metadata['parameters'],
        'operator_confirmed_unchanged_load_gripper_and_zero': load_unchanged,
        'source_capture_timestamp_ns': arrays['capture_timestamp_ns'].tolist(),
        'gravity_base_m_s2': gravity.tolist(),
        'model': 'f=m*C*R_bs.T*g_base+b_F; tau=(m*r) cross (C*R_bs.T*g_base)+b_M',
        'axis_rotation_meaning': 'g_measurement=C@g_recorded; equivalent R_actual=R_recorded@C.T',
        'weighting': 'equal weight per pose mean; no samples removed',
        'current_gravity_axis_rotation': correction.tolist(), 'current_fit': current,
        'gravity_direction_singular_values': singular.tolist(),
        'gravity_direction_condition': float(singular[0]/singular[-1]) if singular[-1] > 1e-10 else None,
        'sample_count_range': [int(arrays['sample_count'].min()), int(arrays['sample_count'].max())],
        'max_force_std_N': float(arrays['force_std'].max()),
        'max_torque_std_Nm': float(arrays['torque_std'].max()),
        'axis_diagnostic_best_candidate': best,
        'axis_diagnostic_top_candidates': [
            {'rotation': C.tolist(), 'mass_kg': fit['mass_kg'], 'force': fit['force'], 'torque': fit['torque']}
            for C, fit in candidates[:3]],
        'online_use_ready': False, 'warnings': warnings,
    }
    target = Path(output).expanduser().resolve() if output else source.parent.parent / (
        'gravity_fit_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    target.mkdir(parents=True, exist_ok=False)
    # JSON is written last as the completion marker; never overwrite raw captures.
    with (target/'pose_residuals.csv').open('x', newline='', encoding='utf-8') as stream:
        fields = ['pose', 'sample_count', 'force_std_max_N', 'torque_std_max_Nm']
        for name in ('current', 'axis_hypothesis'):
            fields += [f'{name}_force_error_N', f'{name}_torque_error_Nm',
                       f'{name}_loo_force_error_N', f'{name}_loo_torque_error_Nm']
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for i in range(len(force)):
            row = dict(pose=i+1, sample_count=int(arrays['sample_count'][i]),
                       force_std_max_N=float(arrays['force_std'][i].max()),
                       torque_std_max_Nm=float(arrays['torque_std'][i].max()))
            for name, fit in (('current', current), ('axis_hypothesis', best)):
                if fit is not None:
                    for kind, key, unit in (('force', 'force_residual_N', 'N'),
                                            ('torque', 'torque_residual_Nm', 'Nm')):
                        row[f'{name}_{kind}_error_{unit}'] = float(np.linalg.norm(fit[key][i]))
                        row[f'{name}_loo_{kind}_error_{unit}'] = float(np.linalg.norm(
                            fit['leave_one_pose_out'][key][i]))
            writer.writerow(row)
    if plot:
        write_plot(target/'residuals.png', current, best)
    with (target/'gravity_fit_report.json').open('x', encoding='utf-8') as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
    return target, report


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path, help='session, snapshot directory, or NPZ path')
    parser.add_argument('--output-dir', type=Path, help='new report directory; existing directory rejected')
    parser.add_argument('--method', choices=('document', 'legacy'), default='document',
                        help='document: independent COM and continuous rotation (default); legacy: fixed-axis diagnostic')
    parser.add_argument('--gravity-axis-rpy-deg', nargs=3, type=float,
                        help='legacy only: explicit gravity-vector axis correction Rz*Ry*Rx; default identity')
    parser.add_argument('--load-and-zero-unchanged', action='store_true',
                        help='operator confirms same load/gripper state and no re-zeroing')
    parser.add_argument('--no-plot', action='store_true')
    options = parser.parse_args(args)
    if options.method == 'document' and options.gravity_axis_rpy_deg is not None:
        parser.error('--gravity-axis-rpy-deg is only for --method legacy; document method estimates rotation')
    try:
        if options.method == 'document':
            from .document_calibration import analyze_document
            target, report = analyze_document(options.input, options.output_dir,
                                              options.load_and_zero_unchanged, not options.no_plot)
        else:
            target, report = analyze(options.input, options.output_dir,
                                     rpy_rotation(options.gravity_axis_rpy_deg or [0., 0., 0.]),
                                     options.load_and_zero_unchanged, not options.no_plot)
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f'拟合失败：{exc}\n')
    print(f'数据：{report["source_npz"]}\n姿态数：{report["pose_count"]}')
    if options.method == 'document':
        fit = report['document_fit']
        print(f'文档方法：质量 {fit["mass_kg"]:.6f} kg，'
              f'力向量 RMSE {fit["force"]["vector_rmse"]:.4f} N，'
              f'力矩向量 RMSE {fit["torque"]["vector_rmse"]:.5f} Nm')
        print('独立质心（测量轴，mm）：'+str((1000*np.asarray(fit['com_sensor_m'])).tolist()))
        print('连续安装旋转 Q（测量轴 -> '+report['reference_frame']+'）：\n'+
              str(np.asarray(fit['rotation_sensor_to_reference'])))
        print('在线参数：'+str(target/'gravity_calibration.yaml'))
    else:
        fit = report['current_fit']
        print(f'当前坐标约定：质量 {fit["mass_kg"]:.6f} kg，'
              f'力向量 RMSE {fit["force"]["vector_rmse"]:.4f} N，'
              f'力矩向量 RMSE {fit["torque"]["vector_rmse"]:.5f} Nm')
    if options.method == 'legacy' and report['axis_diagnostic_best_candidate'] is not None:
        best = report['axis_diagnostic_best_candidate']
        print(f'未确认轴向假设 {best["axis_mapping"]}：质量 {best["mass_kg"]:.6f} kg，'
              f'力向量 RMSE {best["force"]["vector_rmse"]:.4f} N')
    for warning in report['warnings']:
        print('检查项：'+warning)
    print(f'报告：{target}\n本工具仅离线分析，未启用在线补偿。')


if __name__ == '__main__':
    main()
