"""ROS-independent validation and lossless, pickle-free session storage."""

import csv
from dataclasses import dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import tempfile

import numpy as np


DEFAULTS = {
    'wrench_topic': '/kl6e/wrench_raw',
    'wrench_type': 'geometry_msgs/msg/WrenchStamped',
    'wrench_stamp_source': 'host_pdo_receive',
    'base_frame': 'base_link', 'sensor_frame': 'sensor_frame',
    'joint_state_topic': '/joint_states', 'joint_names': [],
    'window_sec': 4.0, 'capture_delay_sec': 0.1, 'min_samples': 20,
    'target_captures': 15, 'min_captures': 10, 'max_captures': 20,
    'force_std_max': 0.5, 'torque_std_max': 0.05,
    'joint_velocity_max': 0.02, 'joint_position_delta_max': 0.01,
    'orientation_change_max': 1.0, 'min_pose_rotation_deg': 10.0,
    'min_gravity_direction_deg': 10.0,
    'max_sample_gap_sec': 0.2, 'max_data_age_sec': 0.2,
    'joint_sync_tolerance_sec': 0.05,
    'gravity_base': [0.0, 0.0, -9.80665],
    'output_dir': 'ft_calibration_data_base_link',
    'axis_sign_convention': 'UNVERIFIED', 'load_description': 'UNRECORDED',
}


def validate_config(p):
    if p['wrench_stamp_source'] not in ('sensor_header', 'host_poll_midpoint', 'host_pdo_receive'):
        raise ValueError('wrench_stamp_source must be sensor_header, host_poll_midpoint or host_pdo_receive')
    for key in ('window_sec', 'force_std_max', 'torque_std_max',
                'joint_velocity_max', 'joint_position_delta_max',
                'orientation_change_max', 'min_pose_rotation_deg',
                'min_gravity_direction_deg',
                'max_sample_gap_sec', 'max_data_age_sec', 'joint_sync_tolerance_sec'):
        if not math.isfinite(p[key]) or p[key] <= 0:
            raise ValueError(f'{key} must be finite and positive')
    if not math.isfinite(p['capture_delay_sec']) or p['capture_delay_sec'] < 0:
        raise ValueError('capture_delay_sec must be finite and nonnegative')
    if p['capture_delay_sec'] > p['max_data_age_sec']:
        raise ValueError('capture_delay_sec must not exceed max_data_age_sec')
    for key in ('orientation_change_max', 'min_pose_rotation_deg', 'min_gravity_direction_deg'):
        if p[key] > 180:
            raise ValueError(f'{key} must not exceed 180 degrees')
    for key in ('min_samples', 'min_captures', 'target_captures', 'max_captures'):
        if isinstance(p[key], bool) or not isinstance(p[key], int):
            raise ValueError(f'{key} must be an integer')
    if not 10 <= p['min_captures'] <= p['target_captures'] <= p['max_captures'] <= 20:
        raise ValueError('require 10 <= min <= target <= max captures <= 20')
    if p['min_samples'] < 3 or p['max_sample_gap_sec'] >= p['window_sec']:
        raise ValueError('require min_samples >= 3 and max_sample_gap_sec < window_sec')
    if not all(p[k].strip() for k in ('wrench_topic', 'base_frame', 'sensor_frame',
                                     'joint_state_topic', 'output_dir')):
        raise ValueError('wrench_topic, frames, joint topic and output_dir must be explicit/nonempty')
    if p['base_frame'] == p['sensor_frame']:
        raise ValueError('base_frame and sensor_frame must differ')
    g = np.asarray(p['gravity_base'], dtype=float)
    if g.shape != (3,) or not np.isfinite(g).all() or np.linalg.norm(g) == 0:
        raise ValueError('gravity_base must be a finite, nonzero 3-vector')
    if len(set(p['joint_names'])) != len(p['joint_names']):
        raise ValueError('joint_names contains duplicates')


def normalize_quaternion(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if q.shape != (4,) or not np.isfinite(q).all() or abs(norm - 1.0) > 0.01:
        raise ValueError('TF quaternion is invalid or not normalized')
    return q / norm


def rotation(q):
    x, y, z, w = normalize_quaternion(q)
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def angle_deg(a, b):
    return float(np.degrees(2 * np.arccos(np.clip(abs(np.dot(a, b)), 0, 1))))


def check_times(times, max_gap, label):
    times = np.asarray(times, dtype=np.int64)
    differences = np.diff(times)
    if len(times) < 2 or np.any(differences <= 0):
        raise ValueError(f'{label}: timestamps must strictly increase')
    if differences.max() / 1e9 > max_gap:
        raise ValueError(f'{label}: data gap exceeds {max_gap:g}s')


@dataclass
class Pose:
    arrays: dict
    metrics: dict


def validate_window(data, p, previous):
    """Input includes every received wrench and JointState in the selected window."""
    n = len(data['force_raw'])
    if n < p['min_samples']:
        raise ValueError(f'only {n} samples; need {p["min_samples"]}')
    for key, shape in (('force_raw', (n, 3)), ('torque_raw', (n, 3)),
                       ('quaternion_raw', (n, 4)), ('sample_timestamp_ns', (n,)),
                       ('receive_timestamp_ns', (n,))):
        if np.shape(data[key]) != shape:
            raise ValueError(f'{key}: invalid array shape')
    nj = len(data['joint_timestamp_ns'])
    pos = data['joint_positions_raw']
    if (nj < 3 or np.ndim(pos) != 2 or pos.shape[0] != nj or pos.shape[1] == 0
            or np.shape(data['joint_velocities_raw']) != pos.shape):
        raise ValueError('invalid joint window arrays')
    for key in ('force_raw', 'torque_raw', 'quaternion_raw', 'joint_positions_raw'):
        if not np.isfinite(data[key]).all():
            raise ValueError(f'{key}: nonfinite data')
    for key in ('receive_timestamp_ns', 'sample_timestamp_ns', 'joint_timestamp_ns'):
        check_times(data[key], p['max_sample_gap_sec'], key)
    end = data.get('window_end_timestamp_ns', data['capture_timestamp_ns'])
    if not 0 <= data['capture_timestamp_ns'] - end <= int(p['max_data_age_sec'] * 1e9):
        raise ValueError('capture window is stale or in the future')
    start = end - int(p['window_sec'] * 1e9)
    receipt = data['receive_timestamp_ns']
    gap_ns = int(p['max_sample_gap_sec'] * 1e9)
    sample_times = data['sample_timestamp_ns']
    # The collector selects by sample time. Older callers of this shared helper
    # (online bias capture) still select by receipt time.
    coverage = sample_times if 'window_end_timestamp_ns' in data else receipt
    if (coverage[0] < start or coverage[-1] > end
            or coverage[0] - start > gap_ns
            or end - coverage[-1] > min(gap_ns, int(p['max_data_age_sec'] * 1e9))
            or receipt[-1] > data['capture_timestamp_ns']):
        raise ValueError('window is incomplete or wrench data is stale')
    if np.max(np.abs(receipt - sample_times)) > p['max_data_age_sec'] * 1e9:
        raise ValueError('sensor stamp and reception time differ too much; check clocks')
    joint_times = data['joint_timestamp_ns']
    if (joint_times[0] > sample_times[0] + p['joint_sync_tolerance_sec'] * 1e9
            or joint_times[-1] < sample_times[-1] - p['joint_sync_tolerance_sec'] * 1e9):
        raise ValueError('joint states do not cover the sensor window')
    if 'window_end_timestamp_ns' in data and (
            joint_times[0] > start + p['joint_sync_tolerance_sec'] * 1e9
            or joint_times[-1] < end - p['joint_sync_tolerance_sec'] * 1e9):
        raise ValueError('joint states do not cover the full capture window')
    indices = np.abs(joint_times[:, None] - sample_times[None, :]).argmin(axis=0)
    sync_error = np.abs(joint_times[indices] - sample_times) / 1e9
    if sync_error.max() > p['joint_sync_tolerance_sec']:
        raise ValueError('joint/wrench synchronization exceeds tolerance')
    delta = np.ptp(pos, axis=0)
    derived_vel = np.abs(np.diff(pos, axis=0) / (np.diff(joint_times)[:, None] / 1e9))
    if delta.max() > p['joint_position_delta_max']:
        raise ValueError(f'joint position range {delta.max():.5g} exceeds threshold')
    supplied_vel = data['joint_velocities_raw']
    if np.isinf(supplied_vel).any():
        raise ValueError('joint velocity contains infinity')
    finite_vel = np.abs(supplied_vel[np.isfinite(supplied_vel)])
    speed = max(float(derived_vel.max()), float(finite_vel.max()) if finite_vel.size else 0)
    if speed > p['joint_velocity_max']:
        raise ValueError(f'joint speed {speed:.5g} exceeds threshold')
    force_std = np.std(data['force_raw'], axis=0, ddof=1)
    torque_std = np.std(data['torque_raw'], axis=0, ddof=1)
    if force_std.max() > p['force_std_max']:
        raise ValueError(f'force std {force_std.max():.5g} N exceeds threshold')
    if torque_std.max() > p['torque_std_max']:
        raise ValueError(f'torque std {torque_std.max():.5g} Nm exceeds threshold')
    qs = np.array([normalize_quaternion(q) for q in data['quaternion_raw']])
    # Markley mean handles q and -q; pairwise diameter catches back-and-forth drift.
    _, eigenvectors = np.linalg.eigh(qs.T @ qs)
    mean_q = eigenvectors[:, -1]
    max_angle = 0.0
    for q in qs:
        max_angle = max(max_angle, float(np.degrees(2*np.arccos(
            np.clip(np.abs(qs @ q), 0, 1))).max()))
    if max_angle > p['orientation_change_max']:
        raise ValueError(f'orientation range {max_angle:.4g} deg exceeds threshold')
    for old in previous:
        if angle_deg(mean_q, old.arrays['quaternion_base_sensor']) < p['min_pose_rotation_deg']:
            raise ValueError('pose is too close to an accepted pose; rotate the wrist further')
    # Rotating about gravity can change the quaternion without adding excitation.
    # Average per-frame gravity, rather than assuming R(mean quaternion) is exact.
    gravity = np.asarray(p['gravity_base'], dtype=float)
    gravity_sensor_raw = np.array([rotation(q).T @ gravity for q in qs])
    gravity_sensor_mean = gravity_sensor_raw.mean(axis=0)
    gravity_direction = gravity_sensor_mean / np.linalg.norm(gravity_sensor_mean)
    separation = 180.0
    for old in previous:
        old_gravity = old.arrays['gravity_sensor_mean']
        old_direction = old_gravity / np.linalg.norm(old_gravity)
        separation = min(separation, float(np.degrees(np.arccos(np.clip(
            gravity_direction @ old_direction, -1., 1.)))))
    if previous and separation < p['min_gravity_direction_deg']:
        raise ValueError('gravity direction is too close to an accepted pose; tilt the wrist '
                         f'(minimum separation {separation:.3g} deg)')
    result = dict(data)
    result.update(
        force_mean=np.mean(data['force_raw'], axis=0),
        torque_mean=np.mean(data['torque_raw'], axis=0),
        force_std=force_std, torque_std=torque_std,
        quaternion_base_sensor=mean_q, rotation_base_sensor=rotation(mean_q),
        gravity_sensor_raw=gravity_sensor_raw, gravity_sensor_mean=gravity_sensor_mean,
        joint_positions=np.mean(pos, axis=0),
        joint_positions_aligned=pos[indices],
        joint_sync_error_sec=sync_error,
        sample_count=n, joint_sample_count=len(joint_times),
        operator_no_contact=True,
    )
    return Pose(result, {
        'orientation_range_deg': max_angle,
        'joint_position_range_max': float(delta.max()),
        'joint_speed_max': speed,
        'joint_velocity_missing_fraction': float(np.isnan(supplied_vel).mean()),
        'joint_sync_error_sec_max': float(sync_error.max()),
        'receive_rate_hz': float((n-1)*1e9/(receipt[-1]-receipt[0])),
        'gravity_direction_separation_deg': separation,
    })


def padded(rows):
    shape = (len(rows), max(len(r) for r in rows), *rows[0].shape[1:])
    integer = np.issubdtype(rows[0].dtype, np.integer)
    out = np.full(shape, -1 if integer else np.nan,
                  dtype=np.int64 if integer else np.float64)
    for i, row in enumerate(rows):
        out[i, :len(row)] = row
    return out


class Session:
    """Each accepted capture creates an atomic directory with a cumulative snapshot."""

    def __init__(self, p):
        self.config = dict(p)
        self.poses = []
        self.joint_names = None
        self.created = datetime.now().astimezone().isoformat()
        self.stem = 'gravity_samples_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        root = Path(p['output_dir']).expanduser().resolve()
        root.mkdir(parents=True, exist_ok=True)
        self.path = root / self.stem
        self.path.mkdir()  # Exclusive: never overwrite another session.

    def save(self, pose, joint_names):
        if len(self.poses) >= self.config['max_captures']:
            raise ValueError('maximum number of captures reached')
        if self.joint_names is not None and list(joint_names) != self.joint_names:
            raise ValueError('joint schema changed during session')
        poses = self.poses + [pose]
        raw_keys = {
            'force_raw', 'torque_raw', 'quaternion_raw', 'receive_timestamp_ns',
            'sensor_timestamp_ns', 'sample_timestamp_ns', 'tf_timestamp_ns',
            'joint_timestamp_ns', 'joint_receive_timestamp_ns',
            'joint_positions_raw', 'joint_velocities_raw',
            'joint_positions_aligned', 'joint_sync_error_sec',
            'gravity_sensor_raw',
        }
        arrays = {}
        for key in pose.arrays:
            rows = [np.asarray(s.arrays[key]) for s in poses]
            arrays[key] = padded(rows) if key in raw_keys else np.stack(rows)
        arrays['joint_names'] = np.asarray(joint_names, dtype=str)
        target = self.path / f'capture_{len(poses):02d}'
        # Rename the entire bundle only after all three files have been written.
        with tempfile.TemporaryDirectory(prefix='.pending_', dir=self.path) as stage:
            stage = Path(stage)
            np.savez_compressed(stage / (self.stem + '.npz'), **arrays)
            components = ('Fx_N', 'Fy_N', 'Fz_N', 'Mx_Nm', 'My_Nm', 'Mz_Nm')
            with (stage / (self.stem + '.csv')).open('x', newline='', encoding='utf-8') as stream:
                fields = ['pose', 'capture_timestamp_ns', 'window_start_timestamp_ns',
                          'window_end_timestamp_ns', 'sample_count', 'joint_sample_count',
                          'operator_no_contact', *components,
                          *(f'{c}_std' for c in components),
                          'qx', 'qy', 'qz', 'qw', 'gx_sensor_m_s2', 'gy_sensor_m_s2',
                          'gz_sensor_m_s2', *pose.metrics]
                writer = csv.DictWriter(stream, fieldnames=fields)
                writer.writeheader()
                for i, s in enumerate(poses, 1):
                    a = s.arrays
                    writer.writerow(dict(
                        pose=i, capture_timestamp_ns=a['capture_timestamp_ns'],
                        window_start_timestamp_ns=a.get('window_start_timestamp_ns',
                            a['capture_timestamp_ns']-int(self.config['window_sec']*1e9)),
                        window_end_timestamp_ns=a.get('window_end_timestamp_ns', a['capture_timestamp_ns']),
                        sample_count=a['sample_count'], joint_sample_count=a['joint_sample_count'],
                        operator_no_contact=True,
                        **dict(zip(components, [*a['force_mean'], *a['torque_mean']])),
                        **dict(zip((f'{c}_std' for c in components), [*a['force_std'], *a['torque_std']])),
                        **dict(zip(('qx', 'qy', 'qz', 'qw'), a['quaternion_base_sensor'])),
                        **dict(zip(('gx_sensor_m_s2', 'gy_sensor_m_s2', 'gz_sensor_m_s2'),
                                   a['gravity_sensor_mean'])),
                        **s.metrics,
                    ))
            metadata = {
                'schema_version': 1, 'created_at': self.created,
                'saved_at': datetime.now().astimezone().isoformat(),
                'parameters': self.config, 'joint_names': list(joint_names),
                'capture_count': len(poses),
                'minimum_reached': len(poses) >= self.config['min_captures'],
                'target_reached': len(poses) >= self.config['target_captures'],
                'force_unit': 'N', 'torque_unit': 'Nm',
                'quaternion_order': 'xyzw',
                'rotation_convention': 'v_base = R_base_sensor @ v_sensor',
                'gravity_convention': 'gravity_sensor = R_base_sensor.T @ gravity_base; m/s^2',
                'window_selection': 'sample_timestamp_ns; end = capture time - capture_delay_sec',
                'gravity_direction_first_pose_sentinel_deg': 180.0,
                'sensor_timestamp_missing': -1,
                'stamped_time_source': self.config['wrench_stamp_source'],
                'headerless_time_source': 'ROS reception clock; sensor acquisition time unknown',
                'padding': 'NaN for floats, -1 for timestamps; slice by sample_count/joint_sample_count',
                'joint_velocity_missing': 'NaN (empty velocity array or per-joint NaN); finite differences always checked',
                'no_contact_confirmation': 'operator confirmed by calling ~/capture',
                'poses': [s.metrics for s in poses],
            }
            with (stage / (self.stem + '.json')).open('x', encoding='utf-8') as stream:
                json.dump(metadata, stream, ensure_ascii=False, indent=2, allow_nan=False)
            os.rename(stage, target)
        self.poses = poses
        self.joint_names = list(joint_names)
        return target
