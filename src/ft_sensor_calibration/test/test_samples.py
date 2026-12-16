import json

import numpy as np
import pytest

from ft_sensor_calibration.samples import (
    DEFAULTS, Session, angle_deg, rotation, validate_config, validate_window,
)


def config(tmp_path):
    return dict(DEFAULTS, wrench_topic='/verified/wrench', output_dir=str(tmp_path), window_sec=2.0)


def window(n=101, angle=0):
    now = 10_000_000_000
    times = np.linspace(now-2_000_000_000, now, n).astype(np.int64)
    q = [0, np.sin(np.radians(angle)/2), 0, np.cos(np.radians(angle)/2)]
    return dict(
        force_raw=np.tile([1., 2., 3.], (n, 1)),
        torque_raw=np.tile([.1, .2, .3], (n, 1)),
        quaternion_raw=np.tile(q, (n, 1)),
        receive_timestamp_ns=times.copy(), sensor_timestamp_ns=times.copy(),
        sample_timestamp_ns=times.copy(), tf_timestamp_ns=times.copy(),
        joint_timestamp_ns=times.copy(), joint_receive_timestamp_ns=times.copy(),
        joint_positions_raw=np.zeros((n, 2)), joint_velocities_raw=np.full((n, 2), np.nan),
        capture_timestamp_ns=now,
    )


def test_rotations_and_quaternion_sign(tmp_path):
    d = window(angle=90)
    d['quaternion_raw'][::2] *= -1
    pose = validate_window(d, config(tmp_path), [])
    np.testing.assert_allclose(pose.arrays['rotation_base_sensor'] @ [0, 0, 1], [1, 0, 0], atol=1e-12)
    assert angle_deg(d['quaternion_raw'][0], d['quaternion_raw'][1]) < 1e-5
    np.testing.assert_allclose(rotation([0, 0, 0, 1]), np.eye(3))


@pytest.mark.parametrize('failure', [
    'force_noise', 'torque_noise', 'position', 'reported_speed', 'derived_speed',
    'orientation', 'incomplete', 'stale', 'gap', 'duplicate_time', 'clock_skew',
    'joint_sync', 'joint_gap', 'nonfinite', 'too_few',
])
def test_bad_windows_are_rejected(tmp_path, failure):
    d = window()
    if failure == 'force_noise':
        d['force_raw'][::2, 0] += 2
    elif failure == 'torque_noise':
        d['torque_raw'][::2, 0] += .2
    elif failure == 'position':
        d['joint_positions_raw'][:, 0] = np.linspace(0, .02, 101)
    elif failure == 'reported_speed':
        d['joint_velocities_raw'][50, 0] = .03
    elif failure == 'derived_speed':
        d['joint_positions_raw'][50, 0] = .002
    elif failure == 'orientation':
        d['quaternion_raw'][50] = [0, 0, np.sin(.1), np.cos(.1)]
    elif failure == 'incomplete':
        d = window(n=30)
        d['receive_timestamp_ns'] += 500_000_000
    elif failure == 'stale':
        d['capture_timestamp_ns'] += 500_000_000
    elif failure == 'gap':
        d['sample_timestamp_ns'][50:] += 300_000_000
    elif failure == 'duplicate_time':
        d['sample_timestamp_ns'][50] = d['sample_timestamp_ns'][49]
    elif failure == 'clock_skew':
        d['sample_timestamp_ns'] -= 400_000_000
    elif failure == 'joint_sync':
        d['joint_timestamp_ns'] += 100_000_000
    elif failure == 'joint_gap':
        d['joint_timestamp_ns'][50:] += 300_000_000
    elif failure == 'nonfinite':
        d['torque_raw'][50, 0] = np.nan
    elif failure == 'too_few':
        d = window(n=10)
    with pytest.raises(ValueError):
        validate_window(d, config(tmp_path), [])


def test_duplicate_pose(tmp_path):
    p = config(tmp_path)
    old = validate_window(window(), p, [])
    with pytest.raises(ValueError, match='too close'):
        validate_window(window(angle=9), p, [old])
    validate_window(window(angle=30), p, [old])


def test_yaw_only_pose_adds_no_gravity_direction(tmp_path):
    p = config(tmp_path)
    first = validate_window(window(), p, [])
    data = window()
    data['quaternion_raw'][:] = [0., 0., np.sin(np.pi/4), np.cos(np.pi/4)]
    with pytest.raises(ValueError, match='gravity direction is too close'):
        validate_window(data, p, [first])


def test_gravity_is_saved_in_sensor_axes_and_averaged_per_frame(tmp_path):
    data = window(angle=90)
    # Tiny symmetric motion is allowed; its mean vector differs from the vector
    # at the mean orientation, so retain the actual per-frame gravity as well.
    theta = np.radians(np.linspace(89.8, 90.2, len(data['force_raw'])))
    data['quaternion_raw'][:, 1] = np.sin(theta/2)
    data['quaternion_raw'][:, 3] = np.cos(theta/2)
    p = config(tmp_path)
    pose = validate_window(data, p, [])
    expected = np.array([rotation(q).T @ p['gravity_base'] for q in data['quaternion_raw']])
    np.testing.assert_allclose(pose.arrays['gravity_sensor_raw'], expected)
    np.testing.assert_allclose(pose.arrays['gravity_sensor_mean'], expected.mean(axis=0))
    assert pose.arrays['gravity_sensor_mean'][0] > 9.8


def test_delayed_window_uses_sample_time_and_rejects_truncation(tmp_path):
    data = window()
    end = data['capture_timestamp_ns']
    data['window_end_timestamp_ns'] = end
    data['window_start_timestamp_ns'] = end - 2_000_000_000
    data['capture_timestamp_ns'] += 100_000_000
    data['receive_timestamp_ns'] += 50_000_000
    validate_window(data, config(tmp_path), [])
    data['sample_timestamp_ns'] += 20_000_000
    with pytest.raises(ValueError, match='incomplete'):
        validate_window(data, config(tmp_path), [])


@pytest.mark.parametrize('updates', [
    {'capture_delay_sec': -0.1}, {'capture_delay_sec': 0.3},
    {'capture_delay_sec': float('nan')}, {'min_gravity_direction_deg': 181.},
    {'min_gravity_direction_deg': 0.},
])
def test_invalid_capture_settings(tmp_path, updates):
    with pytest.raises(ValueError):
        validate_config(dict(config(tmp_path), **updates))


def test_cumulative_bundle_without_pickle(tmp_path):
    p = config(tmp_path)
    session = Session(p)
    first = validate_window(window(n=51), p, [])
    folder1 = session.save(first, ['a', 'b'])
    second = validate_window(window(n=101, angle=30), p, session.poses)
    folder2 = session.save(second, ['a', 'b'])
    assert folder1.exists() and len(list(folder2.iterdir())) == 3
    with np.load(next(folder2.glob('*.npz')), allow_pickle=False) as saved:
        assert saved['force_raw'].shape == (2, 101, 3)
        assert np.isnan(saved['force_raw'][0, 51:]).all()
        assert (saved['sensor_timestamp_ns'][0, 51:] == -1).all()
        np.testing.assert_array_equal(saved['sample_count'], [51, 101])
        np.testing.assert_allclose(saved['force_mean'], [[1, 2, 3], [1, 2, 3]])
        assert saved['operator_no_contact'].all()
        assert saved['joint_names'].tolist() == ['a', 'b']
        assert saved['gravity_sensor_raw'].shape == (2, 101, 3)
        assert np.isnan(saved['gravity_sensor_raw'][0, 51:]).all()
        np.testing.assert_allclose(saved['gravity_sensor_mean'][0], [0., 0., -9.80665])
    metadata = json.loads(next(folder2.glob('*.json')).read_text())
    assert metadata['capture_count'] == 2 and not metadata['minimum_reached']
    assert len(next(folder2.glob('*.csv')).read_text().splitlines()) == 3


def test_failed_save_does_not_accept_pose(tmp_path, monkeypatch):
    session = Session(config(tmp_path))
    pose = validate_window(window(), session.config, [])
    def fail(*args, **kwargs):
        raise OSError('disk full')
    monkeypatch.setattr(np, 'savez_compressed', fail)
    with pytest.raises(OSError, match='disk full'):
        session.save(pose, ['a', 'b'])
    assert not session.poses and not list(session.path.iterdir())


def test_maximum_and_invalid_config(tmp_path):
    p = config(tmp_path)
    validate_config(p)
    with pytest.raises(ValueError):
        validate_config(dict(p, max_captures=21))
    with pytest.raises(ValueError):
        validate_config(dict(p, wrench_topic=''))
    session = Session(p)
    pose = validate_window(window(), p, [])
    session.poses = [pose] * 20
    with pytest.raises(ValueError, match='maximum'):
        session.save(pose, ['a', 'b'])
