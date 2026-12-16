"""Startup-window validity and preservation of later forces, without ROS."""

import numpy as np
import pytest

from ft_sensor_calibration.software_zero import StartupZero


OFFSET = np.array([1.4, .6, -.25, .02, .003, -.017])


def add(zero, seconds, values=OFFSET, frame='sensor_frame'):
    return zero.add(1_000_000_000+round(seconds*1e9), frame, values)


def test_waits_for_warmup_full_window_and_sample_count_then_freezes():
    zero = StartupZero(warmup_sec=1., window_sec=1., min_samples=10, max_gap_sec=.2)
    for i in range(20):
        assert add(zero, i*.1) is None
    np.testing.assert_allclose(add(zero, 2.), 0, atol=1e-14)
    assert zero.phase == 'ready' and zero.sample_count == 11
    np.testing.assert_allclose(zero.offset, OFFSET)
    # Later held contact/pose residuals are retained, rather than learned away.
    external = np.array([3., -2., 1., .2, -.1, .05])
    for i in range(21, 151):
        np.testing.assert_allclose(add(zero, i*.1, OFFSET+external), external)
    saved = zero.offset.copy()
    np.testing.assert_allclose(add(zero, 100., OFFSET+external), external)
    np.testing.assert_array_equal(zero.offset, saved)  # No automatic re-zero on a gap.


def test_warmup_transient_is_excluded_and_moving_window_waits_until_stable():
    zero = StartupZero(warmup_sec=.5, window_sec=1., min_samples=5,
                       max_gap_sec=.2, force_std_max=.1, torque_std_max=.01)
    for i in range(5):
        assert add(zero, i*.1, OFFSET+100.) is None
    for i in range(5, 16):
        assert add(zero, i*.1, OFFSET+np.array([(-1.)**i, 0, 0, 0, 0, 0])) is None
    assert zero.phase == 'unstable'
    for i in range(16, 27):
        result = add(zero, i*.1)
    np.testing.assert_allclose(result, 0, atol=1e-14)
    np.testing.assert_allclose(zero.offset, OFFSET)


@pytest.mark.parametrize('failure', ['nan', 'backwards', 'frame', 'gap'])
def test_bad_or_gapped_data_cannot_complete_an_old_window(failure):
    zero = StartupZero(warmup_sec=.5, window_sec=1., min_samples=5, max_gap_sec=.2)
    for i in range(12):
        assert add(zero, i*.1) is None
    if failure == 'gap':
        assert add(zero, 2.) is None
    else:
        with pytest.raises(ValueError):
            add(zero, .9 if failure == 'backwards' else 1.2,
                OFFSET if failure != 'nan' else np.full(6, np.nan),
                'other' if failure == 'frame' else 'sensor_frame')
        assert add(zero, 2.) is None
    assert zero.phase == 'warmup' and zero.offset is None


def test_invalid_data_after_ready_does_not_change_offset_and_restart_learns_again():
    zero = StartupZero(warmup_sec=0., window_sec=1., min_samples=5, max_gap_sec=.2)
    for i in range(11):
        add(zero, i*.1)
    saved = zero.offset.copy()
    with pytest.raises(ValueError):
        add(zero, 1.1, np.full(6, np.inf))
    np.testing.assert_allclose(add(zero, 1.2, OFFSET+2), np.full(6, 2.))
    np.testing.assert_array_equal(zero.offset, saved)
    restarted = StartupZero(warmup_sec=0., window_sec=1., min_samples=5, max_gap_sec=.2)
    for i in range(11):
        result = add(restarted, i*.1, OFFSET+2)
    np.testing.assert_allclose(result, 0, atol=1e-14)
    np.testing.assert_allclose(restarted.offset, OFFSET+2)


def test_minimum_sample_count_is_required_in_addition_to_elapsed_time():
    zero = StartupZero(warmup_sec=0., window_sec=1., min_samples=20, max_gap_sec=.2)
    for i in range(16):
        assert add(zero, i*.1) is None
    assert zero.offset is None
