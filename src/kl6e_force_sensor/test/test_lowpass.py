import math

import pytest

from kl6e_force_sensor.lowpass import WrenchLowPass


def test_first_sample_and_constant_input_preserve_all_axes():
    f = WrenchLowPass()
    values = (6., -2., -9., .03, -.4, .002)
    assert f.update(values, 10.) == values
    for i in range(1, 101):
        assert f.update(values, 10.+i*.1) == pytest.approx(values)


def test_step_follows_elapsed_time_for_irregular_sampling_and_sustained_force():
    f = WrenchLowPass(cutoff_hz=1.)
    f.update([0.]*6, 0.)
    step = (12., -5., 2., .3, -.6, .01)
    for t in (.05, .13, .26, .34, .5, .7, .9, 1.1, 1.3):
        result = f.update(step, t)
        assert result == pytest.approx([v*(1.-math.exp(-math.tau*t)) for v in step])
    # A held external force converges to the measured force rather than being zeroed.
    assert result == pytest.approx(step, rel=.001)


def test_alternating_noise_is_attenuated_without_removing_dc():
    f = WrenchLowPass(cutoff_hz=1.)
    f.update([10.]*6, 0.)
    output = [f.update([10.+(-1)**i]*6, i*.1)[0] for i in range(1, 101)]
    assert max(abs(v-10.) for v in output[20:]) < .4
    assert sum(output[-20:])/20 == pytest.approx(10., abs=.0001)


def test_long_gap_restarts_from_current_reading_without_zero_or_old_value():
    f = WrenchLowPass(reset_gap_sec=.5)
    f.update([1.]*6, 1.)
    assert f.update([20.]*6, 2.) == (20.,)*6
    assert f.gap_resets == 1 and f.alpha == 1.
    result = f.update([30.]*6, 2.1)
    assert all(20. < v < 30. for v in result)


@pytest.mark.parametrize('values, stamp', [([0.]*5, 1.1), ([float('nan')]*6, 1.1),
                                         ([float('inf')]*6, 1.1), ([2.]*6, float('nan')),
                                         ([2.]*6, 1.), ([2.]*6, .9)])
def test_rejected_input_does_not_poison_state(values, stamp):
    f = WrenchLowPass()
    f.update([1.]*6, 1.)
    with pytest.raises(ValueError):
        f.update(values, stamp)
    assert f.values == (1.,)*6 and f.stamp_sec == 1.
    assert all(math.isfinite(v) for v in f.update([2.]*6, 1.2))


@pytest.mark.parametrize('kwargs', [dict(cutoff_hz=0.), dict(cutoff_hz=-1.),
                                   dict(cutoff_hz=float('nan')), dict(reset_gap_sec=0.),
                                   dict(reset_gap_sec=float('inf'))])
def test_invalid_configuration(kwargs):
    with pytest.raises(ValueError):
        WrenchLowPass(**kwargs)
