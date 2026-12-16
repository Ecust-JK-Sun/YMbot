"""Check real event rates, idle windows and bounded diagnostic queues."""

import json

import pytest

from ft_sensor_calibration import runtime_metrics as module


def make_metrics(monkeypatch, **kwargs):
    monkeypatch.setattr(module, 'monotonic', lambda: 0.)
    return module.RuntimeMetrics(enabled=True, **kwargs)


def test_goal_rate_counts_submissions_independently_of_accepted_goals(monkeypatch):
    m = make_metrics(monkeypatch)
    for i in range(25):
        m.record('joint_goal_submit', now=.02+i*.04)
    m.record('joint_goal_accepted', now=.99)
    status = m.snapshot(now=1.)
    assert status['stages']['joint_goal_submit']['rate_hz'] == 25.
    assert status['stages']['joint_goal_accepted']['rate_hz'] == 1.
    assert m.snapshot(now=2.)['stages']['joint_goal_submit']['rate_hz'] == 0.


def test_each_timing_sample_and_summary_have_distinct_units(monkeypatch):
    m = make_metrics(monkeypatch)
    m.record('ik', .002, now=.1, solver_ms=1.5, solver_sequence=7)
    m.record('ik', .004, now=.2, solver_ms=3.5, solver_sequence=8)
    lines = m.log_lines(now=1.)
    rows = [json.loads(line.partition('] ')[2]) for line in lines]
    assert [row['duration_ms'] for row in rows[:-1]] == [2., 4.]
    assert rows[-1]['stages']['ik']['mean_ms'] == 3.
    assert not m.log_lines(now=1.1)


def test_logging_backpressure_is_bounded_and_does_not_lose_statistics(monkeypatch):
    m = make_metrics(monkeypatch, capacity=3)
    for i in range(10):
        m.record('admittance', .001, now=.1+i*.01)
    status = m.snapshot(now=1.)
    assert status['stages']['admittance']['count'] == 10
    assert status['dropped_log_events'] == 7
    assert len(m.log_lines(now=.9)) == 3


def test_summary_only_mode_preserves_timing_and_rate_records(monkeypatch):
    m = make_metrics(monkeypatch, each_sample=False)
    m.record('gravity_compensation', .0001, now=.2)
    lines = m.log_lines(now=1.)
    assert len(lines) == 1 and lines[0].startswith('[PERF_SUMMARY]')
    assert m.snapshot(now=1.)['stages']['gravity_compensation']['count'] == 1


def test_registered_stages_report_zero_hz_before_first_command(monkeypatch):
    m = make_metrics(monkeypatch)
    m.register('joint_goal_submit')
    assert m.snapshot(now=1.)['stages']['joint_goal_submit'] == dict(
        count=0, window_count=0, rate_hz=0.)


@pytest.mark.parametrize('duration', [-1., float('nan'), float('inf')])
def test_invalid_timing_samples_are_rejected(monkeypatch, duration):
    with pytest.raises(ValueError):
        make_metrics(monkeypatch).record('ik', duration)
