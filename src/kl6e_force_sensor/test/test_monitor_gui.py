"""Offscreen UI tests: no desktop interaction, EtherCAT, or robot access."""

import os
import time

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
os.environ.setdefault('MPLCONFIGDIR', '/tmp/kl6e_monitor_test_mpl')
os.environ.setdefault('XDG_CACHE_HOME', '/tmp/kl6e_monitor_test_cache')

import numpy as np
import pytest
from PyQt5 import QtWidgets

from kl6e_force_sensor.kl6e_force_monitor import DEFAULT_TOPICS, MonitorWindow
from kl6e_force_sensor.monitor_calibration import load_monitor_context
from kl6e_force_sensor.monitor_data import Sample, WrenchHistory


@pytest.fixture(scope='module')
def app():
    application = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    yield application


@pytest.fixture
def gui(app, tmp_path):
    history = WrenchHistory(DEFAULT_TOPICS)
    window = MonitorWindow(history, tmp_path, sensor_frame='sensor_frame')
    yield history, window
    window.timer.stop()
    history.recorder.close()
    window.close()
    app.processEvents()


def feed(history, source, values, stamp=None, mono=None, frame='sensor_frame'):
    stamp = stamp or time.time_ns()
    history.ingest(source, Sample(stamp, time.time_ns(), mono or time.monotonic(), frame, tuple(values)))
    return stamp


def test_missing_and_stale_inputs_are_not_shown_as_live_zero(gui):
    history, window = gui
    assert '等待' in window.state_label.text()
    assert '—' in window.numbers[0].text()
    feed(history, 'raw', [1., 2., 3., .01, .02, .03], mono=time.monotonic()-2.)
    window.refresh()
    assert '数据超时' in window.state_label.text()
    assert '1.000' in window.numbers[0].text()
    assert '旧值' in window.norm_label.text()


def test_pause_does_not_stop_reception_statistics_or_csv(gui):
    history, window = gui
    window.toggle_record()
    feed(history, 'raw', [1., 2., 3., .01, .02, .03])
    window.refresh()
    before = np.array(window.lines['raw', 0].get_ydata())
    window.toggle_pause()
    feed(history, 'raw', [4., 5., 6., .04, .05, .06])
    window.refresh()
    np.testing.assert_array_equal(window.lines['raw', 0].get_ydata(), before)
    assert '4.000' in window.numbers[0].text()
    assert 'n=2' in window.stats_label.text()
    history.recorder.close()
    assert history.recorder.status()['written'] == 2
    window.toggle_pause()
    window.refresh()
    assert len(window.lines['raw', 0].get_ydata()) == 2


def test_comparison_excludes_unmatched_and_different_frame_messages(gui):
    history, window = gui
    window.mode.setCurrentIndex(2)
    stamp = feed(history, 'aligned', [7., 0, 0, 0, 0, 0])
    feed(history, 'compensated', [0., 0, 0, 0, 0, 0], stamp=stamp+1)
    window.refresh()
    assert '匹配 0 对' in window.state_label.text()
    assert len(window.lines['aligned', 0].get_ydata()) == 0
    feed(history, 'compensated', [.2, 0, 0, 0, 0, 0], stamp=stamp, frame='wrong_frame')
    window.refresh()
    assert '匹配 0 对' in window.state_label.text()
    feed(history, 'compensated', [.2, 0, 0, 0, 0, 0], stamp=stamp)
    window.refresh()
    assert '匹配 1 对' in window.state_label.text()
    assert '0.200' in window.numbers[0].text()
    np.testing.assert_array_equal(window.lines['aligned', 0].get_ydata(), [7.])
    assert 'n=1' in window.stats_label.text()


def test_zeroed_source_is_displayed_and_recorded_independently(gui):
    import csv
    history, window = gui
    window.mode.setCurrentIndex(window.mode.findData('zeroed'))
    assert '等待' in window.state_label.text() and '—' in window.numbers[0].text()
    window.toggle_record()
    stamp = feed(history, 'compensated', [1.5, .6, -.2, .02, 0, -.01])
    feed(history, 'zeroed', [.1, -.1, .01, .001, 0, -.001], stamp=stamp)
    window.refresh()
    assert '/kl6e/wrench_compensated_zeroed' in window.source_label.text()
    assert '0.100' in window.numbers[0].text()
    assert 'n=1' in window.stats_label.text()
    np.testing.assert_allclose(window.lines['zeroed', 0].get_ydata(), [.1])
    assert not window.lines['compensated', 0].get_visible()
    assert history.recorder.close()
    with open(history.recorder.status()['path']) as stream:
        rows = list(csv.DictReader(stream))
    assert {row['source'] for row in rows} == {'compensated', 'zeroed'}
    assert float(next(row for row in rows if row['source'] == 'compensated')['Fx_N']) == 1.5
    history.clear()
    feed(history, 'zeroed', [.2, 0, 0, 0, 0, 0])
    window.refresh()
    assert '0.200' in window.numbers[0].text()  # Clearing curves never recalibrates.


def test_zero_buttons_queue_requests_and_disabled_zero_selects_live_compensation(gui):
    import copy
    history, window = gui

    class Control:
        def __init__(self):
            self.calls = []
            self.info = dict(available=True, busy=False, message='',
                             state=dict(enabled=True, phase='ready', sample_count=200, input_fresh=True),
                             pipeline=dict(phase='ready', message='all streams fresh'))

        def snapshot(self):
            return copy.deepcopy(self.info)

        def request(self, command, value=None):
            self.calls.append((command, value)); self.info['busy'] = True
            return True

    control = Control(); window.zero_control = control
    window.refresh()
    assert window.zero_toggle_button.text() == '关闭软件置零'
    window.zero_toggle_button.click()
    assert control.calls == [('enable', False)]
    assert not window.zero_restart_button.isEnabled()
    control.info.update(busy=False)
    control.info['state'].update(enabled=False, phase='disabled')
    window.mode.setCurrentIndex(window.mode.findData('zeroed'))
    feed(history, 'compensated', [1., 0, 0, 0, 0, 0])
    window.refresh()
    assert window.mode.currentData() == 'compensated'
    assert '1.000' in window.numbers[0].text()
    window.zero_restart_button.click()
    assert control.calls[-1] == ('restart', None)
    assert 'ready' in window.pipeline_label.text()
    control.info.update(available=False, busy=False)
    control.info['state'].update(enabled=True, phase='ready')
    window.refresh()
    assert '当前状态未确认' in window.zero_state_label.text()
    assert not window.zero_restart_button.isEnabled()


def test_latest_calibration_views_keep_current_tf_axes_without_a_second_rotation(app, tmp_path):
    import csv
    from pathlib import Path
    from ft_sensor_calibration.gravity_model import load_model
    from kl6e_force_sensor.pipeline_config import load_profile

    profile = load_profile(Path(__file__).parents[1]/'config/force_pipeline.yaml')
    model = load_model(profile['gravity']['calibration_file'], profile['gravity']['fit_variant'])
    history = WrenchHistory(DEFAULT_TOPICS)
    frame, context = load_monitor_context(profile['gravity']['calibration_file'],
                                          profile['gravity']['fit_variant'])
    window = MonitorWindow(history, tmp_path, sensor_frame=frame, calibration_info=context)
    window.timer.stop()
    external = np.array([1., 2., 3., .1, .2, .3])
    topic_values, expected = {}, {source: [] for source in DEFAULT_TOPICS}
    try:
        path = history.recorder.start(tmp_path)
        for i in range(2):
            residual = (i+1)*external
            predicted = np.asarray(model.predict_measurement_axes(np.eye(3))).ravel()
            raw = predicted+residual
            compensated, _, aligned = model.compensate(raw[:3], raw[3:], np.eye(3))
            values = dict(raw=raw, aligned=np.asarray(aligned).ravel(),
                          compensated=np.asarray(compensated).ravel(),
                          zeroed=np.asarray(compensated).ravel())
            stamp = time.time_ns()+i
            for source, value in values.items():
                feed(history, source, value, stamp=stamp)
                expected[source].append(value)
            topic_values = values
        assert '0.800929 kg' in window.calibration_label.text()
        assert '0.9926 N' in window.calibration_quality_label.text()
        assert '待独立姿态验证' in window.calibration_quality_label.text()
        assert context['axis_rotation_deg'] > 3.
        for mode, source in [('raw', 'raw'), ('aligned', 'aligned'), ('compensated', 'compensated'),
                             ('zeroed', 'zeroed'), ('compare', 'compensated')]:
            window.mode.setCurrentIndex(window.mode.findData(mode))
            window.refresh()
            assert ('传感器本体测量轴' if source == 'raw' else 'sensor_frame（当前 TF 轴') in window.source_label.text()
            assert not hasattr(window, 'display_axes')
            rows = np.asarray(expected[source])
            for i in range(6):
                digits = 3 if i < 3 else 5
                assert f'{rows[-1, i]:.{digits}f}' in window.numbers[i].text()
                np.testing.assert_allclose(window.lines[source, i].get_ydata(), rows[:, i], atol=1e-12)
                assert float(window.stats.item(0, i).text()) == float(f'{rows[:, i].mean():.{digits}f}')
                assert float(window.stats.item(1, i).text()) == float(f'{rows[:, i].std(ddof=1):.{digits}f}')
            np.testing.assert_allclose(history.latest[source].values, topic_values[source])
        for i in range(6):
            np.testing.assert_allclose(window.lines['aligned', i].get_ydata(),
                                       np.asarray(expected['aligned'])[:, i], atol=1e-12)
        assert '匹配 2 对' in window.state_label.text()
        assert history.recorder.close()
        with open(path) as stream:
            recorded = list(csv.DictReader(stream))
        assert len(recorded) == 8
        for source in topic_values:
            row = [row for row in recorded if row['source'] == source][-1]
            np.testing.assert_allclose([float(row[k]) for k in ('Fx_N', 'Fy_N', 'Fz_N',
                                                               'Mx_Nm', 'My_Nm', 'Mz_Nm')], topic_values[source])
            assert row['axes'].startswith('sensor measurement' if source == 'raw' else 'TF sensor')
        feed(history, 'compensated', external, frame='wrong_frame')
        window.mode.setCurrentIndex(window.mode.findData('compensated'))
        window.refresh()
        assert '无法显示' in window.state_label.text()
        assert '—' in window.numbers[0].text()
        assert len(window.lines['compensated', 0].get_ydata()) == 0
    finally:
        history.recorder.close()
        window.close()
        app.processEvents()


def test_raw_wrong_frame_is_not_displayed_as_current_sensor(gui):
    history, window = gui
    feed(history, 'raw', [1., 2., 3., .1, .2, .3], frame='old_sensor_frame')
    window.refresh()
    assert '无法显示' in window.state_label.text()
    assert '—' in window.numbers[0].text()
    assert len(window.lines['raw', 0].get_ydata()) == 0


def test_single_window_switches_four_sources_without_rotating_values_again(app, tmp_path):
    history = WrenchHistory(DEFAULT_TOPICS)
    sensor = MonitorWindow(history, tmp_path, sensor_frame='sensor_frame', view='sensor')
    try:
        assert [sensor.mode.itemData(i) for i in range(sensor.mode.count())] == ['raw', 'filtered', 'compensated', 'base']
        feed(history, 'raw', [1., 2., 3., .1, .2, .3])
        feed(history, 'filtered', [.8, 1.8, 2.8, .08, .18, .28])
        feed(history, 'compensated', [.2, .3, .4, .01, .02, .03])
        feed(history, 'base', [-.3, .2, .4, -.02, .01, .03], frame='base_link')
        sensor.mode.setCurrentIndex(1); sensor.refresh()
        assert '0.800' in sensor.numbers[0].text() and '/kl6e/wrench' in sensor.source_label.text()
        sensor.mode.setCurrentIndex(3); sensor.refresh()
        assert '-0.300' in sensor.numbers[0].text()
        assert '力矩参考点：传感器原点' in sensor.source_label.text()
        assert 'base_link' in sensor.windowTitle()
        np.testing.assert_allclose(sensor.lines['base', 3].get_ydata(), [-.02])
        sensor.mode.setCurrentIndex(2); sensor.refresh()
        assert '0.200' in sensor.numbers[0].text() and 'sensor_frame' in sensor.windowTitle()
        sensor.mode.setCurrentIndex(3)
        feed(history, 'base', [1., 2., 3., .1, .2, .3], frame='sensor_frame')
        sensor.refresh()
        assert '无法显示' in sensor.state_label.text() and '—' in sensor.numbers[0].text()
    finally:
        history.recorder.close(); sensor.close(); app.processEvents()


def test_new_reference_button_is_explicit_and_does_not_write_hardware(app, tmp_path):
    from unittest.mock import Mock
    history = WrenchHistory(DEFAULT_TOPICS)
    control = Mock()
    control.snapshot.return_value = dict(available=True, busy=False, message='',
                                        state=dict(reference_ready=False, bias_revision=0))
    window = MonitorWindow(history, tmp_path, sensor_frame='sensor_frame', view='sensor',
                           gravity_control=control)
    try:
        control.request_reference.assert_not_called()
        assert '等待建立' in window.gravity_state_label.text()
        window.gravity_button.click()
        control.request_reference.assert_called_once_with()
        control.snapshot.return_value['state'].update(reference_ready=True, bias_revision=1)
        window.refresh()
        assert '重力参考已建立' in window.gravity_state_label.text()
    finally:
        history.recorder.close(); window.close(); app.processEvents()


@pytest.mark.parametrize('failure', ['missing_report', 'different_source', 'changed_bias'])
def test_calibration_panel_does_not_claim_metrics_from_an_unrelated_report(tmp_path, failure):
    from pathlib import Path
    import yaml
    from kl6e_force_sensor.pipeline_config import load_profile

    profile = load_profile(Path(__file__).parents[1]/'config/force_pipeline.yaml')
    payload = yaml.safe_load(Path(profile['gravity']['calibration_file']).read_text())
    report = yaml.safe_load(Path(payload['report_file']).read_text())
    payload['report_file'] = str(tmp_path/'report.json')
    if failure == 'different_source':
        report['source_sha256'] = '0'*64
    elif failure == 'changed_bias':
        payload['document_fit']['bias_force_N'][0] += 1.
    if failure != 'missing_report':
        Path(payload['report_file']).write_text(yaml.safe_dump(report))
    path = tmp_path/'calibration.yaml'
    path.write_text(yaml.safe_dump(payload))
    frame, context = load_monitor_context(path, 'document_fit')
    assert frame == 'sensor_frame'
    assert not context['metrics'] and context['report_note']
