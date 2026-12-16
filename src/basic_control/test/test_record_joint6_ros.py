"""Offline diagnostic extraction: no ROS node, shared memory or motor access."""

import importlib.util
import json
import math
from pathlib import Path

import pytest


SCRIPT = Path(__file__).resolve().parents[3]/'scripts/record_joint6_ros.py'
spec = importlib.util.spec_from_file_location('record_joint6_ros', SCRIPT)
record = importlib.util.module_from_spec(spec)
spec.loader.exec_module(record)
JOINT = 'Left_Arm_Joint6'
TOPICS = dict(controller_state='/left_arm_controller/controller_state',
              joint_states='/joint_states', trajectory='/left_arm_controller/joint_trajectory',
              action_status='/left_arm_controller/follow_joint_trajectory/_action/status')


def state(sec=1, nanosec=0):
    return dict(header=dict(stamp=dict(sec=sec, nanosec=nanosec)),
                joint_names=['Left_Arm_Joint7', JOINT],
                reference=dict(positions=[.7, .2], velocities=[0., 0.]),
                feedback=dict(positions=[.71, .19], velocities=[]),
                output=dict(positions=[.72, .201]),
                error=dict(positions=[-.01, .01]))


@pytest.mark.parametrize('legacy', [False, True])
def test_extract_joint_by_name_and_preserve_control_sign_and_units(legacy):
    message = state()
    if legacy:
        message['desired'] = message.pop('reference')
        message['actual'] = message.pop('feedback')
        message.pop('output')
    row = record.joint_row(message, 'controller_state', JOINT)
    assert row['reference_position_rad'] == .2
    assert row['feedback_position_rad'] == .19
    assert row['reference_minus_feedback_deg'] == pytest.approx(math.degrees(.01))
    assert row['error_position_deg'] == pytest.approx(math.degrees(.01))
    assert row['reference_velocity_rad_s'] == 0.
    assert row['feedback_velocity_rad_s'] is None
    assert row['output_position_rad'] == (None if legacy else .201)


def test_missing_joint_or_arrays_do_not_turn_into_measured_zero():
    assert record.joint_row(state(), 'controller_state', 'missing') is None
    row = record.joint_row(dict(name=[JOINT], position=[float('nan')], velocity=[], effort=[]),
                           'joint_states', JOINT)
    assert row['feedback_position_deg'] is None
    assert row['feedback_velocity_rad_s'] is None
    assert row['joint_states_effort_unverified'] is None


def test_recording_distinguishes_receive_gap_cached_stamp_and_backward_stamp(tmp_path):
    recorder = record.Recorder(tmp_path/'capture', JOINT, TOPICS)
    start = recorder.started_mono
    for elapsed, message in ((0., state(1)), (.02, state(1)), (.32, state(0, 990_000_000))):
        recorder.capture(TOPICS['controller_state'], 'controller_state', message,
                         now=start+elapsed, unix_ns=int((100+elapsed)*1e9))
    recorder.capture(TOPICS['trajectory'], 'trajectory', dict(joint_names=[JOINT], points=[]),
                     now=start+.33, unix_ns=100_330_000_000)
    summary = recorder.finish(plot=False)
    metrics = summary['statistics'][TOPICS['controller_state']]
    assert metrics['reference_position_deg']['peak_to_peak'] == 0.
    assert metrics['receive_interval_ms']['maximum'] == pytest.approx(300.)
    assert metrics['source_interval_ms']['minimum'] == -10.
    assert metrics['repeated_source_stamp_intervals'] == 1
    assert metrics['backward_source_stamp_intervals'] == 1
    assert summary['message_counts'][TOPICS['trajectory']] == 1
    assert len(recorder.rows) == 3  # Future trajectory points are not feedback samples.
    raw = [json.loads(line) for line in (recorder.output/'messages.jsonl').read_text().splitlines()]
    assert len(raw) == 4 and raw[-1]['kind'] == 'trajectory'
    assert raw[1]['receive_mono_ns'] == round((start+.02)*1e9)
    assert len((recorder.output/'joint.csv').read_text().splitlines()) == 4
    assert json.loads((recorder.output/'summary.json').read_text())['limitations'] == record.LIMITATIONS


def test_plot_and_summary_preserve_small_static_feedback_excursions(tmp_path):
    recorder = record.Recorder(tmp_path/'capture', JOINT, TOPICS)
    for i in range(3):
        msg = state(1, i*20_000_000)
        msg['feedback']['positions'][1] = .19+i*1e-5
        recorder.capture(TOPICS['controller_state'], 'controller_state', msg)
        recorder.capture(TOPICS['joint_states'], 'joint_states', dict(
            header=msg['header'], name=[JOINT], position=[.19+i*1e-5], velocity=[], effort=[]))
    summary = recorder.finish()
    assert 'plot_error' not in summary
    assert (recorder.output/'joint.png').stat().st_size > 1000
    metrics = summary['statistics'][TOPICS['controller_state']]
    assert metrics['feedback_position_deg']['peak_to_peak'] == pytest.approx(math.degrees(2e-5))
    assert metrics['reference_position_deg']['peak_to_peak'] == 0.


def test_no_selected_joint_retains_raw_messages_and_reports_no_samples(tmp_path):
    recorder = record.Recorder(tmp_path/'capture', JOINT, TOPICS)
    recorder.capture(TOPICS['joint_states'], 'joint_states', dict(name=['Other'], position=[0.]))
    summary = recorder.finish()
    assert summary['messages_missing_selected_joint'][TOPICS['joint_states']] == 1
    assert summary['statistics'][TOPICS['joint_states']]['feedback_position_deg']['samples'] == 0
    assert not (recorder.output/'joint.png').exists()
    assert (recorder.output/'messages.jsonl').stat().st_size > 0


def test_reference_arrival_keeps_subsequent_target_changes_in_the_window(monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPT.parent))
    import numpy as np
    from analyze_motor36_live import reference_arrival

    time = np.arange(500)*.02
    reference = np.zeros((len(time), 7))
    reference[100:, 5] = 1.
    reference[175:180, 5] = 1.02
    assert reference_arrival(time, reference) == pytest.approx(2.)


@pytest.mark.parametrize('t0_sec, origin, limits', [(None, 98, (0, 24)), (6., 106, (-1, 16))])
def test_sync_plot_keeps_both_recording_tails(monkeypatch, tmp_path, t0_sec, origin, limits):
    monkeypatch.syspath_prepend(str(SCRIPT.parent))
    import numpy as np
    from matplotlib.figure import Figure
    import analyze_motor36_live as analyzer

    drive_time = np.arange(100, 120)
    ros_time = np.arange(98, 123)
    stamps = drive_time * 1_000_000_000
    driver = {field: np.zeros(len(stamps), dtype=int) for field in analyzer.INTEGER_FIELDS}
    driver.update(
        motor_id=np.full(len(stamps), 36), loop_mono_ns=stamps, sequence=drive_time,
        feedback_valid=np.ones(len(stamps), dtype=bool), send_attempted=np.ones(len(stamps), dtype=bool),
        feedback_motor_deg=np.linspace(0, .02, len(stamps)),
        sent_target_motor_deg=np.zeros(len(stamps)), ros_target_motor_deg=np.zeros(len(stamps)),
        send_interval_ms=np.full(len(stamps), 1000.), loop_interval_ms=np.full(len(stamps), 1000.),
    )
    reference = np.zeros((len(ros_time), 7))
    monkeypatch.setattr(analyzer, 'read_arrays', lambda path: driver)
    monkeypatch.setattr(analyzer, 'left_arm_reference', lambda path: (
        ros_time * 1_000_000_000, reference, reference))
    figures = []
    monkeypatch.setattr(Figure, 'savefig', lambda fig, *args, **kwargs: figures.append(fig))

    analyzer.review_arrival(Path('driver.csv'), Path('messages.jsonl'), tmp_path, t0_sec=t0_sec)

    ros_plot, drive_plot, error_plot, _ = figures[0].axes
    assert ros_plot.get_xlim() == pytest.approx(limits)
    expected_ros = ros_time-origin
    expected_drive = drive_time-origin
    assert ros_plot.lines[0].get_xdata() == pytest.approx(expected_ros[expected_ros >= limits[0]])
    assert drive_plot.lines[0].get_xdata() == pytest.approx(expected_drive[expected_drive >= limits[0]])
    assert error_plot.lines[0].get_ydata()[-1] == pytest.approx(.02)
    report = json.loads((tmp_path/'motor36_sync.json').read_text())
    assert report['plot']['span_sec'] == limits[1]-limits[0]
    assert report['common_window_sec'] == (0 if t0_sec is None else 8)
