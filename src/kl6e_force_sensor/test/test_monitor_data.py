"""History, matching, and disk backpressure tests without ROS or hardware."""

import csv
import threading
import time

import numpy as np

from kl6e_force_sensor.monitor_data import CsvRecorder, Sample, WrenchHistory, paired, statistics


TOPICS = dict(raw='/test/raw', aligned='/test/aligned', compensated='/test/compensated',
              zeroed='/test/zeroed')


def sample(i=1, frame='sensor_frame', values=(1., 2., 3., .1, .2, .3)):
    return Sample(1_790_000_000_000_000_000+i, 1_790_000_000_000_000_000+i,
                  float(i), frame, values)


def test_history_is_bounded_and_invalid_input_does_not_replace_last_valid():
    history = WrenchHistory(TOPICS, capacity=3, horizon=5.)
    for i in range(1, 10):
        assert history.ingest('raw', sample(i))
    rows, latest, valid, invalid = history.snapshot(9., 30.)
    assert [s.received_mono for s in rows['raw']] == [7., 8., 9.]
    assert not history.ingest('raw', sample(10, values=(float('nan'), 0, 0, 0, 0, 0)))
    _, latest, valid, invalid = history.snapshot(10., 30.)
    assert latest['raw'].received_mono == 9. and not valid['raw'] and invalid['raw'] == 1
    history.ingest('raw', sample(11, frame='other_frame'))
    assert len(history.snapshot(11., 30.)[0]['raw']) == 1
    history.ingest('aligned', sample(2))
    assert history.snapshot(11., 30.)[1]['raw'] is None


def test_comparison_requires_identical_timestamp_and_frame_and_deduplicates():
    a, b = paired([sample(1), sample(2), sample(3)],
                  [sample(1, frame='different'), sample(2), sample(2), sample(4)])
    assert [s.stamp_ns for s in a] == [sample(2).stamp_ns]
    assert len(b) == 1


def test_statistics_are_vector_rms_not_norm_of_mean():
    info = statistics([sample(1, values=(1., 0, 0, .1, 0, 0)),
                       sample(2, values=(-1., 0, 0, -.1, 0, 0))])
    np.testing.assert_allclose(info['mean'], 0)
    assert info['force_rms'] == 1.
    np.testing.assert_allclose(info['torque_rms'], .1)
    assert np.isnan(statistics([sample()])['std']).all()
    assert statistics([]) is None


def test_csv_drains_after_stop_and_keeps_integer_timestamps(tmp_path):
    recorder = CsvRecorder()
    path = recorder.start(tmp_path)
    for i in range(20):
        recorder.submit('raw', TOPICS['raw'], sample(i))
    recorder.stop()
    assert recorder.close()
    with open(path) as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 20
    assert rows[0]['stamp_ns'] == str(sample(0).stamp_ns)
    assert rows[0]['axes'] == 'sensor measurement axes'
    assert float(rows[0]['Mz_Nm']) == .3
    assert recorder.status()['written'] == 20 and not recorder.status()['error']
    second = recorder.start(tmp_path)
    assert second != path
    assert recorder.close()


def test_slow_disk_cannot_block_submit_and_overflow_is_visible(tmp_path, monkeypatch):
    import kl6e_force_sensor.monitor_data as module
    real_writer = csv.writer
    entered, release = threading.Event(), threading.Event()

    class SlowWriter:
        def __init__(self, stream):
            self.writer = real_writer(stream)

        def writerow(self, row):
            if row[0] == 'raw':
                entered.set()
                assert release.wait(2.)
            self.writer.writerow(row)

    monkeypatch.setattr(module.csv, 'writer', SlowWriter)
    recorder = CsvRecorder(queue_size=1)
    recorder.start(tmp_path)
    recorder.submit('raw', TOPICS['raw'], sample(1))
    assert entered.wait(1.)
    begin = time.monotonic()
    for i in range(2, 6):
        recorder.submit('raw', TOPICS['raw'], sample(i))
    elapsed = time.monotonic()-begin
    recorder.stop()
    release.set()
    assert recorder.close()
    assert elapsed < .1
    assert recorder.status()['dropped'] == 3 and recorder.status()['written'] == 2
