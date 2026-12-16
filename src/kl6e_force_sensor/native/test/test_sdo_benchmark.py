"""Hardware-free subprocess checks for the standalone SDO benchmark."""
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

BINARY = sys.argv.pop(1)


class SdoBenchmark(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix='kl6e_sdo_test_')
        self.path = Path(self.tmp.name)/'read.csv'

    def tearDown(self):
        self.tmp.cleanup()

    def run_program(self, mode='changing', *args):
        return subprocess.run(
            [BINARY, '--output', str(self.path), '--duration', '.3', *args],
            env={**os.environ, 'SDO_FAKE_MODE': mode}, text=True,
            capture_output=True, timeout=5)

    def load(self):
        with self.path.open() as stream:
            rows = list(csv.DictReader(stream))
        with Path(str(self.path)+'.summary.json').open() as stream:
            report = json.load(stream, parse_constant=lambda value: self.fail(value))
        return rows, report

    def test_changing_six_axes_and_per_call_timing(self):
        result = self.run_program()
        self.assertEqual(result.returncode, 0, result.stderr)
        rows, report = self.load()
        valid = [r for r in rows if r['status'] == 'ok']
        self.assertGreater(len(valid), 6)
        self.assertEqual(len(valid), report['valid_groups'])
        self.assertEqual(report['timeout_errors'], 0)
        self.assertGreater(report['changed_vectors'], 0)
        self.assertAlmostEqual(report['axes']['Fx_N']['values']['peak_to_peak'], 5.)
        self.assertAlmostEqual(report['axes']['My_Nm']['values']['peak_to_peak'], .5, places=6)
        self.assertEqual(report['timestamp_source'], 'host_poll_midpoint')
        last_stamp = 0
        for row in valid:
            self.assertEqual(row['completed_axes'], '6')
            self.assertGreater(int(row['timestamp_unix_ns']), last_stamp)
            last_stamp = int(row['timestamp_unix_ns'])
            total = sum(float(row[name+'_read_ms']) for name in ('Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz'))
            self.assertLessEqual(total, float(row['read_duration_ms'])+.01)
            self.assertTrue(all(math.isfinite(float(row[name])) for name in
                                ('Fx_N', 'Fy_N', 'Fz_N', 'Mx_Nm', 'My_Nm', 'Mz_Nm')))

    def test_timeout_abort_bad_length_nonfinite_and_missing_values(self):
        result = self.run_program('faults')
        self.assertEqual(result.returncode, 1)
        rows, report = self.load()
        self.assertEqual(report['timeout_errors'], 2)
        self.assertEqual(report['failed_groups'], 5)
        statuses = [r['status'] for r in rows]
        for status in ('timeout', 'sdo_error', 'bad_size', 'nonfinite'):
            self.assertIn(status, statuses)
        bad_size = next(r for r in rows if r['status'] == 'bad_size')
        self.assertEqual(bad_size['completed_axes'], '2')
        self.assertEqual(bad_size['Fz_N'], '')
        self.assertEqual(bad_size['Mz_Nm'], '')
        aborted = next(r for r in rows if r['abort_code'] == '0x05040000')
        self.assertEqual(aborted['status'], 'timeout')
        self.assertGreater(report['valid_groups'], 0)

    def test_slow_calls_are_budget_overruns_not_sdo_timeouts(self):
        result = self.run_program('slow', '--duration', '.25')
        self.assertEqual(result.returncode, 0, result.stderr)
        _, report = self.load()
        self.assertGreater(report['over_budget_groups'], 0)
        self.assertGreater(report['missed_target_slots'], 0)
        self.assertEqual(report['timeout_errors'], 0)
        self.assertLess(report['actual_valid_hz'], 45)
        self.assertGreater(report['valid_group_read_ms']['p50'], 20)

    def test_identical_vectors_are_reported_without_fabricated_changes(self):
        result = self.run_program('fixed')
        self.assertEqual(result.returncode, 0, result.stderr)
        _, report = self.load()
        self.assertEqual(report['changed_vectors'], 0)
        self.assertEqual(report['longest_identical_run'], report['valid_groups'])
        self.assertGreater(report['longest_identical_sec'], .1)
        self.assertEqual(report['axes']['Fx_N']['values']['peak_to_peak'], 0)

    def test_unpaced_run_and_existing_output_preserved(self):
        result = self.run_program('fixed', '--rate', '0')
        self.assertEqual(result.returncode, 0, result.stderr)
        _, report = self.load()
        self.assertEqual(report['target_hz'], 0)
        self.assertEqual(report['missed_target_slots'], 0)
        original = self.path.read_bytes()
        self.assertEqual(self.run_program().returncode, 1)
        self.assertEqual(self.path.read_bytes(), original)

    def test_help_validation_and_wrong_slave_do_not_read(self):
        help_result = subprocess.run([BINARY, '--help'], capture_output=True, text=True, timeout=5)
        self.assertEqual(help_result.returncode, 0)
        self.assertIn('NOT cancellation', help_result.stdout)
        for args in (('--rate', '-1'), ('--rate', 'nan'), ('--position', '1.5'),
                     ('--duration', '-1'), ('--group-budget-ms', '0'), ('--missing',)):
            self.assertEqual(self.run_program('changing', *args).returncode, 1)
        self.assertEqual(self.run_program('wrong_slave').returncode, 1)
        self.assertEqual(self.run_program('open_error').returncode, 1)
        self.assertFalse(self.path.exists())


if __name__ == '__main__':
    unittest.main()
