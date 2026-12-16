"""Real driver hooks + a separate recording process; SDK stubs abort on hardware init."""

import csv
import importlib.util
import json
import math
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time

import pytest

ROOT = Path(__file__).resolve().parents[3]
DRIVER = ROOT / 'utils/ymbot_d_sharedmemory_driver'
SCRIPT = ROOT / 'scripts/record_motor36.py'
spec = importlib.util.spec_from_file_location('record_motor36', SCRIPT)
record = importlib.util.module_from_spec(spec)
spec.loader.exec_module(record)


@pytest.fixture(scope='module')
def binary(tmp_path_factory):
    output = tmp_path_factory.mktemp('motor36_stream') / 'offline'
    subprocess.run([
        'c++', '-std=c++17', '-O1', '-ffunction-sections', '-fdata-sections',
        '-I'+str(DRIVER/'include'), str(DRIVER/'test/motor36_stream_offline.cpp'),
        '-Wl,--gc-sections', '-lyaml-cpp', '-o', str(output),
    ], check=True, capture_output=True, text=True)
    return output


@pytest.fixture
def endpoint(binary, request):
    # Short private paths stay below Linux's sockaddr_un path limit.
    with tempfile.TemporaryDirectory(prefix='m36test_') as directory:
        path = Path(directory)/'driver.sock'
        mode = getattr(request, 'param', 'serve')
        process = subprocess.Popen([str(binary), str(path), mode], stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE, text=True)
        try:
            assert process.stdout.readline().strip() == 'READY'
            yield path, process
        finally:
            process.terminate()
            process.communicate(timeout=3)
            assert process.returncode == 0


def run_script(path, *args, motors=(36,)):
    selection = ['--motors', *map(str, motors)] if motors is not None else []
    return subprocess.run(['/usr/bin/python3', str(SCRIPT), '--socket', str(path), *map(str, args), *selection],
                          text=True, capture_output=True, timeout=6)


def test_check_confirms_endpoint_without_opening_a_recording(endpoint, tmp_path):
    path, process = endpoint
    output = tmp_path/'probe.csv'
    result = run_script(path, '--check', '--output', output)
    assert result.returncode == 0, result.stderr
    assert f'Driver trace endpoint ready: {path}' in result.stdout
    assert list(tmp_path.iterdir()) == []
    assert process.poll() is None
    result = run_script(path, '--duration', .2, '--no-current', '--output', output)
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize('mode', ['pressure', 'pressure_both'])
def test_slow_and_disappearing_client_cannot_block_socket_sends_or_add_unrequested_queries(binary, mode):
    with tempfile.TemporaryDirectory(prefix='m36press_') as directory:
        result = subprocess.run([str(binary), directory+'/driver.sock', mode],
                                capture_output=True, text=True, timeout=4)
    assert result.returncode == 0, result.stderr
    assert 'PASS' in result.stdout


def test_end_to_end_units_raw_target_saved_before_rewrite_and_faults_explicit(endpoint, tmp_path):
    path, process = endpoint
    output = tmp_path/'record.csv'
    result = run_script(path, '--duration', .45, '--output', output)
    assert result.returncode == 0, result.stderr
    assert process.poll() is None  # Stopping recording must not stop the driver.
    with output.open() as file:
        rows = list(csv.DictReader(file))
    assert len(rows) >= 10
    assert all(int(r['motor_id']) == 36 and int(r['can_index']) == 2 for r in rows)
    assert all(float(r['ros_target_motor_deg']) == pytest.approx(180.-.1*180./math.pi) for r in rows)
    assert any(r['feedback_valid'] == 'False' and math.isnan(float(r['feedback_motor_deg']))
               and math.isfinite(float(r['driver_feedback_motor_deg'])) for r in rows)
    assert any(r['send_attempted'] == 'True' and r['send_result'] == '3' for r in rows)
    assert any(r['send_attempted'] == 'False' and math.isnan(float(r['sent_target_motor_deg'])) for r in rows)
    assert any(r['safety_ok'] == 'False' for r in rows)
    assert all(r['current_attempted'] == 'True' and r['version'] == '2' for r in rows)
    assert all(r['velocity_attempted'] == 'False' for r in rows)
    assert any(r['current_valid'] == 'True' and float(r['current_q']) == -123.5 for r in rows)
    assert any(r['current_valid'] == 'True' and float(r['current_q']) == 0. for r in rows)
    assert any(r['current_read_result'] == '5' and r['current_valid'] == 'False'
               and math.isnan(float(r['current_q'])) for r in rows)
    assert any(r['current_read_result'] == '0' and r['current_valid'] == 'False'
               and math.isnan(float(r['current_q'])) for r in rows)
    for row in rows:
        assert int(row['read_end_mono_ns']) <= int(row['current_read_begin_mono_ns'])
        assert int(row['current_read_begin_mono_ns']) <= int(row['current_read_end_mono_ns'])
        assert int(row['current_read_end_mono_ns']) <= int(row['shm_read_mono_ns'])
        if row['send_attempted'] != 'True':
            continue
        assert float(row['sent_target_motor_deg']) == pytest.approx(float(row['candidate_target_deg']), abs=1e-5)
        assert int(row['loop_mono_ns']) <= int(row['read_end_mono_ns']) <= int(row['shm_read_mono_ns'])
        assert int(row['shm_read_mono_ns']) <= int(row['send_begin_mono_ns']) <= int(row['send_end_mono_ns'])
    summary = json.loads(output.with_suffix('.json').read_text())
    assert summary['samples'] == len(rows) and summary['sequence_gaps'] == 0
    assert summary['last_observed_driver_drops'] == 0
    assert summary['current_attempts'] == len(rows)
    assert summary['current_api_failures'] > 0
    assert summary['current_invalid_samples'] > summary['current_api_failures']
    assert summary['current_query_timeout_parameter_ms'] == 2


@pytest.mark.parametrize('extra_args', [(), ('--no-current',)])
def test_optional_velocity_records_rpm_and_query_times(endpoint, tmp_path, extra_args):
    path, process = endpoint
    output = tmp_path/'velocity.csv'
    result = run_script(path, '--velocity', '--duration', .35, '--output', output, *extra_args)
    assert result.returncode == 0, result.stderr
    assert process.poll() is None
    with output.open() as file:
        rows = list(csv.DictReader(file))
    assert rows and all(r['version'] == '3' and r['velocity_attempted'] == 'True' for r in rows)
    assert any(r['velocity_valid'] == 'True' and float(r['velocity_rpm']) == -2.25 for r in rows)
    assert any(r['velocity_valid'] == 'True' and float(r['velocity_rpm']) == 0. for r in rows)
    for result_code in ('0', '5'):
        assert any(r['velocity_valid'] == 'False' and r['velocity_read_result'] == result_code
                   and math.isnan(float(r['velocity_rpm'])) for r in rows)
    for row in rows:
        assert (int(row['read_end_mono_ns']) <= int(row['velocity_read_begin_mono_ns'])
                <= int(row['velocity_read_end_mono_ns']) <= int(row['shm_read_mono_ns']))
        if extra_args:
            assert row['current_attempted'] == 'False'
        else:
            assert row['current_attempted'] == 'True'
            assert int(row['velocity_read_end_mono_ns']) <= int(row['current_read_begin_mono_ns'])
    summary = json.loads(output.with_suffix('.json').read_text())
    assert summary['velocity_requested'] and summary['velocity_attempts'] == len(rows)
    assert 0 < summary['velocity_api_failures'] < len(rows)


@pytest.mark.parametrize('motors', [(36,), (34, 36)])
def test_second_recorder_is_rejected_and_external_stop_leaves_driver_alive(endpoint, tmp_path, motors):
    path, driver_process = endpoint
    output = tmp_path/'first.csv'
    first = subprocess.Popen(['/usr/bin/python3', str(SCRIPT), '--socket', str(path),
                              '--duration', '0', '--output', str(output), '--motors', *map(str, motors)],
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        assert first.stdout.readline().startswith('Recording motor')
        second = run_script(path, '--duration', .1, '--output', tmp_path/'second.csv')
        assert second.returncode == 1 and 'Another recorder' in second.stderr
        # The rejected recorder must not turn off the first recorder.
        assert first.poll() is None
        stop = run_script(path, '--stop')
        assert stop.returncode == 0, stop.stderr
        first.communicate(timeout=3)
        assert first.returncode == 0
        assert driver_process.poll() is None
    finally:
        if first.poll() is None:
            first.kill()
            first.communicate()


def test_heartbeat_expiry_recovers_and_stale_owner_cannot_stop_new_owner(endpoint):
    path, _ = endpoint
    old = record.Client(path)
    new = record.Client(path)
    try:
        old.request('STARTI', b'OK')
        time.sleep(3.2)
        new.request('STARTI', b'OK')
        while True:
            try:
                old.receive()
            except socket.timeout:
                break
        old.request('STOP', b'STOPPED')  # Closing an expired recorder must not stop its replacement.
        packet = new.receive()
        assert len(packet) == record.WIRE.size
        new.request('STOP', b'STOPPED')
    finally:
        old.close()
        new.close()


@pytest.mark.parametrize('motors', [(36,), (34, 36)])
def test_ctrl_c_stops_only_recorder_and_can_record_again(endpoint, tmp_path, motors):
    path, driver_process = endpoint
    output = tmp_path/'interrupt.csv'
    process = subprocess.Popen(['/usr/bin/python3', str(SCRIPT), '--socket', str(path),
                                '--duration', '0', '--output', str(output), '--motors', *map(str, motors)],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        assert process.stdout.readline().startswith('Recording motor')
        time.sleep(.12)
        process.send_signal(signal.SIGINT)
        process.communicate(timeout=3)
        assert process.returncode == 0
        assert driver_process.poll() is None
        assert json.loads(output.with_suffix('.json').read_text())['stop_reason'] == 'keyboard interrupt'
        again = run_script(path, '--duration', .15, '--output', tmp_path/'again.csv', motors=motors)
        assert again.returncode == 0, again.stderr
    finally:
        if process.poll() is None:
            process.kill()
            process.communicate()


def test_stop_disables_packets_without_stopping_feedback_or_driver(endpoint):
    path, process = endpoint
    client = record.Client(path)
    try:
        client.request('START', b'OK')
        before = record.decode_sample(client.receive())
        client.request('STOP', b'STOPPED')
        with pytest.raises(socket.timeout):
            client.receive()
        assert process.poll() is None
        client.request('START', b'OK')
        after = record.decode_sample(client.receive())
        assert after['sequence'] > before['sequence'] + 1
        client.request('STOP', b'STOPPED')
    finally:
        client.close()


def test_decoder_and_cli_reject_invalid_inputs(tmp_path):
    with pytest.raises(ValueError):
        record.decode_sample(b'invalid')
    packet = record.WIRE.pack(*([0]*8 + [35, 2, 0, 0] + [7, 2] + [0.]*5 + [0, 0, 0, 0, 0.]))
    with pytest.raises(ValueError):
        record.decode_sample(packet)
    result = subprocess.run(['/usr/bin/python3', str(SCRIPT), '--duration', 'nan'],
                            capture_output=True, text=True)
    assert result.returncode == 2
    unsafe = tmp_path/'unsafe'
    unsafe.mkdir(mode=0o755)
    unsafe.chmod(0o755)
    with pytest.raises(RuntimeError):
        record.private_directory(unsafe)


def test_position_only_option_disables_current_queries_and_preserves_legacy_wire(endpoint, tmp_path):
    path, process = endpoint
    output = tmp_path/'positions.csv'
    result = run_script(path, '--duration', .2, '--no-current', '--output', output)
    assert result.returncode == 0, result.stderr
    with output.open() as file:
        rows = list(csv.DictReader(file))
    assert rows and all(r['version'] == '1' for r in rows)
    assert all(r['current_attempted'] == 'False' and r['current_valid'] == 'False' for r in rows)
    assert all(math.isnan(float(r['current_q'])) and r['current_read_duration_ms'] == '' for r in rows)
    summary = json.loads(output.with_suffix('.json').read_text())
    assert not summary['current_requested'] and summary['current_attempts'] == 0
    assert process.poll() is None


def test_legacy_packet_decoder_keeps_missing_current_explicit():
    packet = record.WIRE_V1.pack(*([0]*8 + [36, 2, 0, 0] + [7, 1] + [0.]*5))
    sample = record.decode_sample(packet)
    assert sample['version'] == 1 and not sample['current_attempted']
    assert not sample['current_valid'] and math.isnan(sample['current_q'])


def test_default_records_both_with_common_clock_and_independent_feedback_current_send_state(endpoint, tmp_path):
    path, driver = endpoint
    output = tmp_path/'both.csv'
    result = run_script(path, '--duration', .45, '--output', output, motors=None)
    assert result.returncode == 0, result.stderr
    assert 'Recording motors 34, 36' in result.stdout
    with output.open() as file:
        rows = list(csv.DictReader(file))
    groups = {motor: [row for row in rows if int(row['motor_id']) == motor] for motor in (34, 36)}
    assert all(len(group) >= 10 for group in groups.values())
    assert set(row['motor_id'] for row in rows) == {'34', '36'}
    assert all(float(row['ros_target_motor_deg']) == pytest.approx(180.+.15*180./math.pi) for row in groups[34])
    assert all(float(row['ros_target_motor_deg']) == pytest.approx(180.-.1*180./math.pi) for row in groups[36])
    assert any(row['feedback_valid'] == 'False' and row['current_valid'] == 'True' for row in groups[34])
    assert any(row['current_valid'] == 'False' and row['feedback_valid'] == 'True' for row in groups[34])
    assert any(row['send_attempted'] == 'False' and row['current_valid'] == 'True' for row in groups[34])
    assert all(float(row['current_q']) == 321.25 for row in groups[34] if row['current_valid'] == 'True')
    indexed = {motor: {int(row['sequence']): row for row in group} for motor, group in groups.items()}
    paired = set(indexed[34]) & set(indexed[36])
    assert len(paired) >= 10
    for sequence in paired:
        left, right = indexed[34][sequence], indexed[36][sequence]
        assert left['loop_mono_ns'] == right['loop_mono_ns'] and left['unix_ns'] == right['unix_ns']
        assert left['time_ms'] == right['time_ms']
        assert left['read_end_mono_ns'] != right['read_end_mono_ns']
    summary = json.loads(output.with_suffix('.json').read_text())
    assert summary['motor_ids'] == [34, 36] and summary['sequence_gaps'] == 0
    assert summary['samples'] == len(rows)
    assert summary['control_cycles'] < summary['samples']
    for motor in (34, 36):
        state = summary['per_motor'][str(motor)]
        assert state['samples'] == len(groups[motor])
        assert state['sequence_gaps'] == 0 and 30 < state['observed_rate_hz'] < 65
        assert state['current_attempts'] == state['samples'] and state['current_api_failures'] > 0
    assert 30 < summary['observed_rate_hz'] < 65  # Two rows per cycle must not double the rate.
    assert driver.poll() is None


@pytest.mark.parametrize('motors', [(34,), (34, 36)])
def test_selected_motors_without_current_do_not_issue_current_queries(endpoint, tmp_path, motors):
    path, _ = endpoint
    output = tmp_path/'positions.csv'
    result = run_script(path, '--duration', .2, '--no-current', '--output', output, motors=motors)
    assert result.returncode == 0, result.stderr
    with output.open() as file:
        rows = list(csv.DictReader(file))
    assert set(int(row['motor_id']) for row in rows) == set(motors)
    assert all(row['current_attempted'] == 'False' and row['version'] == '1' for row in rows)


def test_motor34_only_records_current_without_motor36_rows(endpoint, tmp_path):
    path, _ = endpoint
    output = tmp_path/'motor34.csv'
    result = run_script(path, '--duration', .2, '--output', output, motors=(34,))
    assert result.returncode == 0, result.stderr
    with output.open() as file:
        rows = list(csv.DictReader(file))
    assert rows and all(row['motor_id'] == '34' for row in rows)
    assert all(row['current_attempted'] == 'True' for row in rows)


@pytest.mark.parametrize('endpoint', ['missing34'], indirect=True)
def test_unavailable_motor_rejects_start_without_breaking_single_motor_recording(endpoint, tmp_path):
    path, _ = endpoint
    result = run_script(path, '--duration', .1, '--output', tmp_path/'missing.csv', motors=None)
    assert result.returncode == 1 and 'missing or duplicated' in result.stderr
    single = run_script(path, '--duration', .15, '--output', tmp_path/'motor36.csv')
    assert single.returncode == 0, single.stderr
