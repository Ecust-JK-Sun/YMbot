"""Real child-process cleanup with synthetic sleepers; never opens EtherCAT."""

import copy
import fcntl
import hashlib
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

import pytest
import yaml

from kl6e_force_sensor.pipeline_config import commands, load_profile, verify_binaries
from kl6e_force_sensor.pipeline_runtime import CORE, PipelineRuntime


PROFILE = Path(__file__).parents[1]/'config/force_pipeline.yaml'


@pytest.fixture
def profile(tmp_path):
    data = yaml.safe_load(PROFILE.read_text())
    data.update(workspace_root=str(tmp_path), runtime_dir=str(tmp_path/'run'),
                output_dir=str(tmp_path/'sessions'), socket_path=str(tmp_path/'pdo.sock'))
    calibration = tmp_path/'calibration.yaml'; calibration.write_text('test: true\n')
    data['gravity']['calibration_file'] = str(calibration)
    data['monitor']['enabled'] = False
    for name in ('acquirer', 'publisher'):
        data[name+'_executable'] = str(Path(sys.executable).resolve())
        data[name+'_sha256'] = hashlib.sha256(Path(sys.executable).read_bytes()).hexdigest()
    path = tmp_path/'profile.yaml'; path.write_text(yaml.safe_dump(data))
    return load_profile(path)


def sleeper_commands():
    code = 'import time; time.sleep(60)'
    return {name: [sys.executable, '-c', code] for name in (*CORE, 'monitor')}


def until(predicate, timeout=3.):
    end = time.monotonic()+timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(.01)
    return predicate()


def test_profile_and_commands_keep_confirmed_cycle_filter_topics_and_model(profile, tmp_path):
    args = commands(profile, lambda package, name: '/fake path/'+name)
    assert args['acquirer'][args['acquirer'].index('--cycle-us')+1] == '20000'
    assert args['acquirer'][args['acquirer'].index('--dc-assign')+1] == '0x300'
    assert '--recovery-attempts' not in args['acquirer']
    assert 'lowpass_cutoff_hz:=5.0' in args['publisher']
    assert 'input_topic:=/kl6e/wrench' in args['gravity']
    assert 'require_bias_capture:=true' in args['gravity']
    assert 'base_output_topic:=/kl6e/wrench_compensated_base' in args['gravity']
    assert 'fit_variant:=document_fit' in args['gravity']
    assert 'performance_log_enabled:=true' in args['gravity']
    assert 'performance_log_each_sample:=true' in args['gravity']
    assert 'bias_output_dir:='+str(tmp_path/'ft_bias_updates') in args['gravity']
    assert args['monitor'][args['monitor'].index('--raw-topic')+1] == '/kl6e/wrench_raw'
    assert args['monitor'][args['monitor'].index('--filtered-topic')+1] == '/kl6e/wrench'
    assert args['monitor'][args['monitor'].index('--base-topic')+1] == '/kl6e/wrench_compensated_base'
    assert args['monitor'][args['monitor'].index('--calibration-file')+1] == profile['gravity']['calibration_file']
    assert args['monitor'][args['monitor'].index('--fit-variant')+1] == profile['gravity']['fit_variant']
    assert all(isinstance(argument, str) for command in args.values() for argument in command)
    invalid = copy.deepcopy(profile); invalid['rate_hz'] = 100.
    p = tmp_path/'invalid.yaml'; p.write_text(yaml.safe_dump(invalid))
    with pytest.raises(ValueError, match='cannot exceed'):
        load_profile(p)
    invalid = copy.deepcopy(profile); invalid['topics']['zeroed'] = invalid['topics']['compensated']
    p.write_text(yaml.safe_dump(invalid))
    with pytest.raises(ValueError, match='distinct'):
        load_profile(p)


def test_current_profile_uses_new_calibration_and_actual_urdf_mount():
    import numpy as np
    import xml.etree.ElementTree as ET
    from scipy.spatial.transform import Rotation
    from ft_sensor_calibration.gravity_model import load_model

    settings = load_profile(PROFILE)
    assert 'gravity_document_fit_20261112_163023_586642' in settings['gravity']['calibration_file']
    model = load_model(settings['gravity']['calibration_file'], settings['gravity']['fit_variant'])
    assert model.sensor_frame == 'sensor_frame' and model.base_frame == 'base_link'
    urdf = Path(settings['workspace_root'])/'src/control/ymbot_d_description/urdf/ymbot_d.urdf'
    joint = ET.parse(urdf).getroot().find("joint[@name='sensor_frame_joint']")
    rpy = [float(v) for v in joint.find('origin').get('rpy').split()]
    mount = Rotation.from_quat(settings['gravity']['expected_mount_quaternion_xyzw']).as_matrix()
    np.testing.assert_allclose(mount, Rotation.from_euler('xyz', rpy).as_matrix(), atol=1e-12)
    assert not np.allclose(mount, model.axis_rotation)


def test_binary_mismatch_is_rejected_before_lock_or_children(profile):
    profile['acquirer_sha256'] = '0'*64
    with pytest.raises(ValueError, match='stable version'):
        PipelineRuntime(profile, sleeper_commands())
    assert not Path(profile['runtime_dir']).exists()


def test_singleton_lock_is_kept_and_can_be_reused_after_owner_exits(profile):
    # A disabled monitor must not require or acquire its output directory.
    Path(profile['monitor']['output_dir']).write_text('unused monitor destination')
    first = PipelineRuntime(profile, sleeper_commands())
    try:
        with pytest.raises(RuntimeError, match='统一管理器'):
            PipelineRuntime(profile, sleeper_commands())
    finally:
        first.close()
    assert (Path(profile['runtime_dir'])/'master_0.lock').exists()
    third = PipelineRuntime(profile, sleeper_commands()); third.close()


def test_existing_bridge_lock_and_unrelated_files_are_never_removed(profile):
    path = Path(profile['socket_path'])
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM); sock.bind(str(path))
    lock = open(str(path)+'.lock', 'w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    try:
        with pytest.raises(RuntimeError, match='已有 PDO 转发'):
            PipelineRuntime(profile, sleeper_commands())
        assert path.exists()
    finally:
        lock.close(); sock.close(); path.unlink(); Path(str(path)+'.lock').unlink()
    path.write_text('keep this file')
    with pytest.raises(RuntimeError, match='non-socket'):
        PipelineRuntime(profile, sleeper_commands())
    assert path.read_text() == 'keep this file'


def test_shutdown_only_signals_owned_children_and_preserves_records(profile):
    unrelated = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'], start_new_session=True)
    runtime = PipelineRuntime(profile, sleeper_commands())
    try:
        for name in (*CORE, 'monitor'):
            runtime.start(name)
        pids = {name: child.pid for name, child in runtime.children.items()}
        assert len(set(pids.values())) == 5
        runtime.close()
        assert all(p.poll() is not None for p in runtime.children.values())
        assert unrelated.poll() is None
        manifest = json.loads((runtime.session_dir/'manifest.json').read_text())
        assert manifest['binaries']['acquirer']['sha256'] == profile['acquirer_sha256']
        assert json.loads((runtime.session_dir/'status.json').read_text())['phase'] == 'stopped'
    finally:
        runtime.close(); unrelated.terminate(); unrelated.wait(timeout=3.)


def test_master_wait_spawns_no_acquirer_then_bridge_socket_gates_core_start(profile, monkeypatch):
    args = sleeper_commands()
    code = ('import socket,time; s=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM); '
            f's.bind({profile["socket_path"]!r}); time.sleep(60)')
    args['publisher'] = [sys.executable, '-c', code]
    runtime = PipelineRuntime(profile, args)
    try:
        monkeypatch.setattr(runtime, 'hardware_ready', lambda: ('waiting_master', 'fake waiting'))
        runtime.begin(); runtime.tick()
        assert runtime.phase == 'waiting_master' and not runtime.children
        monkeypatch.setattr(runtime, 'hardware_ready', lambda: None)
        runtime.next_probe = 0; runtime.tick()
        assert set(runtime.children) == {'publisher'}
        assert until(lambda: Path(profile['socket_path']).exists())
        runtime.tick()
        assert runtime.phase == 'running' and set(runtime.children) == set(CORE)
    finally:
        runtime.close()


def test_core_failure_does_not_stop_monitor_or_restart_any_process(profile):
    runtime = PipelineRuntime(profile, sleeper_commands())
    try:
        for name in (*CORE, 'monitor'):
            runtime.start(name)
        original = {k: p.pid for k, p in runtime.children.items()}
        runtime.phase = 'running'
        runtime.children['publisher'].terminate(); runtime.children['publisher'].wait(timeout=3.)
        runtime.tick()
        assert runtime.phase == 'error'
        assert runtime.children['monitor'].poll() is None
        assert until(lambda: all(runtime.children[n].poll() is not None for n in CORE))
        runtime.tick()
        assert {k: p.pid for k, p in runtime.children.items()} == original
    finally:
        runtime.close()


def test_disk_failure_cannot_prevent_owned_process_cleanup(profile, monkeypatch):
    runtime = PipelineRuntime(profile, sleeper_commands())
    runtime.start('acquirer')
    original = Path.open

    def fail(path, *args, **kwargs):
        if path.name == 'events.jsonl':
            raise OSError('synthetic full disk')
        return original(path, *args, **kwargs)

    monkeypatch.setattr(Path, 'open', fail)
    runtime.phase = 'running'; runtime.record()
    assert runtime.log_error
    runtime.tick(); assert runtime.phase == 'error'
    runtime.close()
    assert runtime.children['acquirer'].poll() is not None and runtime.lock_fd is None
