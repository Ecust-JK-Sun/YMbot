"""Validated, explicit process commands; this module never starts hardware."""

import copy
import hashlib
import math
import os
from pathlib import Path

import yaml


def executable(package, name):
    from ament_index_python.packages import get_package_prefix
    return str(Path(get_package_prefix(package))/'lib'/package/name)


def load_profile(path, enable_monitor=None):
    with Path(path).expanduser().open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError('force pipeline config must be a YAML mapping')
    config = copy.deepcopy(config)
    root = Path(config['workspace_root']).expanduser().resolve()
    if not root.is_dir():
        raise ValueError('workspace_root must exist')
    config['workspace_root'] = str(root)
    for name in ('master', 'position', 'cycle_us', 'rt_priority', 'dc_assign'):
        if type(config[name]) is not int:
            raise ValueError(name+' must be an integer')
    if not (0 <= config['master'] <= 65535 and 0 <= config['position'] <= 65535 and
            1 <= config['cycle_us'] <= 1000000 and 0 <= config['rt_priority'] <= 99 and
            0 <= config['dc_assign'] <= 65535):
        raise ValueError('invalid master/position/cycle/DC/priority')
    for name in ('rate_hz', 'startup_timeout_sec', 'bridge_start_timeout_sec', 'data_timeout_sec'):
        value = float(config[name])
        if not math.isfinite(value) or value <= 0:
            raise ValueError(name+' must be positive and finite')
        config[name] = value
    if config['rate_hz'] > 1e6/config['cycle_us']:
        raise ValueError('rate_hz cannot exceed bus frequency')
    wait = float(config['master_wait_timeout_sec'])
    if not math.isfinite(wait) or wait < 0:
        raise ValueError('master_wait_timeout_sec must be finite and nonnegative')
    config['master_wait_timeout_sec'] = wait
    for name in ('lock_memory',):
        if type(config[name]) is not bool:
            raise ValueError(name+' must be boolean')
    topics = config['topics']
    topics.setdefault('base', '/kl6e/wrench_compensated_base')
    if (set(topics) != {'raw', 'filtered', 'aligned', 'model', 'compensated', 'zeroed', 'base'} or
            any(not isinstance(v, str) or not v.startswith('/') for v in topics.values()) or
            len(set(topics.values())) != len(topics)):
        raise ValueError('seven distinct absolute wrench topics are required')
    if not str(config['frame_id']).strip():
        raise ValueError('frame_id must not be empty')
    socket = str(config['socket_path'])
    if not socket.startswith('/') or len(os.fsencode(socket)) >= 108:
        raise ValueError('socket_path must be a short absolute Unix socket path')
    config['socket_path'] = socket
    runtime = config['runtime_dir'] or str(
        Path(os.environ.get('XDG_RUNTIME_DIR', '/tmp')) /
        ('kl6e_force_sensor' if os.environ.get('XDG_RUNTIME_DIR') else f'kl6e_force_sensor_{os.getuid()}'))
    config['runtime_dir'] = str(Path(runtime).expanduser().resolve())

    def resolve(value):
        p = Path(value).expanduser()
        return str((p if p.is_absolute() else root/p).resolve())

    config['output_dir'] = resolve(config['output_dir'])
    config['gravity']['calibration_file'] = resolve(config['gravity']['calibration_file'])
    config['gravity']['bias_output_dir'] = resolve(config['gravity'].get('bias_output_dir', 'ft_bias_updates'))
    if not Path(config['gravity']['calibration_file']).is_file():
        raise ValueError('calibration file does not exist: '+config['gravity']['calibration_file'])
    config['software_zero']['output_dir'] = resolve(config['software_zero']['output_dir'])
    config['monitor']['output_dir'] = resolve(config['monitor']['output_dir'])
    if enable_monitor is not None:
        config['monitor']['enabled'] = enable_monitor
    for section, key in [('monitor', 'enabled'), ('software_zero', 'enabled_on_start'), ('lowpass', 'enabled')]:
        if type(config[section][key]) is not bool:
            raise ValueError(section+'.'+key+' must be boolean')
    for section, keys in [('lowpass', ('cutoff_hz', 'reset_gap_sec')),
                          ('software_zero', ('window_sec', 'max_gap_sec', 'force_std_max', 'torque_std_max')),
                          ('monitor', ('stale_sec',))]:
        for key in keys:
            value = float(config[section][key])
            if not math.isfinite(value) or value <= 0:
                raise ValueError(section+'.'+key+' must be positive and finite')
            config[section][key] = value
    zero = config['software_zero']
    if (not math.isfinite(zero['warmup_sec']) or zero['warmup_sec'] < 0 or
            type(zero['min_samples']) is not int or zero['min_samples'] < 2 or
            zero['max_gap_sec'] >= zero['window_sec']):
        raise ValueError('invalid software-zero window parameters')
    zero['warmup_sec'] = float(zero['warmup_sec'])
    quaternion = [float(v) for v in config['gravity']['expected_mount_quaternion_xyzw']]
    if len(quaternion) != 4 or not all(math.isfinite(v) for v in quaternion) or not math.isclose(
            sum(v*v for v in quaternion), 1., abs_tol=1e-6):
        raise ValueError('expected_mount_quaternion_xyzw must be a finite unit quaternion')
    config['gravity']['expected_mount_quaternion_xyzw'] = quaternion
    return config


def verify_binaries(config):
    identities = {}
    for name in ('acquirer', 'publisher'):
        path = Path(config[name+'_executable'])
        if not path.is_absolute() or not path.is_file() or not os.access(path, os.X_OK):
            raise ValueError(name+' executable must be an existing absolute executable path')
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        expected = config[name+'_sha256']
        if not expected or digest != expected:
            raise ValueError(name+' binary differs from the confirmed stable version; '
                             'review the program and update its SHA-256 in the profile explicitly')
        identities[name] = dict(path=str(path), target=str(path.resolve()), sha256=digest)
    return identities


def ros_arguments(parameters):
    result = ['--ros-args']
    for name, value in parameters.items():
        result.extend(['-p', name+':='+yaml.safe_dump(value, default_flow_style=True).removesuffix('...\n').strip()])
    return result


def commands(config, resolve_executable=executable):
    c, t = config, config['topics']
    bus = [c['acquirer_executable'], '--master', str(c['master']), '--position', str(c['position']),
           '--cycle-us', str(c['cycle_us']), '--rate', str(c['rate_hz']), '--dc-assign', hex(c['dc_assign']),
           '--rt-priority', str(c['rt_priority']), '--lock-memory', str(int(c['lock_memory'])),
           '--startup-timeout', str(c['startup_timeout_sec']), '--socket', c['socket_path']]
    lp = c['lowpass']
    publisher = [c['publisher_executable'], *ros_arguments(dict(
        socket_path=c['socket_path'], frame_id=c['frame_id'], wrench_topic=t['filtered'], raw_topic=t['raw'],
        lowpass_enabled=lp['enabled'], lowpass_cutoff_hz=lp['cutoff_hz'], lowpass_reset_gap_sec=lp['reset_gap_sec']))]
    gravity = [resolve_executable('ft_sensor_calibration', 'gravity_compensator'), *ros_arguments(dict(
        **c['gravity'], input_topic=t['filtered'], output_topic=t['compensated'],
        base_output_topic=t['base'], aligned_raw_topic=t['aligned'], prediction_topic=t['model']))]
    zero = [resolve_executable('ft_sensor_calibration', 'wrench_software_zero'), *ros_arguments(dict(
        **c['software_zero'], input_topic=t['compensated'], output_topic=t['zeroed'], expected_frame=c['frame_id']))]
    monitor = [resolve_executable('kl6e_force_sensor', 'kl6e_force_monitor'),
               '--raw-topic', t['raw'], '--aligned-topic', t['aligned'],
               '--compensated-topic', t['compensated'], '--zeroed-topic', t['zeroed'],
               '--filtered-topic', t['filtered'], '--base-topic', t['base'],
               '--output-dir', c['monitor']['output_dir'], '--stale-sec', str(c['monitor']['stale_sec']),
               '--calibration-file', c['gravity']['calibration_file'],
               '--fit-variant', c['gravity']['fit_variant']]
    return dict(acquirer=bus, publisher=publisher, gravity=gravity, zero=zero, monitor=monitor)
