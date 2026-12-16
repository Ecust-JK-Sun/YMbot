"""Own only this run's child processes, locks and logs; never manage the master service."""

from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import re
import resource
import signal
import stat
import subprocess
import tempfile
import time

from .pipeline_config import commands, verify_binaries


CORE = ('zero', 'gravity', 'acquirer', 'publisher')


class PipelineRuntime:
    def __init__(self, config, command_map=None, popen=subprocess.Popen, clock=time.monotonic):
        self.config = config
        self.identities = verify_binaries(config)
        self.commands = command_map if command_map is not None else commands(config)
        self.popen, self.clock = popen, clock
        self.children, self.logs = {}, {}
        self.phase, self.message = 'checking_existing', '检查已有链路'
        self.error = ''
        self.lock_fd = None
        self.stop_deadline = None
        self.stop_level = 0
        self.closed = False
        self.log_error = ''
        self.started = clock()
        self.next_probe = 0.
        self.last_recorded = None
        self.session_dir = None
        try:
            self.acquire_lock()
            self.check_socket_available()
            data_directories = [config['software_zero']['output_dir']]
            if config['monitor']['enabled']:
                data_directories.append(config['monitor']['output_dir'])
            for directory in data_directories:
                path = Path(directory)
                path.mkdir(parents=True, exist_ok=True)
                with tempfile.TemporaryFile(dir=path, prefix='.write_check_'):
                    pass
            root = Path(config['output_dir'])
            root.mkdir(parents=True, exist_ok=True)
            self.session_dir = root/('session_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+f'_{os.getpid()}')
            self.session_dir.mkdir()
            record = dict(schema_version=1, manager_pid=os.getpid(), uid=os.getuid(),
                          ros_domain_id=os.environ.get('ROS_DOMAIN_ID', '0'),
                          configuration=config, commands=self.commands, binaries=self.identities)
            with (self.session_dir/'manifest.json').open('x', encoding='utf-8') as stream:
                json.dump(record, stream, ensure_ascii=False, indent=2, allow_nan=False)
            self.record()
        except Exception:
            self.release_lock()
            raise

    def acquire_lock(self):
        directory = Path(self.config['runtime_dir'])
        directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        details = directory.stat()
        if details.st_uid != os.getuid() or details.st_mode & 0o022:
            raise RuntimeError('runtime_dir must be owned by this user and not writable by other users')
        path = directory/f'master_{self.config["master"]}.lock'
        self.lock_fd = os.open(path, os.O_CREAT | os.O_RDWR | os.O_CLOEXEC | os.O_NOFOLLOW, 0o600)
        details = os.fstat(self.lock_fd)
        if not stat.S_ISREG(details.st_mode) or details.st_uid != os.getuid():
            raise RuntimeError('invalid pipeline lock ownership/type')
        try:
            fcntl.flock(self.lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('同一主站已有统一管理器运行；不会接管或停止它') from exc
        os.ftruncate(self.lock_fd, 0)
        os.write(self.lock_fd, json.dumps(dict(pid=os.getpid(), master=self.config['master'])).encode())

    def release_lock(self):
        if self.lock_fd is not None:
            os.close(self.lock_fd)
            self.lock_fd = None  # Keep the inode: unlinking a live lock breaks exclusion.

    def check_socket_available(self):
        path = Path(self.config['socket_path'])
        try:
            details = path.lstat()
            if not stat.S_ISSOCK(details.st_mode) or details.st_uid != os.getuid():
                raise RuntimeError('IPC path is a foreign socket or non-socket; refusing to replace it')
        except FileNotFoundError:
            pass
        try:
            fd = os.open(str(path)+'.lock', os.O_RDONLY | os.O_CLOEXEC | os.O_NOFOLLOW | os.O_NONBLOCK)
        except FileNotFoundError:
            return
        try:
            details = os.fstat(fd)
            if details.st_uid != os.getuid() or not stat.S_ISREG(details.st_mode):
                raise RuntimeError('IPC lock belongs to another user')
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError('已有 PDO 转发占用 IPC；请通过原入口停止，不会自动接管') from exc
        finally:
            os.close(fd)

    def start(self, name):
        if name in self.children:
            raise RuntimeError('refusing duplicate child: '+name)
        log = (self.session_dir/(name+'.log')).open('xb')
        environment = os.environ.copy()
        environment['FASTDDS_BUILTIN_TRANSPORTS'] = 'UDPv4'
        environment['ROS_LOG_DIR'] = str(self.session_dir/'ros')
        try:
            child = self.popen(self.commands[name], stdin=subprocess.DEVNULL, stdout=log,
                               stderr=subprocess.STDOUT, cwd=self.config['workspace_root'],
                               env=environment, start_new_session=True)
        except Exception:
            log.close()
            raise
        self.children[name], self.logs[name] = child, log
        self.record()

    def begin(self):
        if self.config['monitor']['enabled']:
            self.start('monitor')
        self.phase, self.message = 'waiting_master', '等待手动启动 IgH 主站并发现从站'
        self.record()

    def hardware_ready(self):
        c = self.config
        device = Path(f'/dev/EtherCAT{c["master"]}')
        if not device.exists():
            return 'waiting_master', '等待 '+str(device)+'；请手动启动主站'
        if not os.access(device, os.R_OK | os.W_OK):
            return 'waiting_permissions', '当前用户无 EtherCAT 设备读写权限；先执行 README 的一次性权限配置'
        rt_limit = resource.getrlimit(resource.RLIMIT_RTPRIO)[0]
        if os.geteuid() != 0 and c['rt_priority'] and rt_limit != resource.RLIM_INFINITY and rt_limit < c['rt_priority']:
            return 'waiting_permissions', '实时调度额度不足；配置 rtprio 后重新登录并重启本入口'
        memory_limit = resource.getrlimit(resource.RLIMIT_MEMLOCK)[0]
        if c['lock_memory'] and memory_limit != resource.RLIM_INFINITY and memory_limit < 64*1024*1024:
            return 'waiting_permissions', '锁内存额度不足 64 MiB；配置 memlock 后重新登录并重启本入口'
        result = subprocess.run([c['ethercat_command'], 'slaves', '-m', str(c['master']),
                                 '-p', str(c['position'])], capture_output=True, text=True, timeout=1.)
        if result.returncode or not re.search(r'^\s*\d+\s', result.stdout, re.MULTILINE):
            return 'waiting_master', '等待主站发现从站；'+(result.stderr.strip() or result.stdout.strip())[:200]
        return None

    def tick(self):
        if self.closed:
            return
        now = self.clock()
        if self.log_error and not self.error:
            self.fault('会话日志写入失败：'+self.log_error)
        if self.error:
            self.progress_stop()
            return
        for name, child in self.children.items():
            code = child.poll()
            if name != 'monitor' and code is not None:
                self.fault(f'{name} 已退出（code={code}），日志：{self.session_dir/(name+".log")}')
                return
        if self.phase in ('waiting_master', 'waiting_permissions') and now >= self.next_probe:
            self.next_probe = now+1.
            wait = self.config['master_wait_timeout_sec']
            if wait and now-self.started > wait:
                self.fault('等待主站超时；没有自动启动或重启主站')
                return
            try:
                waiting = self.hardware_ready()
            except (OSError, subprocess.TimeoutExpired) as exc:
                waiting = ('waiting_master', '主站只读检查未完成：'+str(exc))
            if waiting:
                self.phase, self.message = waiting
            else:
                self.check_socket_available()
                self.start('publisher')
                self.phase, self.message = 'starting_bridge', '等待本次转发进程创建 IPC'
                self.bridge_started = now
        elif self.phase == 'starting_bridge':
            path = Path(self.config['socket_path'])
            if path.exists() and stat.S_ISSOCK(path.lstat().st_mode):
                self.start('gravity')
                self.start('zero')
                self.start('acquirer')
                self.phase, self.message = 'running', '进程已启动，等待有效力数据、TF 和软件置零'
            elif now-self.bridge_started > self.config['bridge_start_timeout_sec']:
                self.fault('转发启动超时；检查 publisher.log 与 IPC 权限')
        self.record()

    def signal_children(self, names, number):
        for name in names:
            child = self.children.get(name)
            if child is not None and child.poll() is None:
                try:
                    os.killpg(child.pid, number)
                except ProcessLookupError:
                    pass

    def fault(self, message):
        if self.error:
            return
        self.error = self.message = message
        self.phase = 'error'
        self.signal_children(CORE, signal.SIGINT)
        self.stop_deadline, self.stop_level = self.clock()+2., 0
        self.record()

    def progress_stop(self):
        if self.stop_deadline is None or self.clock() < self.stop_deadline:
            return
        self.stop_level += 1
        self.signal_children(CORE, signal.SIGTERM if self.stop_level == 1 else signal.SIGKILL)
        self.stop_deadline = self.clock()+2. if self.stop_level < 2 else None

    def describe(self):
        return dict(phase=self.phase, message=self.message, error=self.error,
                    session_dir=str(self.session_dir), manager_pid=os.getpid(), log_error=self.log_error,
                    master=self.config['master'], cycle_us=self.config['cycle_us'],
                    rate_hz=self.config['rate_hz'], ros_domain_id=os.environ.get('ROS_DOMAIN_ID', '0'),
                    children={name: dict(pid=p.pid, returncode=p.poll(),
                                         log=str(self.session_dir/(name+'.log')))
                              for name, p in self.children.items()})

    def record(self):
        if self.session_dir is None:
            return
        state = self.describe()
        key = json.dumps(state, sort_keys=True, ensure_ascii=False)
        if key == self.last_recorded:
            return
        state['recorded_at'] = datetime.now().astimezone().isoformat()
        try:
            with (self.session_dir/'events.jsonl').open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(state, ensure_ascii=False)+'\n')
            temporary = self.session_dir/'status.tmp'
            temporary.write_text(json.dumps(state, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
            temporary.replace(self.session_dir/'status.json')
            self.last_recorded = key
        except OSError as exc:
            self.log_error = str(exc)  # Logging failures must never prevent process cleanup.

    def close(self):
        if self.closed:
            return
        self.phase, self.message = 'stopping', '回收本次启动的传感器进程'
        self.record()
        # GUI needs time to drain its CSV queue. No global pkill or master-service commands.
        for names, grace in [(CORE, 3.), (('monitor',), 6.)]:
            for sig, timeout in [(signal.SIGINT, grace), (signal.SIGTERM, 1.), (signal.SIGKILL, 1.)]:
                self.signal_children(names, sig)
                end = time.monotonic()+timeout
                while any(n in self.children and self.children[n].poll() is None for n in names):
                    if time.monotonic() >= end:
                        break
                    time.sleep(.02)
        for log in self.logs.values():
            log.close()
        survivors = [name for name, child in self.children.items() if child.poll() is None]
        self.phase = 'stop_incomplete' if survivors else 'stopped'
        self.message = ('仍有未退出进程：'+', '.join(survivors) if survivors else
                        '本次传感器进程已结束；IgH 主站服务保持原状态')
        self.record()
        self.closed = True
        self.release_lock()
