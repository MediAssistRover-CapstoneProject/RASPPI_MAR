"""One foreground supervisor for MentorPi mapping; never sends a movement command.

prepare: hardware/SLAM only, commissioning flags are preserved.
run: stack plus worker; stationary mapping is allowed while the motion gate remains inhibited.
inspect: read-only configuration/process report. stop: verified supervisor SIGTERM.
"""
import argparse
import ctypes
import json
import os
from pathlib import Path
import select
import signal
import sqlite3
import subprocess
import sys
from tempfile import TemporaryDirectory
import threading
import time
from contextlib import ExitStack, contextmanager

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'pi'))


def say(message):
    print(time.strftime('%H:%M:%S'), message, flush=True)


def become_subreaper():
    """Reap ROS launch grandchildren instead of leaving zombies under Docker PID 1."""
    libc = ctypes.CDLL(None, use_errno=True)
    libc.prctl.argtypes = [ctypes.c_int, ctypes.c_ulong, ctypes.c_ulong,
                          ctypes.c_ulong, ctypes.c_ulong]
    libc.prctl.restype = ctypes.c_int
    if libc.prctl(36, 1, 0, 0, 0) != 0:  # PR_SET_CHILD_SUBREAPER
        raise OSError(ctypes.get_errno(), 'PR_SET_CHILD_SUBREAPER failed')


def proc(pid, base=Path('/proc')):
    try:
        path = base / str(pid)
        fields = (path / 'stat').read_text().rsplit(')', 1)[1].split()
        if fields[0] == 'Z':
            return None
        argv = [os.fsdecode(a) for a in (path / 'cmdline').read_bytes().split(b'\0') if a]
        return {'pid': int(pid), 'ppid': int(fields[1]), 'ticks': fields[19], 'argv': argv}
    except (OSError, ValueError, IndexError):
        return None


def processes():
    return {int(p.name): info for p in Path('/proc').iterdir()
            if p.name.isdigit() and (info := proc(int(p.name))) is not None}


def vendor_bringup(info):
    a = info['argv']
    return any(Path(a[i]).name == 'ros2' and a[i+1:i+4] == ['launch', 'bringup', 'bringup.launch.py']
               for i in range(max(0, len(a) - 3)))


def conflict(info):
    a = info['argv']
    if any(Path(x).name=='voice_audio.py' for x in a) and any(x in a for x in ('chat','chat-daemon')):return True
    if any(x in a for x in ('mediassist.worker_cli', 'mediassist.safety_node', 'mediassist.cli', 'mediassist.camera_stream','mediassist.vendor_camera','mediassist.slam_session','mediassist.localization_node','mediassist.media_bridge')):
        return True
    if any(Path(x).name in ('us100_dual_ros2.py', 'manual_mapping.py', 'mediassist_demo_slam.launch.py',
                            'mediassist_demo_navigation.launch.py','mediassist_nav2_nodes.launch.py', 'slam.launch.py', 'navigation.launch.py') for x in a):
        return True
    return False


def hardware_process(info):
    executables = {'ascamera_node', 'web_video_server', 'oradar_scan', 'sclidar',
                   'ldlidar_stl_ros2_node', 'ydlidar_ros2_driver_node', 'ros_robot_controller'}
    return any(Path(arg).name in executables for arg in info['argv'][:2])


def descendants(root, table):
    selected = {root['pid']: root}
    changed = True
    while changed:
        changed = False
        for pid, info in table.items():
            if pid not in selected and info['ppid'] in selected:
                selected[pid] = info
                changed = True
    return list(selected.values())


def still_same(info, allow_exec=False):
    current = proc(info['pid'])
    return (current is not None and current['ticks'] == info['ticks']
            and (allow_exec or current['argv'] == info['argv']))


def send_verified(info, sig, allow_exec=False):
    if info['pid'] <= 1 or info['pid'] == os.getpid():
        raise RuntimeError('Refusing to signal PID 1/self')
    if still_same(info, allow_exec):
        try:
            os.kill(info['pid'], sig)
        except ProcessLookupError:
            pass


def terminate_tree(root, grace=8., remembered=()):
    # Snapshot descendants BEFORE signaling parent, and verify start ticks again
    # for every signal. Never run the vendor kill-all shell script.
    table = processes()
    current = table.get(root['pid'])
    tree = descendants(current, table) if current and current['ticks'] == root['ticks'] else []
    owned = {(p['pid'], p['ticks']): p for p in [*remembered, *tree]}

    def survivors():
        # A verified child may exec or fork during shutdown. Track descendants
        # while lineage is still visible; a reused PID never qualifies.
        table = processes()
        for p in list(owned.values()):
            current = table.get(p['pid'])
            if current and current['ticks'] == p['ticks']:
                for child in descendants(current, table):
                    owned[(child['pid'], child['ticks'])] = child
        return [p for p in owned.values() if still_same(p, allow_exec=True)]

    send_verified(root, signal.SIGINT, allow_exec=True)
    deadline = time.monotonic() + grace
    while time.monotonic() < deadline and survivors():
        time.sleep(.1)
    for p in reversed(survivors()):
        send_verified(p, signal.SIGTERM, allow_exec=True)
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline and survivors():
        time.sleep(.1)
    for p in reversed(survivors()):
        send_verified(p, signal.SIGKILL, allow_exec=True)
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline and survivors():
        time.sleep(.1)
    remaining = survivors()
    if remaining:
        raise RuntimeError('Processes did not stop: ' + ','.join(str(p['pid']) for p in remaining))


def stop_leftover(pid):
    """Stop one explicitly selected leftover component, never a global ROS kill."""
    if pid <= 1 or pid == os.getpid():
        raise RuntimeError('Refusing to stop PID 1/self')
    info = proc(pid)
    if info is None:
        say('PID_ALREADY_STOPPED: ' + str(pid)); return
    if not conflict(info):
        raise RuntimeError('PID_NOT_ROBOT_COMPONENT: ' + str(pid))
    # Only exact project scripts or known Hiwonder launch commands qualify.
    project = str(ROOT)
    if not any(project in arg for arg in info['argv']):
        vendor = Path('/home/ubuntu/ros2_ws/src')
        absolute_launch = any(str(vendor / package / 'launch' / (package + '.launch.py')) in info['argv']
                              for package in ('slam', 'navigation'))
        argv = info['argv']
        package_launch = any(Path(argv[i]).name == 'ros2' and argv[i+1:i+4] in
                             (['launch', 'slam', 'slam.launch.py'], ['launch', 'navigation', 'navigation.launch.py'])
                             for i in range(max(0, len(argv)-3)))
        if not absolute_launch and not package_launch:
            raise RuntimeError('PID_OUTSIDE_PROJECT: inspect its command before stopping it')
    say('STOP_LEFTOVER PID=' + str(pid))
    terminate_tree(info, grace=5.)
    say('LEFTOVER_STOPPED: ' + str(pid))


def validate_mode(mode, cfg, hardware, runtime_mode='mapping'):
    if mode == 'run':
        if runtime_mode == 'navigation':
            if cfg['mapping']['enabled']:raise RuntimeError('MAPPING_MUST_BE_DISABLED_FOR_NAVIGATION')
            localization_only=cfg.get('navigation_runtime',{}).get('localization_only',False)
            if not hardware.get('map_asset_sha256') or not hardware.get('endpoints') and not localization_only and not cfg.get('navigation_session'):raise RuntimeError('INSTALL_BE_MAP_AND_ENDPOINTS_FIRST')
            if not cfg.get('localization',{}).get('enabled'):raise RuntimeError('CONFIGURE_LOCALIZATION_FIRST')
            if not localization_only and not all(hardware['motion'][k] for k in ('commissioned','cart_footprint_validated','watchdog_validated')):
                raise RuntimeError('MOTION_NOT_COMMISSIONED')
            return
        # MQTT, speech and stationary map preview can run with motion inhibited.
        # Mapping control and the local gate still require all commissioning flags.
        if not cfg['mapping']['enabled']:
            raise RuntimeError('MAPPING_DISABLED: configure_mapping.py --enable-mapping first')
        if cfg['mapping']['launch_argv']:
            raise RuntimeError('SLAM_DOUBLE_LAUNCH: supervisor owns SLAM; set mapping.launch_argv=[]')
        if cfg['mapping']['control_source'] not in ('mqtt','gamepad','auto'):
            raise RuntimeError('MAPPING_CONTROL_MUST_BE_MQTT_GAMEPAD_OR_AUTO')


def check_journals(cfg):
    for key, table, states in (
        ('legacy_state_path', 'jobs', ('ACCEPTED', 'RUNNING', 'RECOVERY_REQUIRED')),
    ):
        path = Path(cfg[key])
        if path.exists():
            db = sqlite3.connect(path.as_uri() + '?mode=ro', uri=True)
            try:
                if db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name=?", (table,)).fetchone():
                    if db.execute('SELECT 1 FROM jobs WHERE status IN (?,?,?) LIMIT 1', states).fetchone():
                        raise RuntimeError('LEGACY_JOB_REQUIRES_RECONCILIATION')
            finally:
                db.close()
    session = Path(cfg['mapping']['storage_dir']) / 'session.json'
    if session.exists() and json.loads(session.read_text()).get('session_open'):
        raise RuntimeError('MAPPING_RECOVERY_REQUIRED: reconcile interrupted session; do not delete journal')


@contextmanager
def locked(state_dir, config):
    import fcntl
    state_dir.mkdir(parents=True, exist_ok=True)
    record = state_dir / 'supervisor.json'
    with (state_dir / 'supervisor.lock').open('a') as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('STACK_ALREADY_RUNNING') from None
        identity = proc(os.getpid())
        record.write_text(json.dumps({**identity, 'config': str(config)}))
        record.chmod(0o600)
        try:
            yield
        finally:
            record.unlink(missing_ok=True)


COMPONENT_LOGS = (
    'watchdog', 'gate', 'us100', 'slam', 'navigation', 'localization',
    'gamepad', 'camera', 'worker', 'media', 'voice',
)
LOG_RETENTION_SEC = 12 * 3600
LOG_SEGMENT_SEC = 15 * 60
LOG_SEGMENT_BYTES = 4 * 1024 * 1024
LOG_ARCHIVE_BYTES = 28 * 1024 * 1024
LOG_ARCHIVE_COUNT = 48
LOG_SWEEP_SEC = 30


class ComponentLog:
    """Drain one child pipe and retain bounded, recent text logs."""

    def __init__(self, path):
        self.path = path
        self.stream = None
        self.opened_at = 0.
        self.size = 0
        self.reported_error = False

    def warn(self, error):
        if not self.reported_error:
            self.reported_error = True
            try:
                say(f'COMPONENT_LOG_ERROR {self.path.name}: {error}')
            except OSError:
                pass

    def prune(self, include_current=False):
        """Remove only this component's closed segments and inactive log."""
        now = time.time()
        archives = []
        for path in self.path.parent.glob(self.path.name + '.*'):
            if path.name.removeprefix(self.path.name + '.').isdigit():
                archives.append(path)
        if include_current:
            archives.append(self.path)
        retained = []
        for path in archives:
            if path.is_symlink() or not path.is_file():
                continue
            try:
                info = path.stat()
                if now - info.st_mtime >= LOG_RETENTION_SEC:
                    path.unlink(missing_ok=True)
                else:
                    retained.append((info.st_mtime, path, info.st_size))
            except FileNotFoundError:
                continue
        size = sum(item[2] for item in retained)
        count = len(retained)
        for _, path, length in sorted(retained):
            if size <= LOG_ARCHIVE_BYTES and count <= LOG_ARCHIVE_COUNT:
                break
            path.unlink(missing_ok=True)
            size -= length
            count -= 1

    def close(self):
        if self.stream is not None:
            stream, self.stream = self.stream, None
            stream.close()

    def rotate(self):
        self.close()
        self.size = 0
        if not self.path.is_symlink() and self.path.is_file():
            if self.path.stat().st_size:
                self.path.replace(self.path.with_name(f'{self.path.name}.{time.time_ns()}'))
        self.prune()

    def open(self):
        flags = os.O_WRONLY | os.O_CREAT | os.O_APPEND | getattr(os, 'O_NOFOLLOW', 0)
        self.stream = os.fdopen(os.open(self.path, flags, 0o600), 'wb', buffering=0)
        self.opened_at = time.monotonic()
        self.size = os.fstat(self.stream.fileno()).st_size

    def write(self, data):
        if self.stream is not None and self.size + len(data) > LOG_SEGMENT_BYTES:
            self.rotate()
        if self.stream is None:
            self.open()
        remaining = memoryview(data)
        while remaining:
            written = self.stream.write(remaining)
            if not written:
                raise OSError('Log write made no progress')
            self.size += written
            remaining = remaining[written:]

    def drain(self, source):
        """A full disk must not stop draining the child's stdout/stderr."""
        next_sweep = 0.
        try:
            self.rotate()
            self.write(('\n=== ' + time.strftime('%Y-%m-%d %H:%M:%S') + ' ===\n').encode())
        except OSError as error:
            self.warn(error)
        try:
            with source:
                while True:
                    now = time.monotonic()
                    if now >= next_sweep:
                        try:
                            if self.stream is not None and now - self.opened_at >= LOG_SEGMENT_SEC:
                                self.rotate()
                                self.open()
                            else:
                                self.prune()
                        except OSError as error:
                            self.warn(error)
                        next_sweep = now + LOG_SWEEP_SEC
                    readable, _, _ = select.select([source], [], [], max(0., next_sweep - now))
                    if not readable:
                        continue
                    data = os.read(source.fileno(), 16 * 1024)
                    if not data:
                        break
                    try:
                        self.write(data)
                    except OSError as error:
                        self.warn(error)
        finally:
            try:
                self.close()
            except OSError as error:
                self.warn(error)


class Supervisor:
    def __init__(self, directory):
        self.children = []
        self.directory = directory
        self.stopping = False
        self.owned = {}
        self.optional = set()
        self.reported_optional = set()
        self.next_process_scan = 0.
        self.logs = {name: ComponentLog(directory / (name + '.log')) for name in COMPONENT_LOGS}
        self.log_readers = {}
        self.next_log_sweep = 0.

    def prune_inactive_logs(self, now):
        if now < self.next_log_sweep:
            return
        self.next_log_sweep = now + LOG_SWEEP_SEC
        for name, log in self.logs.items():
            reader = self.log_readers.get(name)
            if reader is None or not reader.is_alive():
                try:
                    log.prune(include_current=True)
                except OSError as error:
                    log.warn(error)

    def start(self, name, argv, required=True):
        log = self.logs[name]
        env = dict(os.environ)
        env['PYTHONUNBUFFERED'] = '1'
        env['PYTHONPATH'] = str(ROOT / 'pi') + (os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
        child = subprocess.Popen(argv, cwd=ROOT / 'pi', env=env, stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, start_new_session=True)
        self.children.append((name, child, proc(child.pid)))
        reader = threading.Thread(target=log.drain, args=(child.stdout,), name=f'log-{name}', daemon=True)
        reader.start()
        self.log_readers[name] = reader
        if not required:
            self.optional.add(name)
        say('START ' + name + ': ' + str(self.directory / (name + '.log')))

    def alive(self):
        # DDS can wake spin_once hundreds of times/second. Poll child exits every
        # call, but enumerate /proc only twice/second to avoid consuming a CPU core.
        now=time.monotonic()
        self.prune_inactive_logs(now)
        table = processes() if now >= self.next_process_scan else None
        if table is not None:self.next_process_scan=now+.5
        for name, child, identity in self.children:
            if identity and table is not None:
                saved = self.owned.setdefault(name, {})
                for entry in descendants(identity, table):
                    saved[(entry['pid'], entry['ticks'])] = entry
            if child.poll() is not None:
                if name in self.optional:
                    if name not in self.reported_optional:
                        say('OPTIONAL_COMPONENT_UNAVAILABLE: ' + name + '; see ' + str(self.directory / (name + '.log')))
                        self.reported_optional.add(name)
                    continue
                raise RuntimeError(name + ' exited code=' + str(child.returncode) + '; see ' + str(self.directory / (name + '.log')))

    def close(self):
        # Worker first, hardware while gate/watchdog remain available, then sensors
        # and finally gate/watchdog. No automatic restart/replay of a failed job.
        order = {'worker':0,'voice':1,'gamepad':2,'camera':3,'navigation':4,'localization':5,'slam':6,'us100':7,'gate':8,'watchdog':9}
        for name, child, identity in sorted(self.children, key=lambda item: order.get(item[0],3)):
            say('STOP ' + name)
            try:
                if identity:
                    terminate_tree(identity, grace=10. if name == 'worker' else 5.,
                                   remembered=self.owned.get(name, {}).values())
                child.wait(timeout=1)
            except Exception as exc:
                say('STOP_ERROR ' + name + ': ' + str(exc))
        # Popen has reaped every direct child. waitpid now covers only adopted
        # launch grandchildren; never steal a live Popen child's exit status.
        if all(child.poll() is not None for _, child, _ in self.children):
            count = 0
            while True:
                try:
                    pid, _ = os.waitpid(-1, os.WNOHANG)
                except ChildProcessError:
                    break
                if pid == 0:
                    break
                count += 1
            if count:
                say('REAPED_ROS_CHILDREN ' + str(count))
        deadline = time.monotonic() + 1.
        for reader in self.log_readers.values():
            reader.join(timeout=max(0., deadline - time.monotonic()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('inspect', 'prepare', 'bench', 'bench-test', 'enable-mapping', 'run', 'stop'))
    parser.add_argument('--config', type=Path)
    parser.add_argument('--ready-timeout', type=int, default=90)
    parser.add_argument('--mode', choices=('mapping','navigation'), default='mapping')
    parser.add_argument('--load-profile', choices=('bare','cargo'),
                        help='Mapping run only: select the physical footprint for this run')
    parser.add_argument('--cargo-rear-extension-m', type=float,
                        help='Cargo profile only: measured extension behind the bare body, in metres')
    parser.add_argument('--cargo-width-m', type=float,
                        help='Cargo profile only: measured width of the rigid centred box, in metres')
    parser.add_argument('--nav2-params', type=Path)
    parser.add_argument('--wheels-lifted', action='store_true')
    parser.add_argument('--pid', type=int, help='stop only: explicitly stop one recognized leftover component tree')
    parser.add_argument('--reuse-stop-tests', action='store_true',
                        help='enable-mapping only: compare backup before reusing PASS after mapping/US100 threshold edits')
    parser.add_argument('--test', choices=('stale-command', 'stale-lease', 'watchdog'))
    args = parser.parse_args()
    if args.reuse_stop_tests and args.action != 'enable-mapping':
        parser.error('--reuse-stop-tests is only valid with enable-mapping')
    if args.pid is not None and args.action != 'stop':
        parser.error('--pid is only valid with stop')
    if args.load_profile is not None and (args.action != 'run' or args.mode != 'mapping'):
        parser.error('--load-profile is only valid with run --mode mapping')
    dimensions = (args.cargo_rear_extension_m, args.cargo_width_m)
    if any(value is not None for value in dimensions) and (
            args.load_profile != 'cargo' or None in dimensions):
        parser.error('--cargo-rear-extension-m and --cargo-width-m require --load-profile cargo and must be supplied together')
    if sys.platform != 'linux' or not Path('/opt/ros/humble').is_dir():
        raise RuntimeError('Run inside MentorPi Ubuntu/ROS Humble container')
    if not 15 <= args.ready_timeout <= 180:
        raise ValueError('ready-timeout must be 15..180 seconds')
    os.umask(0o077)
    config = (args.config or ROOT / 'pi/config/mqtt.worker.json').resolve(strict=True)
    descriptor=json.loads(config.read_text(encoding='utf-8-sig'))
    state_dir = Path(descriptor.get('stack_state_dir',str(config.parent.parent / 'state/stack')))
    if not state_dir.is_absolute():raise RuntimeError('ABSOLUTE_STACK_STATE_DIR_REQUIRED')
    if args.action == 'stop':
        if args.pid is not None:
            record = state_dir / 'supervisor.json'
            if record.exists() and still_same(json.loads(record.read_text())):
                raise RuntimeError('SUPERVISOR_RUNNING: use stop without --pid and wait for it to finish first')
            with locked(state_dir, config):
                stop_leftover(args.pid)
            return
        record = state_dir / 'supervisor.json'
        if not record.exists():
            say('STACK_NOT_RUNNING'); return
        identity = json.loads(record.read_text())
        # A navigation run owns a generated worker config in this same state
        # directory. Default stop targets that verified owner; an explicit
        # --config still scopes the request to precisely that configuration.
        recorded_config = identity.get('config')
        if (not isinstance(recorded_config, str) or not Path(recorded_config).is_absolute()
                or args.config is not None and recorded_config != str(config)
                or str(Path(__file__).resolve()) not in identity.get('argv', [])):
            raise RuntimeError('SUPERVISOR_IDENTITY_MISMATCH')
        if not still_same(identity):
            say('STALE_RECORD: no process signaled'); return
        send_verified(identity, signal.SIGTERM)
        say('Stop requested; wait for STOP messages in the run terminal'); return
    from mediassist.worker_config import load
    cfg, hardware = load(config)
    if args.action == 'bench-test':
        from commission_mapping import bench_test
        bench_test(config, args.test, args.wheels_lifted)
        return
    if args.action == 'enable-mapping':
        from commission_mapping import enable_mapping
        enable_mapping(config, args.reuse_stop_tests)
        return
    if args.action == 'bench' and not args.wheels_lifted:
        raise RuntimeError('BENCH_REQUIRES_WHEELS_LIFTED: securely lift ALL driven wheels first')
    table = processes()
    existing = [p for p in table.values() if conflict(p)]
    vendor = [p for p in table.values() if vendor_bringup(p)]
    if args.action == 'inspect':
        print(json.dumps({'hardware_profile': cfg['hardware_profile'], 'motion': hardware['motion'],
            'mapping_enabled': cfg['mapping']['enabled'], 'speech': cfg.get('speech', {}),
            'camera': cfg['mapping']['camera'],
            'map_topic': cfg['mapping']['map_topic'],
            'slam_session': {key:cfg['mapping'][key] for key in ('fresh_session','reset_service','slam_resolution_m',
                'slam_min_travel_m','slam_min_heading_rad','slam_map_interval_sec')},
            'slam_launch_argv': cfg['mapping']['launch_argv'], 'vendor_bringup_pids': [p['pid'] for p in vendor],
            'hardware_process_pids': [p['pid'] for p in table.values() if hardware_process(p)],
            'existing_components': existing}, indent=2))
        return
    if args.mode=='navigation' and args.action!='run':raise RuntimeError('NAVIGATION_MODE_REQUIRES_RUN')
    validate_mode(args.action, cfg, hardware, args.mode)
    geometry = None
    if args.load_profile is not None:
        from mediassist.navigation_geometry import session_geometry
        if dimensions[0] is not None:
            cfg['navigation_geometry'] = {
                **cfg.get('navigation_geometry', {'default_profile': 'bare'}),
                'cargo': {'rear_extension_m': dimensions[0], 'width_m': dimensions[1]},
            }
        cfg, hardware, geometry = session_geometry(cfg, hardware, args.load_profile)
    if args.mode=='navigation':
        from mediassist.map_tools import map_fingerprint
        map_yaml=Path(cfg.get('navigation_runtime',{}).get('map_yaml','')).resolve(strict=True)
        if map_fingerprint(map_yaml)!=hardware['map_asset_sha256']:raise RuntimeError('INSTALLED_MAP_HASH_MISMATCH')
        if not args.nav2_params or not args.nav2_params.is_file():raise RuntimeError('NAV2_PARAMS_REQUIRED')
    check_journals(cfg)
    if existing:
        raise RuntimeError('EXISTING_COMPONENTS: stop their own terminals first; PIDs=' + ','.join(str(p['pid']) for p in existing))
    vendor_file = Path('/home/ubuntu/ros2_ws/src/slam/launch/include/robot.launch.py')
    if not vendor_file.is_file():
        raise RuntimeError('VENDOR_SLAM_MISSING: ' + str(vendor_file))
    with locked(state_dir, config), ExitStack() as resources:
        if geometry is not None:
            from mediassist.be_token import write_private
            runtime = Path(resources.enter_context(TemporaryDirectory(prefix='mapping-profile-', dir=state_dir)))
            hw_file = runtime / 'hardware.json'
            write_private(hw_file, json.dumps(hardware))
            cfg.update(hardware_profile=str(hw_file), stack_state_dir=str(state_dir), mapping_geometry=geometry)
            config = runtime / 'worker.json'
            write_private(config, json.dumps(cfg))
            cfg, hardware = load(config)
            say('MAPPING_FOOTPRINT ' + json.dumps(geometry, separators=(',', ':')))
        try:
            become_subreaper()
        except OSError as exc:
            say('ROS_CHILD_REAPER_UNAVAILABLE: ' + str(exc))
        supervisor = Supervisor(state_dir)
        bench = None
        hw = cfg['hardware_profile']
        if args.action == 'bench':
            from commission_mapping import create_bench
            hardware, hw, bench = create_bench(config, cfg, hardware, state_dir)
        def stop(signum, frame):
            supervisor.stopping = True
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, stop)
        probe = None
        try:
            for p in vendor:
                say('Stopping verified vendor bringup tree PID=' + str(p['pid']))
                terminate_tree(p)
            if supervisor.stopping:
                return
            # A supervising vendor service may respawn bringup. Do not fight it.
            time.sleep(1)
            remaining = processes()
            if any(vendor_bringup(p) for p in remaining.values()):
                raise RuntimeError('VENDOR_BRINGUP_RESPAWNED: inspect service owner; no second driver started')
            occupied = [p['pid'] for p in remaining.values() if hardware_process(p)]
            if occupied:
                raise RuntimeError('EXISTING_HARDWARE_DRIVERS: stop their owning launch first; PIDs='
                                   + ','.join(map(str, occupied)))
            camera = cfg['mapping']['camera']
            if (args.action == 'run' and camera['enabled'] and camera['stream_enabled']
                    and camera['stream_backend'] == 'web_video_server'):
                from mediassist.vendor_camera import check_port_available
                check_port_available()
            python = str(ROOT / 'pi/.venv/bin/python')
            supervisor.start('watchdog', [python, '-m', 'mediassist.safety_node', '--config', hw, '--motor-watchdog'])
            supervisor.start('gate', [python, '-m', 'mediassist.safety_node', '--config', hw] + (['--bench-pause'] if bench else []))
            say("US100_POLICY: " + ("REQUIRED" if hardware["motion"].get("us100_required", True) else "OPTIONAL; echoes are diagnostic only"))
            supervisor.start('us100', [python, str(ROOT / 'pi/scripts/us100_dual_ros2.py'), '--config', hw],
                             required=hardware["motion"].get("us100_required", True))
            launch = ['ros2','launch',str(ROOT/'pi/launch/mediassist_demo_slam.launch.py'),'worker_config:='+str(config)]
            if args.mode=='navigation':
                launch=['ros2','launch',str(ROOT/'pi/launch/mediassist_demo_navigation.launch.py'),
                        'map:='+str(map_yaml),'params_file:='+str(args.nav2_params.resolve()),
                        'localization_only:='+str(cfg.get('navigation_runtime',{}).get('localization_only',False)).lower()]
            supervisor.start('slam',launch)
            auto=cfg['mapping']['autonomy']
            if args.mode=='mapping' and args.action=='run' and auto['enabled'] and auto['exploration_mode']=='frontier' and auto['frontier_controller']=='nav2':
                from mapping_nav2_parameters import create
                params=create(cfg['mapping'],hardware,state_dir/'mapping-nav2.yaml')
                supervisor.start('navigation',['ros2','launch',str(ROOT/'pi/launch/mediassist_nav2_nodes.launch.py'),'params_file:='+str(params)])
            if args.mode=='navigation':
                supervisor.start('localization',[python,'-m','mediassist.localization_node','--config',str(config)])
            from stack_probe import Probe
            probe = Probe(hardware, {**cfg['mapping'],'static_map':args.mode=='navigation'})
            deadline, report, stable = time.monotonic() + args.ready_timeout, 0., 0
            next_ready_check = 0.
            while not supervisor.stopping:
                supervisor.alive()
                probe.spin()
                # missing() queries the ROS graph several times. Repeating it on
                # every spin floods DDS discovery while all vendor nodes start.
                now = time.monotonic()
                if now < next_ready_check:
                    continue
                next_ready_check = now + 1.0
                missing = probe.missing()
                if args.action == 'run':
                    missing = [x for x in missing if x not in ('left', 'right')]
                    # Global/seed AMCL initialization needs the worker/diagnostics online before map TF exists.
                    # MOVE remains inhibited by the localization guard until its evidence is ready.
                    if args.mode=='navigation':missing=[x for x in missing if x not in ('TF_map_base','TF_STALE')]

                stable = 0 if missing else stable + 1
                if stable >= 5:
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError('STARTUP_NOT_READY: ' + ', '.join(missing))
                if time.monotonic() >= report:
                    say('WAIT ' + ', '.join(missing)); report = time.monotonic() + 5
            if supervisor.stopping:
                return
            if args.action == 'run':
                if cfg['mapping']['control_source'] in ('gamepad','auto'):
                    readers = [p['pid'] for p in processes().values()
                               if any(Path(word).name in ('joy_node', 'joystick_control', 'joystick_control.py',
                                                          'joystick_control.launch.py') for word in p['argv'])]
                    if readers:
                        raise RuntimeError('STOP_EXISTING_JOY_READER: stop its terminal first; PIDs=' + ','.join(map(str,readers)))
                    from mediassist.gamepad import driver_argv
                    supervisor.start('gamepad', driver_argv(cfg['mapping']), required=False)
                    pad=cfg['mapping']['gamepad']
                    if cfg['mapping']['control_source'] == 'auto':
                        say('GAMEPAD: USB manual priority with MQTT fallback; hotplug input listener; neutral to arm; see gamepad/status')
                    else:
                        say('GAMEPAD: left XY / right yaw; local manual without mapping job; neutral to arm; see gamepad/status'
                            if pad.get('layout')=='vendor_mecanum' and not pad.get('session_required',True)
                            else 'GAMEPAD: session-scoped input; neutral to arm; see gamepad/status')
                camera = cfg['mapping']['camera']
                if camera['enabled'] and camera['stream_enabled']:
                    from mediassist.vendor_camera import camera_argv, stream_path
                    supervisor.start('camera', camera_argv(python, config, camera), required=False)
                    say('CAMERA_STREAM_REQUESTED: backend=' + camera['stream_backend'] + ' HTTP port=' + str(camera['stream_port']) + '; see camera.log')
                    say('CAMERA_URL: http://<PI_IP>:' + str(camera['stream_port']) + stream_path(camera))
                supervisor.start('worker', [python, '-m', 'mediassist.worker_cli', 'run', '--config', str(config)])
                if cfg.get('media',{}).get('enabled'):
                    supervisor.start('media',[python,'-m','mediassist.media_bridge','--config',str(config)],required=False)
                    say('MEDIA: managed WebRTC camera/SOS; see media.log')
                from mediassist.voice_runtime import enabled as voice_enabled
                if voice_enabled(cfg) and cfg['speech']['enabled']:
                    supervisor.start('voice',[python,str(ROOT/'tools/voice_audio.py'),'--config',str(config),'chat-daemon'],required=False)
                    say('VOICE: idle wake listener; workflows have priority; see voice.log')
                say('STACK_READY: map/odom/topology checked; localization readiness is in localization.log' if args.mode=='navigation'
                    else 'STACK_READY: map/odom/TF/topology checked; check BE MQTT handshake separately')
                flags = ('commissioned', 'cart_footprint_validated', 'watchdog_validated')
                if not all(hardware['motion'][k] for k in flags) or any(x in probe.missing() for x in ('left', 'right')):
                    say('MOTION_INHIBITED: stationary mapping and speech available; motion still requires ready sensors and commissioning')
            elif bench:
                from commission_mapping import save_json
                gate = next(identity for name, _, identity in supervisor.children if name == 'gate')
                save_json(state_dir / 'bench-gate.json', gate)
                bench['ready'] = True
                save_json(state_dir / 'bench.json', bench)
                say('BENCH_READY: wheels must stay lifted; no worker; run bench-test in another terminal')
            else:
                say('PREPARE_READY: map/sensors/TF/topology checked; NO MQTT worker, NO movement command sent')
            report, graph_bad, imu_bad_since = 0., 0, None
            while not supervisor.stopping:
                supervisor.alive()
                probe.spin()
                if time.monotonic() < report:
                    continue
                report = time.monotonic() + 1
                problem=probe.imu_problem()
                if problem:
                    if probe.imu_status and probe.imu_status[0].get('state')=='FAULT':
                        raise RuntimeError('IMU_RUNTIME_NOT_READY: '+problem)
                    if imu_bad_since is None:
                        imu_bad_since=time.monotonic()
                        say('IMU_TRANSIENT: '+problem+'; gate holds zero until fresh IMU')
                    elif time.monotonic()-imu_bad_since>=3.0:
                        raise RuntimeError('IMU_RUNTIME_NOT_READY: '+problem)
                elif imu_bad_since is not None:
                    say('IMU_RECOVERED')
                    imu_bad_since=None
                if any(vendor_bringup(p) for p in processes().values()):
                    raise RuntimeError('VENDOR_BRINGUP_RESPAWNED')
                try:
                    probe.graph(); graph_bad = 0
                except Exception as exc:
                    graph_bad += 1
                    say('GRAPH_ERROR ' + str(exc))
                    if graph_bad >= 2:
                        raise RuntimeError('Velocity topology changed; stopping stack')
        finally:
            supervisor.close()
            if probe:
                probe.close()


if __name__ == '__main__':
    try:
        main()
    except (Exception, KeyboardInterrupt) as exc:
        say('ERROR ' + getattr(exc, 'code', str(exc)))
        sys.exit(1)
