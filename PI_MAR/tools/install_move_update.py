"""Offline, guarded installation of a reviewed MOVE/localization package. Never starts ROS."""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import stat
import sys
import tempfile

# The installer can be shipped alongside manifest.json under /tmp. Load the
# existing stack lock and configuration validators from the target installation.
ROOT = Path.cwd().resolve()
if __name__ == '__main__':
    sys.dont_write_bytecode = True
    sys.path[:0] = [str(ROOT / 'tools'), str(ROOT / 'pi')]
from configure_mapping import load, stopped_configuration, write_configuration
from mediassist.configuration import validate_config


def move_profile(hardware):
    tuned = copy.deepcopy(hardware)
    motion = tuned['motion']
    flags = ('commissioned', 'cart_footprint_validated', 'watchdog_validated', 'allow_reverse', 'allow_strafe')
    if motion.get('chassis_model') != 'MENTORPI_M1_MECANUM' or any(motion.get(k) is not True for k in flags):
        raise RuntimeError('COMMISSIONED_M1_WITH_REVERSE_AND_STRAFE_REQUIRED')
    brake = motion.get('lidar_braking') or {}
    if brake.get('vehicle') != 'rigid' or brake.get('enabled') is not True or brake.get('include_points') is not True:
        raise RuntimeError('RIGID_LIDAR_BRAKING_REQUIRED')
    validate_config(tuned)
    tuned['max_speed_mps'] = .8
    motion.update(max_reverse_speed_mps=.8, max_angular_speed_rps=1.)
    tuned['navigation'].update(max_speed_mps=.8, max_angular_speed_rps=1.,
                               travel_policy='HOLONOMIC', arrival_mode='POSITION_ONLY')
    brake.update(speed_mps=.8, angular_rps=1., slow_clearance_m=max(brake['slow_clearance_m'], 1.9 * .8),
                 scan_max_age_sec=min(brake['scan_max_age_sec'], .4))
    return validate_config(tuned)


def check_runtime():
    if sys.platform != 'linux':
        raise RuntimeError('APPLY_REQUIRES_PI_LINUX')
    if os.environ.get('MACHINE_TYPE') not in (None, '', 'MentorPi_Mecanum'):
        raise RuntimeError('MACHINE_TYPE_MISMATCH')
    for lib in ('libdwb_core.so', 'libnav2_smac_planner.so'):
        if not (Path('/opt/ros/humble/lib') / lib).is_file():
            raise RuntimeError('NAV2_LIBRARY_MISSING: ' + lib)
    import numpy
    if not numpy.isfinite(numpy.array([1.])).all():
        raise RuntimeError('NUMPY_NOT_READY')


def digest(data):
    return hashlib.sha256(data).hexdigest()


def source_path(root, name):
    relative = PurePosixPath(name)
    if (str(relative.parent) not in ('pi/mediassist', 'pi/tools', 'tools')
            or not re.fullmatch(r'[A-Za-z0-9_]+\.py', relative.name) or str(relative) != name):
        raise ValueError('INVALID_PACKAGE_PATH: ' + name)
    target = root / name
    if target.is_symlink() or target.resolve() != target or not target.parent.is_dir():
        raise ValueError('UNSAFE_PACKAGE_PATH: ' + name)
    return target


def plan(root, package):
    entries = json.loads((package / 'manifest.json').read_text(encoding='utf-8-sig'))['files']
    if not isinstance(entries, dict) or not entries:
        raise ValueError('EMPTY_PACKAGE')
    changes = {}
    for name, entry in entries.items():
        target = source_path(root, name)
        data = source_path(package / 'files', name).read_bytes()
        before = entry['before']
        if before is not None and not re.fullmatch('[a-f0-9]{12,64}', before):
            raise ValueError('INVALID_BEFORE_HASH: ' + name)
        if digest(data) != entry['sha256']:
            raise ValueError('PACKAGE_HASH_MISMATCH: ' + name)
        compile(data, name, 'exec')
        old = target.read_bytes() if target.exists() else None
        if old == data:
            continue
        # Windows and Linux checkouts can differ only in line endings.
        # Compare both encodings of the old Python source to the reviewed hash.
        if old is not None and before is not None:
            lf = old.replace(b'\r\n', b'\n')
            reviewed_lf = entry.get('reviewed_lf')
            if reviewed_lf is not None and not re.fullmatch('[a-f0-9]{64}', reviewed_lf):
                raise ValueError('INVALID_REVIEWED_HASH: ' + name)
            if digest(lf) != reviewed_lf and not any(
                    digest(v).startswith(before) for v in (old, lf, lf.replace(b'\n', b'\r\n'))):
                raise RuntimeError('BASELINE_MISMATCH: ' + name)
        elif (old is None) != (before is None):
            raise RuntimeError('BASELINE_MISMATCH: ' + name)
        changes[name] = (old, data, stat.S_IMODE(target.stat().st_mode) if old is not None else 0o644)
    return changes


def atomic(path, data, mode):
    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix='.mar-move-')
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.chmod(tmp, mode)
        os.replace(tmp, path)
    finally:
        Path(tmp).unlink(missing_ok=True)


def install(root, config, package, apply=False):
    root, config, package = root.resolve(strict=True), config.resolve(strict=True), package.resolve(strict=True)
    if config.parent != root / 'pi/config':
        raise ValueError('WORKER_CONFIG_OUTSIDE_INSTALLATION')
    with stopped_configuration(config):
        changes = plan(root, package)
        _, hardware = load(config)
        tuned = move_profile(hardware)
        original = config.read_bytes()
        raw = json.loads(original.decode('utf-8-sig'))
        print('MOVE_UPDATE', 'files=', len(changes), 'config_changed=', tuned != hardware,
              'linear_mps=0.8 reverse_mps=0.8 angular_rps=1.0 HOLONOMIC POSITION_ONLY')
        if not apply:
            print('DRY_RUN')
            return
        check_runtime()
        if not changes and tuned == hardware:
            print('ALREADY_INSTALLED')
            return
        folder = root / 'pi/state/patch-backups'
        folder.mkdir(parents=True, exist_ok=True, mode=0o700)
        backup = Path(tempfile.mkdtemp(prefix='move-', dir=folder))
        print('BACKUP', backup, flush=True)
        atomic(backup / config.name, original, 0o600)
        atomic(backup / 'manifest.json', (package / 'manifest.json').read_bytes(), 0o600)
        for name, (old, _, _) in changes.items():
            if old is not None:
                path = backup / name
                path.parent.mkdir(parents=True, exist_ok=True)
                atomic(path, old, 0o600)
        written = []
        try:
            for name, (old, data, mode) in changes.items():
                target = root / name
                if (target.read_bytes() if target.exists() else None) != old:
                    raise RuntimeError('BASELINE_CHANGED: ' + name)
                written.append(name)
                atomic(target, data, mode)
            if tuned != hardware:
                options = {k: tuned[k] for k in ('motion', 'max_speed_mps', 'navigation')}
                write_configuration(config, raw, hardware, motion_options=options)
            actual = json.loads(config.read_text(encoding='utf-8-sig'))
            if ({**actual, 'hardware_profile': raw['hardware_profile']} != raw or load(config)[1] != tuned
                    or plan(root, package)):
                raise RuntimeError('MOVE_UPDATE_VERIFY_FAILED')
        except BaseException:
            errors = []
            for name in reversed(written):
                old, _, mode = changes[name]
                try:
                    if old is None:
                        (root / name).unlink(missing_ok=True)
                    else:
                        atomic(root / name, old, mode)
                except OSError:
                    errors.append(name)
            try:
                atomic(config, original, 0o600)
            except OSError:
                errors.append(config.name)
            if errors:
                raise RuntimeError('ROLLBACK_INCOMPLETE: ' + ', '.join(errors) + ' backup=' + str(backup))
            raise
        print('MOVE_UPDATE_APPLIED', 'verified=', len(changes), 'stack=stopped')
        return backup


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT / 'pi/config/mqtt.worker.json')
    parser.add_argument('--package', type=Path, required=True)
    parser.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    install(ROOT, args.config, args.package, args.apply)


if __name__ == '__main__':
    main()
