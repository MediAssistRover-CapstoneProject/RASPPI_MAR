"""MOVE installer tests use real profile/config validation without ROS or hardware."""
import copy
from contextlib import nullcontext
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'pi'), str(ROOT / 'tools')]
import install_move_update as tool
from mediassist.autonomous_mapping import configuration


class MoveUpdateTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.config = self.root / 'pi/config/mqtt.worker.json'
        self.config.parent.mkdir(parents=True)
        self.profile = self.config.parent / 'site.json'
        self.hw = json.loads((ROOT / 'pi/config/site.example.json').read_text(encoding='utf-8'))
        braking = configuration({'autonomy': dict(enabled=True, include_points=True,
                                                  footprint=dict(front=.12, rear=.12, left=.10, right=.10))})
        self.hw['motion'].update(chassis_model='MENTORPI_M1_MECANUM', allow_reverse=True, allow_strafe=True,
                                 max_reverse_speed_mps=.15, rear_stop_distance_m=.30, commissioned=True,
                                 cart_footprint_validated=True, watchdog_validated=True, lidar_braking=braking)
        self.profile.write_text(json.dumps(self.hw))
        password = self.root / 'test-secret'
        password.write_text('unit-test')
        robot = '11111111-1111-4111-8111-111111111111'
        cfg = dict(robot_id=robot, transport='mqtt5', hardware_profile=str(self.profile),
                   state_path=str(self.root / 'state.sqlite'), legacy_state_path=str(self.root / 'old.sqlite'),
                   mqtt=dict(host='unit.invalid', port=8883, username=robot, password_file=str(password), be_timeout_sec=15),
                   unlock_policy='DISABLED', compartments={}, enabled_step_types=['MOVE'],
                   ai=dict(enabled=False, topic='/ai', max_age_sec=2),
                   mapping=dict(enabled=True, storage_dir=str(self.root / 'maps'), launch_argv=[], control_source='auto',
                                map_topic='/map', max_cells=100000, start_timeout_sec=30, max_map_age_sec=10,
                                autonomy=dict(enabled=False, speed_mps=.10)))
        self.raw = json.dumps(cfg).encode()
        self.config.write_bytes(self.raw)
        self.pkg = self.root / 'reviewed'
        self.old = 'pi/mediassist/original.py'
        self.new = 'pi/mediassist/extra.py'
        self.src = self.root / self.old
        self.src.parent.mkdir(parents=True)
        self.src.write_bytes(b'before = 0')
        (self.pkg / 'files/pi/mediassist').mkdir(parents=True)
        files = {}
        for name in (self.old, self.new):
            (self.pkg / 'files' / name).write_bytes(b'after = 1')
            files[name] = dict(before=tool.digest(self.src.read_bytes())[:16] if name == self.old else None,
                               sha256=tool.digest(b'after = 1'))
        (self.pkg / 'manifest.json').write_text(json.dumps(dict(files=files)))
        self.lock = self.enterMock(patch.object(tool, 'stopped_configuration', return_value=nullcontext()))
        self.check = self.enterMock(patch.object(tool, 'check_runtime'))

    def enterMock(self, mock):
        self.addCleanup(mock.stop)
        return mock.start()

    def install(self, apply=True):
        return tool.install(self.root, self.config, self.pkg, apply)

    def test_limits_preserve_clearance_and_original(self):
        before = copy.deepcopy(self.hw)
        new = tool.move_profile(self.hw)
        self.assertEqual(before, self.hw)
        self.assertEqual(new['max_speed_mps'], .8)
        self.assertEqual(new['motion']['max_reverse_speed_mps'], .8)
        self.assertEqual(new['navigation']['max_angular_speed_rps'], 1.)
        self.assertEqual(new['navigation']['travel_policy'], 'HOLONOMIC')
        self.assertEqual(new['navigation']['arrival_mode'], 'POSITION_ONLY')
        braking = new['motion']['lidar_braking']
        self.assertGreaterEqual(braking['slow_clearance_m'], 1.52)
        self.assertLessEqual(braking['scan_max_age_sec'], .4)
        for key in ('rear_stop_distance_m', 'stop_distance_m'):
            self.assertEqual(new['motion'][key], before['motion'][key])
        for key in ('footprint', 'stop_margin_m', 'lidar_stop_distance_m'):
            self.assertEqual(braking[key], before['motion']['lidar_braking'][key])

    def test_unvalidated_profiles_blocked(self):
        for flag in ('commissioned', 'cart_footprint_validated', 'watchdog_validated', 'allow_reverse', 'allow_strafe'):
            h = copy.deepcopy(self.hw)
            h['motion'][flag] = False
            with self.assertRaises(RuntimeError):
                tool.move_profile(h)
        for key, value in [('vehicle', 'trailer'), ('enabled', False), ('include_points', False)]:
            h = copy.deepcopy(self.hw)
            h['motion']['lidar_braking'][key] = value
            with self.assertRaises(RuntimeError):
                tool.move_profile(h)

    def test_dry_apply_and_replay(self):
        self.install(False)
        self.check.assert_not_called()
        self.assertEqual(self.raw, self.config.read_bytes())
        self.assertEqual(self.src.read_bytes(), b'before = 0')
        self.assertFalse((self.root / 'pi/state/patch-backups').exists())
        backup = self.install()
        self.assertEqual((backup / self.config.name).read_bytes(), self.raw)
        self.assertEqual((backup / self.old).read_bytes(), b'before = 0')
        self.assertEqual(self.src.read_bytes(), b'after = 1')
        self.assertEqual((self.root / self.new).read_bytes(), b'after = 1')
        active = json.loads(self.config.read_bytes())
        self.assertNotEqual(active['hardware_profile'], str(self.profile))
        self.assertEqual({**active, 'hardware_profile': str(self.profile)}, json.loads(self.raw))
        self.assertEqual(tool.load(self.config)[1]['max_speed_mps'], .8)
        self.assertIsNone(self.install())
        self.assertEqual(active, json.loads(self.config.read_bytes()))
        self.lock.assert_called_with(self.config)

    def test_line_endings_only_accepted_and_original_backed_up(self):
        manifest = self.pkg / 'manifest.json'
        body = json.loads(manifest.read_text())
        body['files'][self.old]['before'] = tool.digest(b'before = 0\r\n')
        manifest.write_text(json.dumps(body))
        self.src.write_bytes(b'before = 1\n')
        with self.assertRaisesRegex(RuntimeError, 'BASELINE_MISMATCH'):
            self.install()
        self.src.write_bytes(b'before = 0\n')
        backup = self.install()
        self.assertEqual((backup / self.old).read_bytes(), b'before = 0\n')

    def test_all_files_verified_before_writes(self):
        (self.pkg / 'files' / self.new).write_bytes(b'corrupt')
        with self.assertRaisesRegex(ValueError, 'PACKAGE_HASH'):
            self.install()
        self.assertEqual(self.src.read_bytes(), b'before = 0')
        self.assertEqual(self.raw, self.config.read_bytes())
        self.src.write_bytes(b'user = 123')
        with self.assertRaisesRegex(RuntimeError, 'BASELINE'):
            self.install()
        self.assertEqual(self.src.read_bytes(), b'user = 123')
        with self.assertRaises(ValueError):
            tool.source_path(self.root, 'pi/mediassist/../../untrusted.py')

    def test_restores_both_code_and_original_config_after_profile_switch(self):
        publish = tool.write_configuration
        def fail_after_switch(*args, **kwargs):
            publish(*args, **kwargs)
            raise RuntimeError('verification failed')
        with patch.object(tool, 'write_configuration', side_effect=fail_after_switch):
            with self.assertRaisesRegex(RuntimeError, 'verification failed'):
                self.install()
        self.assertEqual(self.raw, self.config.read_bytes())
        self.assertEqual(self.src.read_bytes(), b'before = 0')
        self.assertFalse((self.root / self.new).exists())

    def test_refuses_active_stack_or_missing_dependencies(self):
        for check in (self.check, self.lock):
            check.side_effect = RuntimeError('blocked')
            with self.assertRaisesRegex(RuntimeError, 'blocked'):
                self.install()
            check.side_effect = None
            self.assertEqual(self.raw, self.config.read_bytes())
            self.assertEqual(self.src.read_bytes(), b'before = 0')


if __name__ == '__main__':
    unittest.main()
