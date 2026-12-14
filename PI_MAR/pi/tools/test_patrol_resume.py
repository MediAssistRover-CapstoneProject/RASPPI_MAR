"""Regression for an interrupted patrol, without ROS, network or hardware."""
import asyncio
import math
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as N
import unittest
from unittest.mock import AsyncMock, Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mediassist import patrol_resume
from mediassist.contracts import StepError
from mediassist.step_store import StepStore
from mediassist.worker_adapter import WorkerAdapter


def grid(t, frame='map'):
    stamp = N(sec=int(t), nanosec=int((t-int(t))*1e9))
    return N(header=N(stamp=stamp, frame_id=frame), metadata=N(size_x=2, size_y=2, resolution=.025), data=[0]*4)


def step(visit=2, job='job', mode='PATROL'):
    key = f'{job}-step-{visit}'
    return dict(jobId=job, stepId='definition', operationKey=key, jobStepId=key, stepCode='MOVE_4',
                stepType='MOVE', visitNo=visit, params=dict(mode=mode, endpoint_id='xray'))


class PatrolResumeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.elapsed = 0
        self.update = lambda: None
        self.quality = dict(ready=True, reason='LOCALIZED', stable_scans=8,
                            metrics={'scan_age_sec':.1,'pose_age_sec':.3})
        self.state = dict(map_pose=dict(fresh=True, value=dict(x_m=2., y_m=3., yaw_rad=0.)),
                          odom_speed=dict(value=0., age_sec=.05), gate=dict(age_sec=.1),
                          localization=dict(initialization_revision=2, reason='LOCALIZED'))
        a = self.a = WorkerAdapter.__new__(WorkerAdapter)
        a.path_budget_store = StepStore(':memory:', 'test-robot')
        self.addCleanup(a.path_budget_store.db.close)
        a.localization_required = True
        a.active_navigation_context = dict(session_id='session', initialization_revision=2)
        a.worker = dict(navigation_session={'session_id':'session'})
        a.cfg = {'ros':{'map_frame':'map'}}
        a.telemetry = lambda: self.state
        a.hold_navigation_velocity = Mock()
        a._check_graph = Mock()
        a.health = lambda s: dict(sensors_ready=True)
        a._navigation_context = Mock(return_value=True)
        a.execute = AsyncMock(return_value='fresh plan')
        a.lock = threading.Lock()
        a.samples = {}
        a.latest_navigation_path = 'old path'
        a.navigation_plan_receipt = 'old receipt'
        self.sensor_tick()
        a.node = N(get_clock=lambda: N(now=lambda: N(nanoseconds=int((100 + self.elapsed)*1e9))))
        fake_clock = N(monotonic=lambda: self.elapsed)
        for context in [patch.object(patrol_resume, 'time', fake_clock),
                        patch.object(patrol_resume, 'asyncio', N(sleep=self.tick))]:
            context.start()
            self.addCleanup(context.stop)

    def sensor_tick(self):
        self.quality['observed_at_sec'] = 100 + self.elapsed
        self.quality['stable_scans'] += 1
        self.a.samples['localization_status'] = (self.quality, self.elapsed)
        self.a.local_alignment_costmap = grid(100 + self.elapsed, 'odom')
        self.a.resume_global_costmap = grid(100 + self.elapsed)

    async def tick(self, dt):
        self.elapsed = round(self.elapsed + dt, 6)
        self.sensor_tick()
        self.update()

    def previous(self, previous, status):
        db = self.a.path_budget_store
        db.accept(previous)
        db.finish(previous, status, {'physicalStopConfirmed':True})

    async def test_interrupt_requires_new_grids_and_stable_scans_before_plan(self):
        self.previous(step(1), 'CANCELLED')
        self.previous(step(1, 'other'), 'SUCCEEDED')
        def delay_grid():
            if self.elapsed < 1.4:
                self.a.resume_global_costmap = grid(100.)
                self.a.execute.assert_not_awaited()
        self.update = delay_grid
        self.assertEqual(await self.a.perform(step()), 'fresh plan')
        self.assertGreaterEqual(self.elapsed, 1.4)
        self.a.execute.assert_awaited_once()
        self.assertIsNone(self.a.navigation_plan_receipt)
        self.assertIsNone(self.a.latest_navigation_path)

    async def test_no_wait_on_initial_move_successful_round_or_nonpatrol(self):
        await self.a.perform(step(1))
        self.previous(step(1), 'SUCCEEDED')
        for arg in (step(1), step(), step(2, 'other', 'ESCORT')):
            await self.a.perform(arg)
        self.assertEqual(0, self.elapsed)
        self.a.hold_navigation_velocity.assert_not_called()

    async def test_cancelled_observation_before_first_visit_at_next_endpoint(self):
        previous = dict(step(1), stepType='EXECUTE_SENSING', stepId='sense', params=dict(sensing_type='PATROL_FALL'))
        self.previous(previous, 'CANCELLED')
        self.previous(dict(previous, visitNo=2, jobStepId='sense2', operationKey='sense2'), 'SUCCEEDED')
        patrol_resume.remember_pause(self.a, previous)
        target = dict(step(1), jobStepId='next', operationKey='next', stepId='next-definition')
        self.state['map_pose']['value']['x_m'] += .4
        with self.assertRaises(StepError) as caught:
            await self.a.perform(target)
        self.assertEqual(caught.exception.details['causeCode'], 'POSE_RESEED_REQUIRED')
        self.a.execute.assert_not_awaited()

    async def test_missing_data_never_releases_motion_or_reuses_old_plan(self):
        for reason, change in (
                ('WAIT_STABLE_SCANS', lambda: self.quality.update(stable_scans=1)),
                ('WAIT_LOCAL_COSTMAP', lambda: setattr(self.a, 'local_alignment_costmap', grid(99.))),
                ('WAIT_GLOBAL_COSTMAP', lambda: setattr(self.a, 'resume_global_costmap', grid(100+self.elapsed,'other'))),
                ('WAIT_SCAN_AMCL', lambda: self.quality['metrics'].update(pose_age_sec=3.)),
                ('WAIT_STATIONARY', lambda: self.state['odom_speed'].update(value=.1)),
                ('WAIT_LOCALIZATION', lambda: self.state['map_pose'].update(fresh=False))):
            with self.subTest(reason=reason):
                self.update = change
                with self.assertRaises(StepError) as caught:
                    await self.a.perform(step())
                self.assertEqual(caught.exception.details['causeCode'], reason)
                self.a.execute.assert_not_awaited()
                self.a.hold_navigation_velocity.assert_called()

    async def test_uncommanded_drift_requires_reseed(self):
        patrol_resume.remember_pause(self.a, step(1))
        self.state['map_pose']['value']['yaw_rad'] = math.radians(-63.5)
        with self.assertRaises(StepError) as caught:
            await self.a.perform(step())
        self.assertEqual(caught.exception.code, 'LOCALIZATION_LOST')
        self.assertEqual(caught.exception.details['causeCode'], 'POSE_RESEED_REQUIRED')
        self.assertEqual(self.a.pose_reseed_revision, 2)
        self.a.execute.assert_not_awaited()

    async def test_heading_wrap_and_reinitialized_pose(self):
        self.state['map_pose']['value']['yaw_rad'] = math.pi - .02
        patrol_resume.remember_pause(self.a, step(1))
        self.state['map_pose']['value']['yaw_rad'] = -math.pi + .02
        await self.a.perform(step())
        self.a.active_navigation_context['initialization_revision'] = 3
        self.state['localization']['initialization_revision'] = 3
        self.state['map_pose']['value']['yaw_rad'] = 0.
        await self.a.perform(step())
        self.assertEqual(self.a.execute.await_count, 2)

    async def test_cancel_during_wait_propagates_without_moving(self):
        def cancel():
            raise asyncio.CancelledError()
        self.update = cancel
        with self.assertRaises(asyncio.CancelledError):
            await self.a.perform(step())
        self.a.execute.assert_not_awaited()

    async def test_changed_navigation_context_stops_before_motion(self):
        self.a._navigation_context.side_effect = StepError('LOCALIZATION_REVISION_CHANGED')
        with self.assertRaises(StepError) as caught:
            await self.a.perform(step())
        self.assertEqual(caught.exception.code, 'LOCALIZATION_REVISION_CHANGED')
        self.a.execute.assert_not_awaited()

    async def test_path_unavailable_preserved(self):
        self.a.execute.side_effect = StepError('PATH_UNAVAILABLE')
        with self.assertRaises(StepError) as caught:
            await self.a.perform(step())
        self.assertEqual(caught.exception.code, 'PATH_UNAVAILABLE')
        self.a.execute.assert_awaited_once()


if __name__ == '__main__':
    unittest.main()
