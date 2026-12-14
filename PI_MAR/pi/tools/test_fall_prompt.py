"""Offline fall receipts, deduplication and speaker ownership. No camera or speaker."""
import asyncio
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, call, patch
from uuid import uuid4

from mediassist.contracts import StepError
from mediassist.patrol_fall import PatrolFallObserver
from mediassist.voice_sos import announce_sos_wait


class FallPromptTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.home = tempfile.TemporaryDirectory()
        self.addCleanup(self.home.cleanup)
        self.speech = {'enabled': True}
        self.incident = str(uuid4())
        self.event = {'eventId': str(uuid4())}
        self.receipt = dict(detectionEventId=self.event['eventId'], incidentId=self.incident)
        self.worker = SimpleNamespace(set_handover_prompt=Mock())
        self.observer = object.__new__(PatrolFallObserver)
        self.observer.fall_prompt_task = None
        self.observer.monitor_worker = self.worker
        self.observer.be = SimpleNamespace(cfg={'speech': self.speech}, request=Mock())
        self.speak = AsyncMock()
        for p in [patch('mediassist.voice_sos.Path.home', return_value=Path(self.home.name)),
                  patch('mediassist.voice_sos._recording', return_value=None),
                  patch('mediassist.speech.SpeechPlayer.speak', self.speak),
                  patch('mediassist.media_runtime.audio_reserved', return_value=False)]:
            p.start()
            self.addCleanup(p.stop)

    async def test_checkpoint_does_not_wait_for_audio_and_reports_review(self):
        started = asyncio.Event()
        finish = asyncio.Event()

        async def hold(*args, **kwargs):
            started.set()
            await finish.wait()

        self.speak.side_effect = hold
        self.observer.be.request.side_effect = lambda path, body: json.dumps(
            dict(self.receipt, detectionEventId=body['eventId'])).encode()
        with self.assertRaises(StepError) as error:
            await asyncio.wait_for(self.observer.report({'jobStepId': 'check'},
                {'confidence': .95, 'algorithm': 'test'}, 'captured'), 1.)
        self.assertEqual(error.exception.code, 'PATROL_FALL_REVIEW_REQUIRED')
        await asyncio.wait_for(started.wait(), 1.)
        self.assertFalse(self.observer.fall_prompt_task.done())
        finish.set()
        await self.observer.fall_prompt_task
        self.assertEqual(self.speak.await_args.args[0]['prompt_key'], 'FALL_REVIEW_WAIT')
        self.assertEqual(self.worker.set_handover_prompt.call_args_list, [call(True), call(False)])

    async def test_continuous_depth_binding_and_same_incident_spoken_once(self):
        pending = Mock()
        self.observer.be.request.return_value = json.dumps(self.receipt).encode()
        await self.observer.send_alert(self.event, 'track', 1, pending)
        pending.accepted.assert_called_once_with(self.event, self.observer.be.request.return_value, 'track', 1)
        await self.observer.fall_prompt_task
        self.observer.queue_fall_prompt(self.event, dict(self.receipt, duplicate=True))
        await self.observer.fall_prompt_task
        self.speak.assert_awaited_once()
        self.assertIn('nghi ngã', self.speak.await_args.args[0]['data']['text'])

    async def test_malformed_coalesced_rejected_and_disabled_do_not_speak(self):
        for raw in [b'', {}, dict(self.receipt, incidentId='invalid'),
                    dict(self.receipt, detectionEventId=str(uuid4()))]:
            self.observer.queue_fall_prompt(self.event, raw)
        self.observer.be.request.side_effect = OSError()
        with self.assertRaises(OSError):
            await self.observer.send_alert(self.event, None, None, Mock())
        self.speech['enabled'] = False
        self.observer.queue_fall_prompt(self.event, self.receipt)
        self.assertIsNone(self.observer.fall_prompt_task)
        self.speak.assert_not_awaited()

    async def test_assist_has_priority_before_and_during_audio(self):
        with patch('mediassist.media_runtime.audio_reserved', return_value=True):
            self.observer.queue_fall_prompt(self.event, self.receipt)
            await self.observer.fall_prompt_task
        self.speak.assert_not_awaited()
        self.worker.set_handover_prompt.assert_not_called()
        playing = asyncio.Event()
        canceled = asyncio.Event()

        async def hold(*args, **kwargs):
            playing.set()
            try:
                await asyncio.Event().wait()
            finally:
                canceled.set()

        self.speak.side_effect = hold
        with patch('mediassist.media_runtime.audio_reserved', side_effect=playing.is_set):
            self.observer.queue_fall_prompt(self.event, self.receipt)
            await asyncio.wait_for(self.observer.fall_prompt_task, 1.)
        self.assertTrue(canceled.is_set())
        self.assertEqual(self.worker.set_handover_prompt.call_args_list, [call(True), call(False)])

    async def test_existing_voice_sos_includes_speech_contract_and_deduplicates(self):
        await asyncio.gather(*(announce_sos_wait(self.speech, self.incident) for _ in range(2)))
        self.speak.assert_awaited_once()
        self.assertEqual(self.speak.await_args.args[0]['prompt_key'], 'SOS_WAIT')
