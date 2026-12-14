"""Patient announcements across voice, fall detection and the media SSE client."""
import asyncio
import io
import wave
from datetime import datetime, timedelta, timezone
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, Mock, patch
from uuid import uuid4

from mediassist.contracts import StepError
from mediassist.media_bridge import Bridge, parse_time, sos_notice
from mediassist.voice_runtime import VoiceRuntime
from mediassist.voice_sos import announce_sos_wait
from mediassist.sos_phrases import recording_path, recordings


class OfflineAnnouncementTests(unittest.IsolatedAsyncioTestCase):
    async def test_every_phrase_plays_with_no_tts_or_network(self):
        with tempfile.TemporaryDirectory() as home, \
             patch('mediassist.voice_sos.Path.home', return_value=Path(home)), \
             patch('mediassist.speech.SpeechPlayer.speak', new=AsyncMock()) as synth, \
             patch('mediassist.speech.shutil.which', side_effect=lambda p: '/usr/bin/aplay' if p == 'aplay' else None), \
             patch('mediassist.speech.SpeechPlayer.process', new=AsyncMock()) as play:
            cfg = dict(enabled=True, device='null', engine='be-tts')
            for phase, fall in recordings():
                with self.subTest(phase=phase, fall=fall):
                    play.reset_mock()
                    await announce_sos_wait(cfg, str(uuid4()), fall=fall, phase=phase)
                    play.assert_awaited_once()
                    argv, raw = play.await_args.args
                    self.assertEqual(argv[0], '/usr/bin/aplay')
                    self.assertEqual(raw, recording_path(phase, fall).read_bytes())
                    with wave.open(io.BytesIO(raw)) as audio:
                        self.assertEqual(audio.getnchannels(), 1)
                        self.assertTrue(0 < audio.getnframes() / audio.getframerate() < 12)
            synth.assert_not_awaited()


class SosAudioTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        home = tempfile.TemporaryDirectory()
        self.addCleanup(home.cleanup)
        self.speak = AsyncMock()
        for p in (patch('mediassist.voice_sos.Path.home', return_value=Path(home.name)),
                  patch('mediassist.voice_sos._recording', return_value=None),
                  patch('mediassist.media_runtime.audio_reserved', return_value=False),
                  patch('mediassist.speech.SpeechPlayer.speak', self.speak)):
            p.start()
            self.addCleanup(p.stop)
        self.bridge = object.__new__(Bridge)
        self.bridge.prompt = self.bridge.prompt_key = None
        self.bridge.queue = asyncio.Queue(maxsize=1)
        self.bridge.worker = {'speech': {'enabled': True, 'sos_reminder_sec': 0}}
        self.bridge.client = SimpleNamespace(current=AsyncMock())
        self.addAsyncCleanup(self.bridge.sync_prompt, {})
        self.iid, self.sid = str(uuid4()), str(uuid4())

    def snapshot(self, phase='WAITING', fall=False):
        now = datetime.now(timezone.utc)
        mode = 'MONITOR' if fall else 'ASSIST'
        state = dict(WAITING='RINGING', NO_ANSWER='EXPIRED', DECLINED='ENDED',
                     UNAVAILABLE='FAILED').get(phase, phase)
        shared = dict(incidentId=self.iid, sessionId=self.sid, state=state, mode=mode)
        status = dict(**shared, incidentType='AI_SUSPECTED_FALL' if fall else 'SOS', phase=phase,
                      ringDeadline=(now+timedelta(seconds=60)).isoformat())
        live = state in ('RINGING', 'ACTIVE', 'CONNECTING', 'RECONNECTING')
        return dict(enabled=True, session=dict(**shared, createdAt=now.isoformat()) if live else None,
                    sosStatus=status)

    def keys(self):
        return [call.args[0]['prompt_key'] for call in self.speak.await_args_list]

    async def send(self, snapshot):
        await self.bridge.sync_prompt(snapshot)
        if self.bridge.prompt:
            await asyncio.wait_for(asyncio.shield(self.bridge.prompt), 1)

    async def test_button_timeout_reconnect_and_late_voice_receipt(self):
        await self.send(self.snapshot())
        await self.send(self.snapshot('NO_ANSWER'))
        await self.send({'session': None})
        await self.send(self.snapshot('NO_ANSWER'))
        await announce_sos_wait(self.bridge.worker['speech'], self.iid)
        self.assertEqual(self.keys(), ['SOS_WAIT', 'SOS_NO_ANSWER'])
        self.assertIn('trả lời cuộc gọi', self.speak.await_args.args[0]['data']['text'])

    async def test_fall_review_is_not_a_phone_call(self):
        await announce_sos_wait(self.bridge.worker['speech'], self.iid, fall=True)
        await self.send(self.snapshot(fall=True))
        await self.send(self.snapshot('NO_ANSWER', fall=True))
        self.assertEqual(self.keys(), ['FALL_REVIEW_WAIT', 'FALL_REVIEW_NO_ANSWER'])
        self.assertIn('camera', self.speak.await_args.args[0]['data']['text'])

    async def test_absent_staff_without_media_and_failure_have_different_wording(self):
        await self.send(dict(enabled=False, session=None,
                             sosStatus=dict(incidentId=self.iid, incidentType='SOS', phase='NO_RESPONDER')))
        await announce_sos_wait(self.bridge.worker['speech'], self.iid)
        await self.send(self.snapshot('DECLINED'))
        self.sid = str(uuid4())
        await self.send(self.snapshot('UNAVAILABLE'))
        self.assertEqual(self.keys(), ['SOS_NO_RESPONDER', 'SOS_DECLINED', 'SOS_UNAVAILABLE'])

    async def test_accept_cancels_in_flight_speech(self):
        playing = asyncio.Event()
        ended = asyncio.Event()
        async def hold(*args, **kwargs):
            playing.set()
            try:
                await asyncio.Future()
            finally:
                ended.set()
        self.speak.side_effect = hold
        await self.bridge.sync_prompt(self.snapshot())
        await asyncio.wait_for(playing.wait(), 1)
        await self.send(self.snapshot('CONNECTING'))
        self.assertTrue(ended.is_set())
        self.assertIsNone(self.bridge.prompt)

    async def test_monitor_preempts_a_wait_in_a_different_worker(self):
        playing = asyncio.Event()
        async def hold(*args, **kwargs):
            playing.set()
            await asyncio.Future()
        self.speak.side_effect = hold
        worker = asyncio.create_task(announce_sos_wait(self.bridge.worker['speech'], self.iid, fall=True))
        await asyncio.wait_for(playing.wait(), 1)
        await self.send(self.snapshot('ACTIVE', fall=True))
        await asyncio.wait_for(worker, 1)
        await announce_sos_wait(self.bridge.worker['speech'], self.iid, fall=True)
        self.speak.assert_awaited_once()

    async def test_newest_ack_is_spoken_once_after_timeout_or_during_monitor(self):
        now = datetime.now(timezone.utc)
        snapshot = self.snapshot('NO_ANSWER', fall=True)
        snapshot['sosStatus'].update(endedAt=(now-timedelta(seconds=85)).isoformat(),
                                     acknowledgedAt=now.isoformat())
        await self.send(snapshot)
        self.sid = str(uuid4())
        monitor = self.snapshot('ACTIVE', fall=True)
        monitor['sosStatus']['acknowledgedAt'] = now.isoformat()
        await self.send(monitor)
        self.assertEqual(self.keys(), ['FALL_REVIEW_ACKNOWLEDGED'])
        snapshot['sosStatus']['endedAt'] = (now+timedelta(seconds=1)).isoformat()
        self.assertEqual(sos_notice(snapshot)[2], 'NO_ANSWER')
        monitor['sosStatus']['acknowledgedAt'] = (now-timedelta(seconds=80)).isoformat()
        self.assertIsNone(sos_notice(monitor))
        assist = self.snapshot('CONNECTING')
        assist['sosStatus']['acknowledgedAt'] = now.isoformat()
        self.assertIsNone(sos_notice(assist))

    async def test_one_reminder_only_after_rechecking_the_session(self):
        self.bridge.worker['speech']['sos_reminder_sec'] = 20
        waiting = self.snapshot()
        self.bridge.client.current.return_value = waiting
        with patch('mediassist.media_bridge.asyncio.sleep', new=AsyncMock()):
            await self.send(waiting)
            await self.send(waiting)
            self.assertEqual(self.keys(), ['SOS_WAIT', 'SOS_REMINDER'])
            self.bridge.client.current.assert_awaited_once()
            self.iid, self.sid = str(uuid4()), str(uuid4())
            self.bridge.client.current.return_value = self.snapshot('ACTIVE')
            await self.send(self.snapshot())
            self.assertEqual(self.keys(), ['SOS_WAIT', 'SOS_REMINDER', 'SOS_WAIT'])
            self.assertTrue(self.bridge.queue.full())

    def test_only_explicit_status_drives_notice(self):
        for phase in ('CONNECTED', 'ENDED', 'CLOSED', 'ACTIVE', 'CONNECTING', 'RECONNECTING'):
            self.assertIsNone(sos_notice(self.snapshot(phase)))
        waiting = self.snapshot()
        self.assertIsNone(sos_notice(dict(waiting, session=None)))
        self.assertIsNone(sos_notice(dict(enabled=True, session=None)))
        waiting.pop('sosStatus')
        self.assertEqual(sos_notice(waiting), (self.iid, False, 'WAITING', self.sid))

    def test_java_nanoseconds_in_deadline_on_pi_python(self):
        self.assertEqual(parse_time('2026-12-14T10:15:00.123456789Z'),
                         parse_time('2026-12-14T10:15:00.123456+00:00'))

    async def test_retry_transient_synthesis_only_before_playback(self):
        self.speak.side_effect = [StepError('AUDIO_SYNTHESIS_FAILED'), None]
        await self.send(self.snapshot())
        self.assertEqual(self.keys(), ['SOS_WAIT', 'SOS_WAIT'])
        async def begun(*args, **kwargs):
            kwargs['on_playback_start']()
            raise OSError('playback interrupted')
        self.speak.side_effect = begun
        await self.send(self.snapshot('NO_ANSWER'))
        self.assertEqual(self.keys().count('SOS_NO_ANSWER'), 1)

    async def test_pending_delivery_success_stops_unconfirmed_announcement(self):
        confirmed, playing = asyncio.Event(), asyncio.Event()
        async def hold(*args, **kwargs):
            playing.set()
            await asyncio.Future()
        self.speak.side_effect = hold
        task = asyncio.create_task(announce_sos_wait(self.bridge.worker['speech'], None,
                                   phase='UNCONFIRMED', confirmed=confirmed))
        await asyncio.wait_for(playing.wait(), 1)
        confirmed.set()
        await asyncio.wait_for(task, 1)
        self.assertEqual(self.keys(), ['SOS_UNCONFIRMED'])

    async def test_wake_yields_before_an_admission_request(self):
        runtime = object.__new__(VoiceRuntime)
        runtime.reader = Mock()
        runtime.report = Mock()
        with patch('mediassist.media_runtime.sos_prompt_active', return_value=True):
            self.assertFalse(runtime.available(wake=True))
            self.assertEqual(await runtime.guarded(asyncio.sleep(2), wake=True), (False, None))
        runtime.reader.read.assert_not_called()
