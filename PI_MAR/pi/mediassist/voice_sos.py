"""Device SOS delivery when the local voice listener recognizes a request."""
import asyncio
import json
import logging
import sqlite3
import uuid
from contextlib import closing
from pathlib import Path

from .be_token import write_private
from .contracts import StepError
from .sos_phrases import recording_path, sos_text
from .store import utcnow


def _claim_wait_prompt(incident_id, directory, phase='WAITING', session_id=None):
    # The voice receipt and the media event can arrive in either order.
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    with closing(sqlite3.connect(directory / 'sos-prompts.sqlite', timeout=1)) as db, db:
        db.execute('CREATE TABLE IF NOT EXISTS prompts (incident TEXT NOT NULL UNIQUE)')
        # Retain the original key used by the worker and voice receipt. A late
        # receipt must not start a waiting message after a terminal notice.
        key = incident_id
        if phase != 'WAITING':
            db.execute('INSERT OR IGNORE INTO prompts VALUES (?)', (incident_id,))
            if phase != 'REMINDER':
                db.execute('INSERT OR IGNORE INTO prompts VALUES (?)', (incident_id + ':stop-wait',))
            if phase == 'STOP_WAIT':
                db.execute('DELETE FROM prompts WHERE rowid <= (SELECT MAX(rowid) - 64 FROM prompts)')
                return False
            if phase == 'ACKNOWLEDGED':
                session_id = None  # Acknowledgment belongs to the incident, not a retry call.
            key = f'{incident_id}:{session_id or "-"}:{phase}'
        claimed = db.execute('INSERT OR IGNORE INTO prompts VALUES (?)', (key,)).rowcount
        db.execute('DELETE FROM prompts WHERE rowid <= (SELECT MAX(rowid) - 64 FROM prompts)')
        return bool(claimed)


def stop_sos_wait(incident_id):
    """Invalidate even a pending voice/worker receipt when MONITOR takes over."""
    try:
        _claim_wait_prompt(str(uuid.UUID(str(incident_id))),
                           Path.home() / '.local' / 'state' / 'mediassist', 'STOP_WAIT')
    except (ValueError, OSError, sqlite3.Error) as error:
        logging.warning('SOS_WAIT_STOP_UNAVAILABLE code=%s', type(error).__name__)


def _wait_guard(directory, incident):
    # Check the file timestamp while waiting for the audio lock. Query SQLite
    # only on a change, never hold a transaction during synthesis or playback.
    path = directory / 'sos-prompts.sqlite'
    last = None
    stopped = False

    def superseded():
        nonlocal last, stopped
        try:
            stamp = path.stat().st_mtime_ns
            if not stopped and stamp != last:
                with closing(sqlite3.connect(path, timeout=0)) as db:
                    stopped = db.execute('SELECT 1 FROM prompts WHERE incident=?',
                                         (incident + ':stop-wait',)).fetchone() is not None
                last = stamp
        except (OSError, sqlite3.Error):
            pass  # A concurrent writer may be committing. Recheck on the next tick.
        return stopped

    return superseded


def _recording(phase, fall):
    try:
        return recording_path(phase, fall).read_bytes()
    except OSError:
        # Existing source-only installations may not have the audio bundle.
        return None


async def _play_notice(player, params, interrupted, recording):
    # Hold the same deduplication claim across one transient failure. Retrying
    # after aplay starts could replay a sentence the patient already heard.
    started = False

    def mark_started():
        nonlocal started
        started = True

    for attempt in range(2):
        if interrupted():
            return
        try:
            options = dict(playback_guard=lambda: not interrupted(), on_playback_start=mark_started)
            if recording:
                await player.play_wav(recording, **options)
            else:
                await player.speak(params, **options)
            return 'wav' if recording else 'espeak-ng'
        except (OSError, StepError) as error:
            transient = isinstance(error, OSError) or error.retryable or error.code == 'AUDIO_SYNTHESIS_FAILED'
            if recording and getattr(error, 'code', None) == 'TTS_WAV_FORMAT_UNSUPPORTED':
                recording = None
                transient = True
            if attempt or started or not transient or interrupted():
                raise
            logging.warning('SOS_PROMPT_RETRY kind=%s', params['prompt_key'])
            await asyncio.sleep(.25)


async def announce_sos_wait(speech, incident_id, *, fall=False, set_prompt=None,
                            phase='WAITING', session_id=None, confirmed=None):
    from .media_runtime import audio_reserved, yield_wake_for_prompt
    from .speech import SpeechPlayer

    superseded = None
    def interrupted():
        return (audio_reserved() or (confirmed is not None and confirmed.is_set())
                or (superseded is not None and superseded()))

    if not speech.get('enabled') or interrupted():
        return
    reserved = False
    try:
        if phase != 'UNCONFIRMED':
            key = str(uuid.UUID(str(incident_id)))
            if session_id is not None:
                session_id = str(uuid.UUID(str(session_id)))
            directory = Path.home() / '.local' / 'state' / 'mediassist'
            if not await asyncio.to_thread(_claim_wait_prompt, key, directory, phase, session_id):
                return
            if phase == 'WAITING':
                superseded = _wait_guard(directory, key)
        if interrupted():
            return
        # The local wake listener owns the same ALSA lock. Ask it to yield
        # just for this announcement, without disturbing an ASSIST call.
        if set_prompt is not None:
            set_prompt(True)
            reserved = True
        # The normal conversation engine can be remote. These prompts must
        # still work during an outage, without a cloud key or a synthesis API.
        recording = await asyncio.to_thread(_recording, phase, fall)
        player = SpeechPlayer({**speech, 'engine': 'espeak-ng'})
        prompt_key = ('FALL_REVIEW_' if fall else 'SOS_') + ('WAIT' if phase == 'WAITING' else phase)
        data = dict(text=sos_text(phase, fall), language_code='vi', speed_wpm=150)
        params = dict(action='SPEAK', prompt_key=prompt_key, data=data)
        with yield_wake_for_prompt():
            playback = asyncio.create_task(_play_notice(player, params, interrupted, recording))
            deadline = asyncio.get_running_loop().time() + 12
            try:
                while not playback.done():
                    await asyncio.wait({playback}, timeout=.1)
                    if interrupted():
                        return
                    if asyncio.get_running_loop().time() >= deadline:
                        raise asyncio.TimeoutError()
                source = await playback
                if source:
                    logging.info('SOS_WAIT_PROMPT_COMPLETED kind=%s source=%s', prompt_key, source)
            finally:
                if not playback.done():
                    playback.cancel()
                await asyncio.gather(playback, return_exceptions=True)
    except (OSError, sqlite3.Error, StepError, ValueError, TypeError, asyncio.TimeoutError) as error:
        logging.warning('SOS_WAIT_PROMPT_UNAVAILABLE code=%s', getattr(error, 'code', type(error).__name__))
    finally:
        if reserved:
            set_prompt(False)


class VoiceSos:
    def __init__(self, be, marker):
        self.be = be
        self.marker = marker
        self.lock = asyncio.Lock()
        self.confirmed = asyncio.Event()

    async def submit(self):
        async with self.lock:
            self.confirmed.clear()
            if not self.marker.exists():
                event_id = str(uuid.uuid4())
                envelope = dict(protocolVersion='1.0', messageId=event_id, operationKey='voice-sos-'+event_id,
                                correlationId=event_id, robotId=self.be.cfg['robot_id'],
                                producerSessionId=event_id, sequenceNo=1, messageType='EMERGENCY_SOS',
                                occurredAt=utcnow(), payload=dict(severity='CRITICAL',
                                description='Người dùng yêu cầu SOS bằng giọng nói trên robot.'))
                write_private(self.marker, json.dumps(envelope, ensure_ascii=False))
            return await self._deliver()

    async def _deliver(self):
        try:
            envelope = json.loads(self.marker.read_text(encoding='utf-8'))
            if (envelope['robotId'] != self.be.cfg['robot_id'] or envelope['messageType'] != 'EMERGENCY_SOS'
                    or envelope['operationKey'] != 'voice-sos-'+str(uuid.UUID(envelope['messageId']))):
                raise ValueError('Invalid SOS receipt identity')
        except (KeyError, TypeError, ValueError):
            logging.error('VOICE_SOS_PENDING_INVALID')
            return False
        try:
            incident = await asyncio.to_thread(self.be.emergency_sos, envelope)
        except (StepError, OSError) as error:
            code = getattr(error, 'code', type(error).__name__)
            if isinstance(error, StepError) and not error.retryable and code != 'MAP_UPLOAD_AUTH_REFRESH_FAILED':
                logging.warning('VOICE_SOS_REJECTED code=%s event=%s', code, envelope['messageId'])
                self.marker.unlink(missing_ok=True)
            else:
                logging.warning('VOICE_SOS_PENDING code=%s event=%s', code, envelope['messageId'])
            return False
        self.confirmed.set()
        self.marker.unlink(missing_ok=True)
        logging.info('VOICE_SOS_SENT event=%s incident=%s', envelope['messageId'], incident)
        return incident

    async def retry_pending(self):
        delay = 3
        while True:
            await asyncio.sleep(delay)
            try:
                async with self.lock:
                    pending = self.marker.exists()
                    sent = await self._deliver() if pending else False
                if sent:
                    await announce_sos_wait(self.be.cfg.get('speech', {}), sent)
                delay = min(delay*2, 30) if pending and not sent else 3
            except OSError as error:
                logging.warning('VOICE_SOS_PENDING code=%s', type(error).__name__)
                delay = 30
