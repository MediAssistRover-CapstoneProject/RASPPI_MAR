"""Device SOS delivery when the local voice listener recognizes a request."""
import asyncio
import json
import logging
import shutil
import sqlite3
import uuid
from contextlib import closing
from pathlib import Path

from .be_token import write_private
from .contracts import StepError
from .store import utcnow


def _claim_wait_prompt(incident_id, directory):
    # The voice receipt and the media event can arrive in either order.
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    with closing(sqlite3.connect(directory / 'sos-prompts.sqlite', timeout=1)) as db, db:
        db.execute('CREATE TABLE IF NOT EXISTS prompts (incident TEXT NOT NULL UNIQUE)')
        claimed = db.execute('INSERT OR IGNORE INTO prompts VALUES (?)', (incident_id,)).rowcount
        db.execute('DELETE FROM prompts WHERE rowid <= (SELECT MAX(rowid) - 64 FROM prompts)')
        return bool(claimed)


async def announce_sos_wait(speech, incident_id):
    from .media_runtime import audio_reserved
    from .speech import SpeechPlayer

    if not speech.get('enabled') or audio_reserved():
        return
    try:
        key = str(uuid.UUID(incident_id))
        directory = Path.home() / '.local' / 'state' / 'mediassist'
        if not await asyncio.to_thread(_claim_wait_prompt, key, directory):
            return
        # Prefer local speech while preserving installations provisioned only for BE TTS.
        player = SpeechPlayer({**speech, 'engine': 'espeak-ng'} if shutil.which('espeak-ng') else speech)
        data = dict(text='Tôi đã gửi yêu cầu trợ giúp. Xin vui lòng chờ nhân viên y tế tiếp nhận.',
                    language_code='vi', speed_wpm=150)
        playback = asyncio.create_task(player.speak(dict(data=data), playback_guard=lambda: not audio_reserved()))
        try:
            while not playback.done():
                await asyncio.wait({playback}, timeout=.15)
                if audio_reserved():
                    return
            await playback
        finally:
            if not playback.done():
                playback.cancel()
            await asyncio.gather(playback, return_exceptions=True)
    except (OSError, sqlite3.Error, StepError, ValueError, TypeError) as error:
        logging.warning('SOS_WAIT_PROMPT_UNAVAILABLE code=%s', getattr(error, 'code', type(error).__name__))


class VoiceSos:
    def __init__(self, be, marker):
        self.be = be
        self.marker = marker
        self.lock = asyncio.Lock()

    async def submit(self):
        async with self.lock:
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
                delay = min(delay*2, 30) if pending and not sent else 3
            except OSError as error:
                logging.warning('VOICE_SOS_PENDING code=%s', type(error).__name__)
                delay = 30
