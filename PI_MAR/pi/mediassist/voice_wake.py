"""Speech/noise gating for wake capture; bounded RAM, no audio files."""
import array
import asyncio
from collections import Counter, deque
import logging
import math
import shutil
import sys
import time
import uuid
from .contracts import StepError
from .speech import audio_device

SAMPLE_RATE = 16000
FRAME_SECONDS = .03
FRAME_BYTES = int(SAMPLE_RATE * FRAME_SECONDS) * 2


class PcmConditioner:
    """One-pole high-pass for DC/low-frequency rumble, never source separation.

    Retain filter state across 30 ms frames so frame boundaries do not click.
    Speech above the cut-off keeps its waveform; no blanket gain/noise gate
    clips the quiet initial consonants before the speech detector sees them.
    """
    def __init__(self,cutoff_hz=70):
        self.previous_input=0.;self.previous_output=0.
        self.coefficient=math.exp(-2*math.pi*cutoff_hz/SAMPLE_RATE)

    def process(self,frame):
        samples=array.array('h',frame)
        if sys.byteorder!='little':samples.byteswap()
        for index,value in enumerate(samples):
            filtered=self.coefficient*(self.previous_output+value-self.previous_input)
            self.previous_input=value;self.previous_output=filtered
            samples[index]=max(-32768,min(32767,round(filtered)))
        if sys.byteorder!='little':samples.byteswap()
        return samples.tobytes()


class PatrolNoiseFilter:
    """Attenuate persistent low-frequency tones in the local patrol decoder only.

    30 ms windows overlap by half. No microphone recording is retained.
    Keep the original frame unless a stable, loud, narrow peak is present.
    """
    def __init__(self):
        import numpy as np
        self.np = np
        self.hop = FRAME_BYTES // 4
        self.window = np.sqrt(np.hanning(2*self.hop + 1)[:-1])
        self.clear()

    def clear(self):
        self.tail = self.np.zeros(self.hop)
        self.overlap = self.np.zeros(self.hop)
        self.history = deque(maxlen=50)
        self.floor = None
        self.count = 0

    def process(self, frame):
        np = self.np
        samples = np.frombuffer(frame, dtype='<i2').astype(float)
        output = []
        for part in (samples[:self.hop], samples[self.hop:]):
            spectrum = np.fft.rfft(np.concatenate((self.tail,part))*self.window)
            self.tail = part
            power = np.abs(spectrum)
            self.history.append(power)
            if self.count%8 == 0 and len(self.history) >= 32:
                # Estimate a persistent component over the last 0.5–0.75 s.
                floor = np.partition(np.stack(self.history),10,axis=0)[10]
                peak = floor[2:14].max()
                self.floor = floor if peak > 20000 and peak > 8*np.median(floor[2:]) else None
            self.count += 1
            if self.floor is not None:
                spectrum *= np.clip(1.-1.8*self.floor/np.maximum(1.,power),.04,1.)
            data = np.fft.irfft(spectrum)*self.window
            output.append(data[:self.hop]+self.overlap)
            self.overlap = data[self.hop:]
        if self.floor is None:
            return frame
        return np.clip(np.concatenate(output),-32768,32767).astype('<i2').tobytes()


class WakeSegmenter:
    """Require speech above the background; loud non-speech cannot trigger alone.

    A single mono channel cannot identify or isolate the loudest speaker. The
    energy margin only prefers speech that stands out from the ambient noise.
    """
    def __init__(self, settings, detector=None, *, patrol_busy=None):
        self.minimum = settings.get('vad_threshold', .004)
        silence = settings.get('silence_sec', .65)
        seconds = settings.get('max_seconds', 4)
        margin = settings.get('noise_margin_db', 6.)
        mode = settings.get('vad_mode', 2)
        filtered=settings.get('noise_filter_enabled',True)
        cutoff=settings.get('highpass_hz',70)
        window = settings.get('patrol_window_sec', 1.5)
        if (not self.valid_number(self.minimum, .002, .1)
                or not self.valid_number(silence, .3, 1)
                or type(seconds) is not int or not 2 <= seconds <= 4
                or not self.valid_number(margin, 3, 20)
                or type(mode) is not int or not 0 <= mode <= 3
                or type(filtered) is not bool or not self.valid_number(cutoff,40,150)
                or not self.valid_number(window, .9, 1.8)):
            raise StepError('VOICE_WAKE_CONFIG_INVALID')
        if detector is None:
            try:
                import webrtcvad
            except ImportError:
                raise StepError('VOICE_VAD_DEPENDENCY_MISSING',
                                'Install the pinned webrtcvad-wheels dependency') from None
            detector = webrtcvad.Vad(mode)
        self.detector = detector
        self.margin = 10 ** (margin / 20)
        self.silence_frames = math.ceil(silence / FRAME_SECONDS)
        self.frame_limit = int(seconds / FRAME_SECONDS)
        self.patrol_busy = patrol_busy
        self.window_frames = round(window / FRAME_SECONDS)
        self.second_window_end = min(self.window_frames + self.window_frames // 2, self.frame_limit - 1)
        self.noise = deque(maxlen=67)
        self.noise_floor = self.minimum / self.margin
        self.last_report = 0.
        self.counts = dict(short=0, overlong=0)
        self.conditioner=PcmConditioner(cutoff) if filtered else None
        self.reset()

    @staticmethod
    def valid_number(value, low, high):
        return type(value) in (int, float) and math.isfinite(value) and low <= value <= high

    def reset(self):
        # Retain only numeric noise estimates between captures, never old audio.
        self.lead = deque(maxlen=10)
        self.onset = deque(maxlen=3)
        self.frames = []
        self.voiced = self.quiet = self.clipped = 0
        self.peak = 0.
        self.wait_for_quiet = False
        self.first_window_voiced = None

    def push(self, frame):
        if len(frame) != FRAME_BYTES:
            raise StepError('VOICE_MIC_STREAM_FAILED')
        self.utterance_ended = False
        original=array.array('h',frame)
        if sys.byteorder!='little':original.byteswap()
        peak=max(abs(value) for value in original)/32768.
        if self.conditioner:frame=self.conditioner.process(frame)
        samples = array.array('h', frame)
        if sys.byteorder != 'little':
            samples.byteswap()
        level = math.sqrt(sum(value * value for value in samples) / len(samples)) / 32768.
        speech = self.detector.is_speech(frame, SAMPLE_RATE)
        if not speech:
            # A lower quantile prevents a single bang from raising the noise gate.
            self.noise.append(level)
            floor = sorted(self.noise)[int((len(self.noise) - 1) * .3)]
            self.noise_floor += .1 * (floor - self.noise_floor)
        threshold = max(self.minimum, self.noise_floor * self.margin)
        # Keep softer phonemes after onset without letting ambient noise hold it open.
        release = max(self.minimum * .75, self.noise_floor * 1.25)
        active = speech and level >= (release if self.frames else threshold)
        self.conditioned_frame = frame
        self.active_frame = active
        self.quiet = 0 if active else self.quiet + 1
        if self.wait_for_quiet:
            if self.quiet >= self.silence_frames:
                self.reset()
            self.report('WAIT_QUIET', threshold)
            return None
        if not self.frames:
            self.lead.append((frame, active, peak))
            self.onset.append(active)
            if sum(self.onset) >= 2:
                self.frames = [item[0] for item in self.lead]
                self.voiced = sum(item[1] for item in self.lead)
                self.peak = max(item[2] for item in self.lead)
                self.clipped = sum(item[2] >= .999 for item in self.lead)
                self.lead.clear()
            self.report('LISTENING', threshold)
            return None

        self.frames.append(frame)
        self.voiced += int(active)
        self.peak = max(self.peak, peak)
        self.clipped += int(peak >= .999)
        if len(self.frames) >= self.frame_limit:
            # Do not accept a clipped prefix of a long/background conversation.
            self.counts['overlong'] += 1
            self.report('TOO_LONG', threshold, force=True)
            self.frames.clear()
            self.wait_for_quiet = True
        elif self.quiet >= self.silence_frames:
            self.utterance_ended = self.voiced >= 4
            if self.voiced < 6:
                self.counts['short'] += 1
            elif self.first_window_voiced is None or self.voiced - self.first_window_voiced >= 4:
                pcm = b''.join(self.frames)
                self.report('CANDIDATE', threshold, force=True)
                self.reset()
                return pcm
            self.reset()
        elif (len(self.frames) == self.window_frames and self.voiced >= 6
              and self.patrol_busy is not None and self.patrol_busy()):
            self.first_window_voiced = self.voiced
            self.report('PATROL_WINDOW_1', threshold, force=True)
            return b''.join(self.frames)
        elif (len(self.frames) >= self.second_window_end and self.first_window_voiced is not None
              and active and self.voiced - self.first_window_voiced >= 6):
            # A short pause at the earliest retry must not consume the second
            # attempt. Send the latest speech window once speech resumes.
            if not self.patrol_busy():
                self.first_window_voiced = None
                return None
            pcm = b''.join(self.frames[-self.window_frames:])
            self.report('PATROL_WINDOW_2', threshold, force=True)
            self.frames.clear()
            self.wait_for_quiet = True
            return pcm
        return None

    def report(self, state, threshold, force=False):
        now = time.monotonic()
        if not force and now - self.last_report < 30:
            return
        logging.info('VOICE_WAKE_AUDIO state=%s noise_rms=%.5f threshold=%.5f '
                     'audio_ms=%d speech_ms=%d peak=%.4f clipped_frames=%d '
                     'short_dropped=%d long_dropped=%d',
                     state, self.noise_floor, threshold,
                     round(len(self.frames) * FRAME_SECONDS * 1000),
                     round(self.voiced * FRAME_SECONDS * 1000), self.peak, self.clipped,
                     self.counts['short'], self.counts['overlong'])
        self.last_report = now


async def read_wake_frame(stream):
    # On Python 3.10, wait_for can swallow cancellation when the frame
    # finishes at the same instant the wake listener is stopped.
    read = asyncio.create_task(stream.readexactly(FRAME_BYTES))
    try:
        done, _ = await asyncio.wait({read}, timeout=1.5)
        if not done:
            raise StepError('VOICE_MIC_STREAM_FAILED')
        return read.result()
    except asyncio.IncompleteReadError:
        raise StepError('VOICE_MIC_STREAM_FAILED') from None
    finally:
        if not read.done():
            read.cancel()
        await asyncio.gather(read, return_exceptions=True)


async def capture_phrase(player, settings, segmenter=None):
    from .voice_chat import stop_process
    segmenter = segmenter or WakeSegmenter(settings)
    if segmenter.frames:
        raise StepError('VOICE_WAKE_CONFIG_INVALID')
    recorder = shutil.which('arecord')
    if not recorder:
        raise StepError('VOICE_ALSA_TOOLS_MISSING')

    async with player.lock:
        proc = await asyncio.create_subprocess_exec(
            recorder, '-q', '-D', audio_device(player.cfg), '-t', 'raw',
            '-f', 'S16_LE', '-r', str(SAMPLE_RATE), '-c', '1',
            stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.DEVNULL,
        )
        try:
            while True:
                frame = await read_wake_frame(proc.stdout)
                pcm = segmenter.push(frame)
                if pcm is not None:
                    return pcm
        finally:
            try:
                await stop_process(proc)
            finally:
                segmenter.reset()


async def wait_phrase(player,ai,settings,segmenter=None,*,sos=False,confirmation=False):
    phrase = settings.get('phrase', 'M A')
    if not isinstance(phrase, str) or not 1 <= len(phrase.strip()) <= 80:
        raise StepError('VOICE_WAKE_CONFIG_INVALID')
    if segmenter is None:
        segmenter = WakeSegmenter(settings)
    max_age=settings.get('candidate_max_age_sec',2.5)
    if not WakeSegmenter.valid_number(max_age,.5,5):
        raise StepError('VOICE_WAKE_CONFIG_INVALID')
    recorder=shutil.which('arecord')
    if not recorder:raise StepError('VOICE_ALSA_TOOLS_MISSING')
    from .voice_keyword import VoiceTrigger,load_detector
    detector = await asyncio.to_thread(load_detector, settings, sos=sos, confirmation=confirmation)
    if confirmation and (detector is None or detector.name!='vosk'):
        raise StepError('VOICE_SOS_CONFIRMATION_UNAVAILABLE')
    clips=asyncio.Queue(maxsize=2)
    blocks=asyncio.Queue(maxsize=4)
    decisions=Counter()
    noise_filter=None
    patrol_busy=getattr(segmenter,'patrol_busy',None)
    if (detector is not None and detector.name=='vosk' and not sos and not confirmation
            and patrol_busy is not None and settings.get('patrol_noise_filter',True) is True):
        try:
            noise_filter=await asyncio.to_thread(PatrolNoiseFilter)
        except ImportError:
            logging.info('VOICE_WAKE_PATROL_FILTER unavailable=numpy')
    second_opinion=settings.get('server_second_opinion', True)
    if type(second_opinion) is not bool:
        raise StepError('VOICE_WAKE_CONFIG_INVALID', 'server_second_opinion')
    if not confirmation:
        print(f'VOICE_WAKE_LISTENING: {phrase}', flush=True)
        logging.info('VOICE_WAKE_ENGINE engine=%s sos_wake=%s server_second_opinion=%s',
                     detector.name if detector else 'server', bool(sos and detector and detector.name=='vosk'),
                     second_opinion)
        if sos and (detector is None or detector.name != 'vosk'):
            logging.warning('VOICE_SOS_WAKE_UNAVAILABLE engine=%s reason=LOCAL_VOSK_REQUIRED',
                            detector.name if detector else 'server')

    async def capture():
        nonlocal noise_filter
        from .voice_chat import stop_process
        async with player.lock:
            proc=await asyncio.create_subprocess_exec(recorder,'-q','-D',audio_device(player.cfg),'-t','raw',
                '-f','S16_LE','-r',str(SAMPLE_RATE),'-c','1',stdin=asyncio.subprocess.DEVNULL,
                stdout=asyncio.subprocess.PIPE,stderr=asyncio.subprocess.DEVNULL)
            try:
                pending = bytearray()
                voiced = deque(maxlen=50)
                sequence = 0
                filtering=False
                poll_at=0.
                while True:
                    frame=await read_wake_frame(proc.stdout)
                    pcm=segmenter.push(frame)
                    if detector is not None:
                        voiced.append(segmenter.active_frame)
                        audio=segmenter.conditioned_frame
                        if noise_filter is not None:
                            if time.monotonic()>=poll_at:
                                busy=bool(patrol_busy())
                                if busy!=filtering:
                                    noise_filter.clear()
                                    logging.info('VOICE_WAKE_PATROL_FILTER armed=%s',busy)
                                filtering=busy
                                poll_at=time.monotonic()+.24
                            if filtering:
                                try:
                                    audio=noise_filter.process(audio)
                                    if noise_filter.floor is not None:decisions['FILTERED_FRAMES']+=1
                                except Exception as error:
                                    logging.warning('VOICE_WAKE_PATROL_FILTER bypass=%s',type(error).__name__)
                                    noise_filter=None
                        pending.extend(audio)
                        # Flush the last short block even when only M A is armed.
                        ended = detector.name=='vosk' and segmenter.utterance_ended
                        if ended or len(pending) >= detector.block_bytes:
                            size = len(pending) if ended else detector.block_bytes
                            block = bytes(pending[:size])
                            del pending[:size]
                            if blocks.full():
                                blocks.get_nowait()
                            sequence += 1
                            blocks.put_nowait((time.monotonic(), sequence, block, ended or sum(voiced) >= 4, ended))
                    if not confirmation and pcm is not None and (detector is None or second_opinion):
                        if clips.full():
                            clips.get_nowait()
                            logging.info('VOICE_WAKE_DROPPED reason=QUEUE_REPLACED')
                        clips.put_nowait((time.monotonic(),str(uuid.uuid4()),pcm))
            finally:
                await stop_process(proc)
                segmenter.reset()

    async def local_wake():
        nonlocal detector
        last_sequence = 0
        reported = time.monotonic()
        try:
            while True:
                captured, sequence, block, has_speech, ended = await blocks.get()
                if sequence != last_sequence + 1:
                    if last_sequence!=-1:decisions['QUEUE_GAP']+=1
                    await asyncio.to_thread(detector.reset)
                last_sequence = sequence
                if time.monotonic() - captured > .5:
                    decisions['STALE_BLOCK']+=1
                    last_sequence = -1
                    continue
                matched = (await asyncio.to_thread(detector.detect, block, end_of_speech=True) if ended
                           else await asyncio.to_thread(detector.detect, block))
                age = time.monotonic() - captured
                reason=getattr(detector,'decision',None)
                if reason:decisions[reason]+=1
                if matched and not has_speech:decisions['VAD_REJECT']+=1
                if matched and age>.5:decisions['LATE_MATCH']+=1
                if decisions and time.monotonic()-reported>=30.:
                    logging.info('VOICE_WAKE_LOCAL_STATS engine=%s counts=%s',detector.name,dict(decisions))
                    reported=time.monotonic()
                    decisions.clear()
                if matched and has_speech and age <= .5:
                    trigger = matched if isinstance(matched,VoiceTrigger) else VoiceTrigger.CHAT
                    if trigger is VoiceTrigger.CHAT:
                        logging.info('VOICE_WAKE_LOCAL_MATCH engine=%s block_age_ms=%d', detector.name, round(age*1000))
                    else:
                        logging.info('VOICE_SOS_LOCAL_MATCH kind=%s block_age_ms=%d',trigger.value,round(age*1000))
                    return trigger
        except Exception as error:
            if confirmation:raise StepError('VOICE_SOS_CONFIRMATION_UNAVAILABLE') from error
            logging.warning('VOICE_WAKE_LOCAL_FAILED engine=%s cause=%s fallback=server',
                            detector.name, type(error).__name__)
            detector = None
            await asyncio.Future()  # The remote listener now owns wake decisions until this turn ends.

    remote_inflight=False
    async def server_wake():
        nonlocal remote_inflight
        while True:
            captured,request_id,pcm=await clips.get()
            if detector is not None:
                # M A has already flushed its final block. Keep the longer grace
                # for opt-in SOS, where an emergency takes precedence over chat.
                await asyncio.sleep(.09 if detector.name=='vosk' and not sos else .24)
            queued_ms=round((time.monotonic()-captured)*1000)
            if queued_ms>max_age*1000:
                logging.info('VOICE_WAKE_DROPPED request_id=%s reason=STALE queued_ms=%d',request_id,queued_ms)
                del pcm
                continue
            started=time.monotonic()
            try:
                remote_inflight=True
                try:
                    matched=await asyncio.to_thread(ai.detect_wake,pcm,request_id)
                except (StepError, OSError) as error:
                    remote_inflight=False
                    if detector is None:raise
                    logging.warning('VOICE_WAKE_SERVER_UNAVAILABLE local=%s cause=%s', detector.name, type(error).__name__)
                    continue
                remote_inflight=False
                logging.info('VOICE_WAKE_PIPELINE request_id=%s queued_ms=%d roundtrip_ms=%d candidate_ms=%d',
                             request_id,queued_ms,round((time.monotonic()-started)*1000),round(len(pcm)/32))
                if matched and time.monotonic()-captured <= max_age:
                    logging.info('VOICE_WAKE_SOURCE server local=%s recent_counts=%s',
                                 detector.name if detector else 'unavailable',dict(decisions))
                    return VoiceTrigger.CHAT
            finally:del pcm

    producer=asyncio.create_task(capture())
    local=asyncio.create_task(local_wake()) if detector is not None else None
    remote=asyncio.create_task(server_wake()) if not confirmation else None
    tasks=[task for task in (producer,local,remote) if task is not None]
    try:
        done,_=await asyncio.wait(tasks,return_when=asyncio.FIRST_COMPLETED)
        if producer in done:
            producer.result()
            raise StepError('VOICE_MIC_STREAM_FAILED')
        # Same microphone window can wake both decoders. Prefer the local intent.
        return local.result() if local in done else remote.result()
    finally:
        for task in tasks:task.cancel()
        if remote_inflight and callable(getattr(ai,'cancel_pending',None)):ai.cancel_pending()
        await asyncio.gather(*tasks,return_exceptions=True)
