"""Opt-in robot voice conversation. User PCM/WAV stays in RAM; BE stores text history."""
import asyncio
import array
import io
import functools
import json
import logging
import math
import os
from pathlib import Path
import shutil
import ssl
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
import wave
from collections import deque
from contextlib import contextmanager
from .audio_lock import AudioLock
from .be_token import NoRedirect
from .contracts import StepError
from .speech import SpeechPlayer,audio_device,playback_volume
from .store import utcnow
from .voice_capture import recording_cue
from .voice_client import MAX_WAV, VoiceClient, VoiceHTTPS
from .voice_actions import ASK_MORE_REPLY, VoiceActions, changes_destination, refuses_navigation, words
from .voice_directions import DirectionsDialog

INTRO='Xin chào, tôi là MAR. Bạn cần hỗ trợ gì tại khoa ngoại trú?'
GOODBYE='Phiên trò chuyện đã kết thúc. Khi cần hỗ trợ, hãy nói Mờ A.'
HISTORY_LOCK=threading.RLock()
_PROFILE_CURRENT=object()


def goodbye(text):
    return words(text) in ('tam biet','ket thuc','ket thuc hoi thoai','dung tro chuyen',
        'ket thuc giup toi','thoi ket thuc giup toi','khong can nua','thoi khong can nua',
        'khong toi khong can giup them nua','toi khong can giup them nua',
        'goodbye','bye','end conversation','stop chatting','no thank you')


def staff_voice_result(staff_result,text,recheck_question=None,spoken=None):
    reply=spoken or staff_result['answer']
    endpoint_id=staff_result.get('endpointId')
    destination=staff_result.get('destinationLabel')
    action=(dict(kind='NAVIGATE',endpoint_id=endpoint_id,
                 destination_label=destination,staff_navigation=True,
                 staff_question=recheck_question or text,
                 confirmation_prompt=reply+' Bạn có muốn tôi dẫn đến đó không?')
            if staff_result['code']=='STAFF_NAVIGATION_READY'
            and endpoint_id and destination else None)
    return dict(answer=reply,speech_text=reply,intent='STAFF_DUTY_QUERY',
        confidence=1.,sources=[{'source':'BE_STAFF_DUTY','code':staff_result['code']}],
        action=action,end_session=False,answer_mode='be_staff_duty')


def serialized(method):
    @functools.wraps(method)
    def call(self,*args,**kwargs):
        with self.lock:return method(self,*args,**kwargs)
    return call


class _CachedPCM:
    """Only the two public greeting/farewell utterances may live in this cache."""
    def __init__(self,raw):
        self.buffer=io.BytesIO(raw);self.length=len(raw);self.response=self

    def read(self,size):return self.buffer.read(size)
    def isclosed(self):return self.buffer.closed or self.buffer.tell()==self.length
    def close(self):self.buffer.close()
    def abort(self):self.close()


class AiClient:
    def __init__(self,path):
        path=Path(path);self.config=json.loads(path.read_text())
        self.marker=path.parent/'voice-chat-session.json'
        uri=urllib.parse.urlsplit(self.config['base_url'])
        if uri.scheme!='https' or not uri.hostname or uri.username or uri.password or uri.query or uri.fragment or uri.path not in ('','/'):
            raise StepError('VOICE_AI_HTTPS_REQUIRED')
        self.base=uri.scheme+'://'+uri.netloc
        self.token=Path(self.config['token_file']).read_text().strip()
        if len(self.token)<20 or any(c.isspace() for c in self.token):raise StepError('VOICE_AI_TOKEN_INVALID')
        context=ssl.create_default_context(cafile=self.config['ca_file']);context.minimum_version=ssl.TLSVersion.TLSv1_2
        self.opener=VoiceHTTPS(self.base,context)
        self.profile=None
        self.public_audio={}
        self.public_pcm={}
        self.supports_stream=False
        self._health=None;self._health_at=0.

    def close(self):
        self.opener.close()
        self.public_audio.clear()
        self.public_pcm.clear()

    def cancel_pending(self):
        self.opener.abort_pending()

    def speech_profile(self,profile):
        if (not isinstance(profile,dict) or not isinstance(profile.get('voice'),str)
                or not isinstance(profile.get('instructions'),str)
                or not isinstance(profile.get('revision'),str)
                or not 1<=len(profile['revision'])<=128
                or type(profile.get('speedMultiplier')) not in (int,float)
                or not math.isfinite(profile['speedMultiplier'])
                or not .25<=profile['speedMultiplier']<=4):
            raise StepError('VOICE_SPEECH_PROFILE_INVALID')
        value={key:profile[key] for key in ('voice','speedMultiplier','instructions','revision')}
        if value!=self.profile:
            self.public_audio.clear()
            self.public_pcm.clear()
        self.profile=value

    def prewarm(self,text=INTRO):
        if text not in (INTRO,GOODBYE):
            raise StepError('VOICE_PREWARM_PUBLIC_PHRASE_REQUIRED')
        if not self.supports_stream:
            self.synthesize(text)
            return
        profile=dict(self.profile) if self.profile else None
        key=(text,json.dumps(profile,sort_keys=True,ensure_ascii=False))
        if key in self.public_pcm:return
        response,_=self.open_speech_stream(text,profile)
        try:
            audio=bytearray()
            while True:
                block=response.read(8192)
                if not block:break
                audio.extend(block)
                if len(audio)>MAX_WAV:raise StepError('VOICE_AUDIO_TOO_LARGE')
            if not audio or len(audio)%2:raise StepError('VOICE_AI_STREAM_FORMAT_INVALID')
            if self.profile==profile:
                self.public_pcm[key]=bytes(audio)
                while len(self.public_pcm)>2:self.public_pcm.pop(next(iter(self.public_pcm)))
        finally:response.close()

    def cached_speech(self,text):
        key=(text,json.dumps(self.profile,sort_keys=True,ensure_ascii=False))
        return self.public_audio.get(key)

    def health(self):
        if self._health is None or time.monotonic()-self._health_at>=30:
            value=self.request('/health')
            self.supports_stream=value.get('speech_stream') is True
            self._health=value;self._health_at=time.monotonic()
        return dict(self._health)

    def request(self,path,body=None):
        request_id=str(uuid.uuid4());started=time.monotonic()
        req=urllib.request.Request(self.base+path,data=None if body is None else json.dumps(body,ensure_ascii=False).encode(),
            headers={'Authorization':'Bearer '+self.token,'Content-Type':'application/json','X-Request-ID':request_id})
        try:
            with self.opener.open(req,timeout=25) as r:raw=r.read(65537)
        except urllib.error.HTTPError as e:
            raise StepError('VOICE_AI_HTTP_'+str(e.code)) from None
        except OSError:raise StepError('VOICE_AI_UNREACHABLE') from None
        if len(raw)>65536:raise StepError('VOICE_AI_RESPONSE_TOO_LARGE')
        result=json.loads(raw)
        if not isinstance(result,dict):raise StepError('VOICE_AI_INVALID_RESPONSE')
        logging.info('VOICE_AI_HTTP request_id=%s path=%s roundtrip_ms=%d',request_id,path.split('?',1)[0],
                     round((time.monotonic()-started)*1000))
        return result

    def ask(self,session_id,text,history,destinations=None,hospital_information_id=None):
        turn=str(uuid.uuid4())
        body=dict(session_id=session_id,turn_id=turn,text=text,language='vi',history=history[-8:],destinations=destinations or [])
        if hospital_information_id:body['hospital_information_id']=hospital_information_id
        result=self.request('/api/robot/chat',body)
        if (result.get('session_id')!=session_id or result.get('turn_id')!=turn
                or not isinstance(result.get('answer'),str) or not 1<=len(result['answer'])<=2000
                or not isinstance(result.get('speech_text'),str) or not 1<=len(result['speech_text'])<=500):
            raise StepError('VOICE_AI_INVALID_RESPONSE')
        return result

    def phrase_staff(self,text,staff_result,history):
        body=dict(question=text,factual_answer=staff_result['answer'],code=staff_result['code'],
                  destination_label=staff_result.get('destinationLabel'),
                  staff_name=staff_result.get('staffName'),history=history[-8:])
        result=self.request('/api/robot/staff-reply',body)
        speech=result.get('speech_text')
        if not isinstance(speech,str) or not 1<=len(speech)<=500:
            raise StepError('VOICE_AI_INVALID_STAFF_REPLY')
        return speech

    def speech_request(self, path, body, content_type, limit):
        request_id=str(uuid.uuid4());started=time.monotonic()
        req = urllib.request.Request(self.base+path, data=body, headers={
            'Authorization': 'Bearer '+self.token, 'Content-Type': content_type,'X-Request-ID':request_id})
        try:
            with self.opener.open(req, timeout=12) as response:
                raw = response.read(limit+1)
                mime = response.headers.get_content_type()
        except urllib.error.HTTPError as error:
            raise StepError('VOICE_AI_SPEECH_HTTP_'+str(error.code)) from None
        except OSError:
            raise StepError('VOICE_AI_SPEECH_UNREACHABLE') from None
        if not raw or len(raw)>limit:
            raise StepError('VOICE_AI_INVALID_SPEECH')
        logging.info('VOICE_AI_SPEECH_HTTP request_id=%s path=%s roundtrip_ms=%d bytes=%d',
                     request_id,path.split('?',1)[0],round((time.monotonic()-started)*1000),len(raw))
        return raw, mime

    def transcribe(self, raw, language):
        response, mime = self.speech_request('/api/robot/speech/transcribe?language='+language,
                                            raw, 'audio/wav', 8192)
        try:
            value = json.loads(response)
            text = value['text'].strip()
        except (ValueError, AttributeError, KeyError, TypeError):
            raise StepError('VOICE_AI_INVALID_SPEECH') from None
        if mime!='application/json' or len(text)>4000:
            raise StepError('VOICE_AI_INVALID_SPEECH')
        if not text:
            raise StepError('STT_NO_RELIABLE_SPEECH')
        return text

    def synthesize(self, text, *, slow=False):
        profile=dict(self.profile) if self.profile else None
        key=(text,json.dumps(profile,sort_keys=True,ensure_ascii=False))
        if key in self.public_audio:
            return self.public_audio[key]
        body = json.dumps({'text': text, 'language': 'vi','speech_profile':profile,'slow':slow}, ensure_ascii=False).encode()
        raw, mime = self.speech_request('/api/robot/speech/synthesize', body, 'application/json', MAX_WAV)
        if mime not in ('audio/wav', 'audio/x-wav') or not raw.startswith(b'RIFF'):
            raise StepError('VOICE_AI_INVALID_SPEECH')
        if text in (INTRO,GOODBYE) and self.profile==profile:
            self.public_audio[key]=raw
            while len(self.public_audio)>2:
                self.public_audio.pop(next(iter(self.public_audio)))
        return raw

    def open_speech_stream(self,text,profile_snapshot=_PROFILE_CURRENT,*,slow=False):
        profile=(dict(self.profile) if self.profile else None) if profile_snapshot is _PROFILE_CURRENT else profile_snapshot
        cached=self.public_pcm.get((text,json.dumps(profile,sort_keys=True,ensure_ascii=False)))
        if cached:return _CachedPCM(cached),'cache-'+str(uuid.uuid4())
        body=json.dumps({'text':text,'language':'vi','speech_profile':profile,'slow':slow},ensure_ascii=False).encode()
        request_id=str(uuid.uuid4())
        req=urllib.request.Request(self.base+'/api/robot/speech/synthesize/stream',data=body,headers={
            'Authorization':'Bearer '+self.token,'Content-Type':'application/json','X-Request-ID':request_id})
        try:
            response=self.opener.open(req,timeout=12)
        except urllib.error.HTTPError as error:
            raise StepError('VOICE_AI_SPEECH_HTTP_'+str(error.code)) from None
        except OSError:
            raise StepError('VOICE_AI_SPEECH_UNREACHABLE') from None
        if (response.headers.get_content_type()!='audio/pcm'
                or response.headers.get('X-Audio-Format')!='pcm_s16le_24000_mono'):
            response.abort()
            raise StepError('VOICE_AI_STREAM_FORMAT_INVALID')
        return response,request_id

    def detect_wake(self,pcm,request_id=None):
        request_id=request_id or str(uuid.uuid4());started=time.monotonic()
        req=urllib.request.Request(self.base+'/api/robot/wake',data=pcm,headers={
            'Authorization':'Bearer '+self.token,'Content-Type':'application/octet-stream',
            'X-Audio-Format':'pcm_s16le_16000_mono','X-Request-ID':request_id})
        try:
            with self.opener.open(req,timeout=8) as response:raw=response.read(4097)
        except urllib.error.HTTPError as error:raise StepError('VOICE_WAKE_HTTP_'+str(error.code)) from None
        except OSError:raise StepError('VOICE_AI_UNREACHABLE') from None
        if len(raw)>4096:raise StepError('VOICE_AI_RESPONSE_TOO_LARGE')
        value=json.loads(raw)
        if not isinstance(value,dict) or type(value.get('detected')) is not bool:raise StepError('VOICE_WAKE_INVALID_RESPONSE')
        if value.get('phrase')!=self.config.get('wake',{}).get('phrase','M A'):
            raise StepError('VOICE_WAKE_PHRASE_MISMATCH')
        logging.info('VOICE_WAKE_RESULT request_id=%s detected=%s reason=%s roundtrip_ms=%d queue_ms=%s decode_ms=%s',
                     request_id,value['detected'],value.get('reason','UNKNOWN'),
                     round((time.monotonic()-started)*1000),value.get('queue_ms'),value.get('decode_ms'))
        return value['detected']


class History:
    """Only session IDs/counters are retained locally, never user audio or transcript."""
    def __init__(self,be,marker):
        self.be=be;self.marker=marker;self.state=None;self.lock=HISTORY_LOCK

    def save(self):
        fd,temp=tempfile.mkstemp(prefix='.voice-session-',dir=self.marker.parent)
        try:
            with os.fdopen(fd,'w') as stream:json.dump(self.state,stream);stream.flush();os.fsync(stream.fileno())
            os.replace(temp,self.marker)
        finally:
            if os.path.exists(temp):os.unlink(temp)

    def envelope(self,kind,payload,message_id=None):
        self.state['sequence']+=1;self.save();message=message_id or str(uuid.uuid4())
        return dict(protocolVersion='1.0',messageId=message,operationKey='voice-'+message,correlationId=self.state['id'],
            robotId=self.be.cfg['robot_id'],producerSessionId=self.state['producer'],messageType=kind,
            occurredAt=utcnow(),sequenceNo=self.state['sequence'],payload=payload)

    def post(self,path,envelope):
        raw=json.dumps(envelope,ensure_ascii=False).encode()
        # Reuse the exact message identity on an ambiguous network response.
        for attempt in range(2):
            try:
                _,_,body=self.be.request(path,raw,'application/json',timeout=8)
                value=self.be.value(body)
                if value.get('accepted') is not True:raise StepError('VOICE_HISTORY_ACK_REJECTED')
                return
            except (OSError,urllib.error.URLError):
                if attempt:raise

    @serialized
    def recover(self):
        if not self.marker.exists():return
        self.state=json.loads(self.marker.read_text())
        try:self.close('FAILED','Interrupted before normal conversation shutdown')
        except StepError as exc:
            if 'HTTP 404' not in str(exc):raise
            self.marker.unlink(missing_ok=True);self.state=None

    @serialized
    def start(self,lease_supported=False):
        self.state=dict(id=str(uuid.uuid4()),producer=str(uuid.uuid4()),sequence=0,commands=0,started_at=utcnow())
        self.save()
        payload=dict(languageCode='vi-VN',startedAt=self.state['started_at'])
        if lease_supported:payload['leaseSupported']=True
        self.post('/api/v1/pi/voice/interactions',self.envelope('VOICE_INTERACTION_STARTED',payload,self.state['id']))
        return self.state['id']

    @serialized
    def record(self,question,reply,result,received_at,status='EXECUTED',request_id=None):
        self.state['commands']+=1
        params=dict(answer_text=reply,sources=result.get('sources',[]),speech_playback_completed=True,
            physical_action_executed=False)
        if result.get('model'):params['ai_model']=result['model']
        if result.get('action'):params['action_proposed']=result['action']
        payload=dict(voiceInteractionId=self.state['id'],serviceRequestId=request_id,sequenceNo=self.state['commands'],
            rawText=question,normalizedText=question.strip().casefold(),intentCode=result.get('intent','UNKNOWN'),
            confidenceScore=max(0.,min(1.,float(result.get('confidence',0.)))),commandType='VOICE_QUERY',parameters=params,
            status=status,receivedAt=received_at,processedAt=utcnow())
        self.post('/api/v1/pi/voice/commands',self.envelope('VOICE_COMMAND',payload))

    @serialized
    def close(self,status='COMPLETED',summary=None):
        if not self.state:return
        sid=self.state['id']
        payload=dict(status=status,endedAt=utcnow(),detectedIntent=None,
            transcriptSummary=summary or 'Robot voice chat; turns='+str(self.state['commands']),audioUri=None)
        # Preserve the exact completion on a lost ACK, including its status.
        # Recovery must not try to change an already COMPLETED row to FAILED.
        event=self.state.get('completion') or self.envelope('VOICE_INTERACTION_COMPLETED',payload)
        self.state['completion']=event;self.save()
        self.post('/api/v1/pi/voice/interactions/'+sid+'/completion',event)
        self.marker.unlink(missing_ok=True);self.state=None


class HistoryWriter:
    """Ordered, bounded text-only uploads; never hold the microphone for a DB ACK."""
    def __init__(self, history, capacity=20):
        self.history = history
        self.queue = asyncio.Queue(maxsize=capacity)
        self.error = None
        self.task = asyncio.create_task(self.run())

    def record(self, *args):
        if self.error:
            raise StepError('VOICE_HISTORY_UNAVAILABLE') from self.error
        try:
            self.queue.put_nowait(args)
        except asyncio.QueueFull:
            raise StepError('VOICE_HISTORY_QUEUE_FULL') from None

    async def run(self):
        while True:
            item = await self.queue.get()
            if item is None:
                return
            if self.error is None:
                try:
                    await asyncio.to_thread(self.history.record, *item)
                except Exception as error:
                    self.error = error
                    logging.warning('VOICE_HISTORY_UPLOAD_FAILED code=%s',
                                    getattr(error, 'code', type(error).__name__))

    async def finish(self):
        await self.queue.put(None)
        await self.task
        if self.error:
            raise self.error


def rms(raw):
    samples=array.array('h',raw)
    if sys.byteorder!='little':samples.byteswap()
    return math.sqrt(sum(x*x for x in samples)/max(1,len(samples)))/32768.


class TurnCapture:
    """Bounded VAD capture with pre-roll and a short retained silence tail."""
    FRAME_SEC = .03
    FRAME_BYTES = 960
    MIN_VOICED = 8
    END_SILENCE = 22
    KEEP_TAIL = 4

    def __init__(self, detector, max_seconds, *, short_reply=False):
        from .voice_wake import PcmConditioner
        # Never lower the threshold for motion confirmation.
        self.min_voiced = 4 if short_reply else self.MIN_VOICED
        self.detector = detector
        self.conditioner=PcmConditioner()
        self.max_frames = int(max_seconds / self.FRAME_SEC)
        self.noise = deque(maxlen=40)
        self.lead = deque(maxlen=10)
        self.onset = deque(maxlen=3)
        self.frames = []
        self.voiced = self.quiet = 0

    def push(self, block):
        block=self.conditioner.process(block)
        level = rms(block)
        speech = self.detector.is_speech(block, 16000)
        if not speech:
            self.noise.append(level)
        noise = sorted(self.noise)
        floor = noise[(len(noise) - 1) // 3] if noise else .002
        threshold = max(.003, floor * (1.25 if self.frames else 1.7))
        active = speech and level >= threshold
        if not self.frames:
            self.lead.append((block, active))
            self.onset.append(active)
            if sum(self.onset) >= 2:
                self.frames = [sample for sample, _ in self.lead]
                self.voiced = sum(voiced for _, voiced in self.lead)
            return None

        self.frames.append(block)
        self.voiced += active
        self.quiet = 0 if active else self.quiet + 1
        if self.quiet < self.END_SILENCE and len(self.frames) < self.max_frames:
            return None
        trim = max(0, self.quiet - self.KEEP_TAIL)
        end = len(self.frames) - trim
        if self.voiced >= self.min_voiced:
            return b''.join(self.frames[:end])
        # A short noise burst must not hold the mic open until the 15 s cap.
        self.frames.clear()
        self.lead.clear()
        self.onset.clear()
        self.voiced = self.quiet = 0
        return None


async def stop_process(proc):
    if proc.returncode is None:
        try:proc.terminate()
        except ProcessLookupError:pass
    try:await asyncio.wait_for(proc.communicate(),1)
    except asyncio.TimeoutError:
        try:proc.kill()
        except ProcessLookupError:pass
        await proc.communicate()


async def listen(player,start_timeout=8,max_seconds=15,*,short_reply=False):
    """Read ALSA raw PCM to bounded RAM and stop on a speech pause."""
    try:
        import webrtcvad
    except ImportError:
        raise StepError('VOICE_VAD_DEPENDENCY_MISSING') from None
    recorder=shutil.which('arecord');output=shutil.which('aplay')
    if not recorder or not output:raise StepError('VOICE_ALSA_TOOLS_MISSING')
    device=audio_device(player.cfg);rate=16000
    segmenter = TurnCapture(webrtcvad.Vad(1), max_seconds, short_reply=short_reply)
    async with player.lock:
        with tempfile.TemporaryFile() as diagnostic:
            proc=await asyncio.create_subprocess_exec(recorder,'-q','-D',device,'-t','raw','-f','S16_LE','-r',str(rate),'-c','1',
                stdin=asyncio.subprocess.DEVNULL,stdout=asyncio.subprocess.PIPE,stderr=diagnostic)
            armed=asyncio.Event()

            async def capture():
                started=None
                while True:
                    try:block=await asyncio.wait_for(proc.stdout.readexactly(TurnCapture.FRAME_BYTES),1.5)
                    except (asyncio.IncompleteReadError,asyncio.TimeoutError):raise StepError('VOICE_MIC_STREAM_FAILED') from None
                    # ALSA is already open during the cue. Discard the robot's
                    # own beep instead of opening the mic after the user starts.
                    if not armed.is_set():continue
                    now=time.monotonic()
                    if started is None:started=now
                    pcm = segmenter.push(block)
                    if pcm is not None:
                        return pcm
                    if not segmenter.frames and now-started>=start_timeout:
                        return None

            recording=asyncio.create_task(capture())
            try:
                await player.process([output,'-q','-D',device,'-t','wav'], recording_cue())
                await asyncio.sleep(.10)
                armed.set()
                logging.info('VOICE_MIC_READY')
                print('VOICE_LISTENING: nói sau tiếng bíp.',flush=True)
                pcm=await recording
            finally:
                if not recording.done():recording.cancel()
                await asyncio.gather(recording,return_exceptions=True)
                await stop_process(proc)
    if pcm is None:return None
    raw=io.BytesIO()
    with wave.open(raw,'wb') as w:w.setnchannels(1);w.setsampwidth(2);w.setframerate(rate);w.writeframes(pcm)
    return raw.getvalue()


async def play_stream(player,ai,text,on_playback_start=None,*,slow=False):
    """Feed one complete neural utterance into ALSA with bounded PCM buffering.

    The provider is asked for the whole sentence once. Network reads are small
    and backpressured by ALSA; a partial utterance is never replayed as fallback.
    """
    if not player.cfg.get('enabled'):
        raise StepError('SPEECH_NOT_ENABLED')
    executable=shutil.which('aplay')
    if not executable:
        raise StepError('VOICE_ALSA_TOOLS_MISSING')
    response=None;proc=None;begun=False;received=0;request_id=None
    started=time.monotonic();prefix=bytearray();remainder=b''
    gain=playback_volume(player.cfg)/100
    try:
        opening=asyncio.create_task(asyncio.to_thread(ai.open_speech_stream,text,**({'slow':True} if slow else {})))
        try:
            response,request_id=await asyncio.shield(opening)
        except asyncio.CancelledError:
            # to_thread cannot cancel a blocking socket open. Keep ownership of
            # its eventual response and dispose it even if no headers arrived
            # before the workflow preempted this voice task.
            def discard(task):
                try:task.result()[0].abort()
                except BaseException:pass
            opening.add_done_callback(discard)
            cancel=getattr(ai,'cancel_pending',None)
            if cancel:cancel()
            raise
        # 120 ms at 24 kHz/16 bit. Do not wait for the complete WAV/utterance.
        while len(prefix)<5760:
            block=await asyncio.to_thread(response.read, min(4096,5760-len(prefix)))
            if not block:break
            prefix.extend(block)
        if not prefix or len(prefix)%2:
            raise StepError('VOICE_AI_STREAM_FORMAT_INVALID')

        def scale(block):
            nonlocal remainder,received
            received+=len(block)
            if received>MAX_WAV:raise StepError('VOICE_AUDIO_TOO_LARGE')
            block=remainder+block
            remainder=block[-1:] if len(block)%2 else b''
            aligned=block[:len(block)-len(remainder)]
            if gain==1:return aligned
            samples=array.array('h',aligned)
            if sys.byteorder!='little':samples.byteswap()
            for index,value in enumerate(samples):samples[index]=round(value*gain)
            if sys.byteorder!='little':samples.byteswap()
            return samples.tobytes()

        async with player.lock:
            with tempfile.TemporaryFile() as diagnostic:
                proc=await asyncio.create_subprocess_exec(executable,'-q','-D',audio_device(player.cfg),
                    '-t','raw','-f','S16_LE','-r','24000','-c','1',
                    stdin=asyncio.subprocess.PIPE,stdout=asyncio.subprocess.DEVNULL,stderr=diagnostic)
                async def feed():
                    nonlocal begun
                    block=bytes(prefix);prefix.clear()
                    while block:
                        pcm=scale(block)
                        if pcm:
                            if not begun:
                                begun=True
                                if on_playback_start:on_playback_start()
                            proc.stdin.write(pcm)
                            await asyncio.wait_for(proc.stdin.drain(),3)
                        block=await asyncio.to_thread(response.read,4096)
                    if remainder:raise StepError('VOICE_AI_STREAM_FORMAT_INVALID')
                    proc.stdin.close()
                    await proc.wait()
                    if proc.returncode:
                        raise StepError('AUDIO_PLAYBACK_FAILED','aplay exited '+str(proc.returncode))
                try:
                    await asyncio.wait_for(feed(),75)
                finally:
                    await stop_process(proc)
        logging.info('VOICE_TTS_STREAM request_id=%s completed=true bytes=%d elapsed_ms=%d',
                     request_id,received,round((time.monotonic()-started)*1000))
    except asyncio.CancelledError:
        raise
    except Exception as error:
        logging.warning('VOICE_TTS_STREAM request_id=%s completed=false started=%s code=%s',
                        request_id,begun,getattr(error,'code',type(error).__name__))
        failure=StepError('VOICE_TTS_STREAM_INTERRUPTED' if begun else 'VOICE_TTS_STREAM_UNAVAILABLE')
        failure.playback_started=begun
        raise failure from error
    finally:
        prefix.clear()
        if response is not None:
            response.close() if response.response.isclosed() else response.abort()


async def say(player,text,log_transcripts=True,ai=None,*,slow=False):
    if log_transcripts:print('MAR:',text,flush=True)
    text = text[:500]
    started = time.monotonic()
    first_audio = None
    audio = None
    source = player.cfg.get('engine', 'espeak-ng')

    def audio_started():
        nonlocal first_audio
        first_audio = time.monotonic()

    if ai is not None:
        if getattr(ai,'supports_stream',False) and not ai.cached_speech(text):
            try:
                await play_stream(player,ai,text,audio_started,slow=slow)
                logging.info('VOICE_TTS_TIMING engine=ai-stream first_audio_ms=%d played_ms=%d chars=%d',
                             round((first_audio-started)*1000),round((time.monotonic()-first_audio)*1000),len(text))
                return
            except StepError as error:
                if getattr(error,'playback_started',False):raise
                logging.info('VOICE_TTS_FALLBACK code=%s',error.code)
        try:
            audio = await asyncio.to_thread(ai.synthesize,text,**({'slow':True} if slow else {}))
        except StepError as error:
            logging.info('VOICE_TTS_FALLBACK code=%s',error.code)
    if audio is not None:
        source = 'ai-direct'
        await player.play_wav(audio, volume=playback_volume(player.cfg), on_playback_start=audio_started)
    else:
        await player.speak(dict(action='SPEAK',prompt_key='VOICE_CHAT',data=dict(text=text,language_code='vi',volume=playback_volume(player.cfg),speed_wpm=120 if slow else 150)),
                           on_playback_start=audio_started)
    if first_audio is not None:
        logging.info('VOICE_TTS_TIMING engine=%s first_audio_ms=%d played_ms=%d chars=%d', source,
                     round((first_audio-started)*1000), round((time.monotonic()-first_audio)*1000), len(text))


async def transcribe(be,ai,raw,language):
    if ai is not None:
        try:
            return await asyncio.to_thread(ai.transcribe,raw,language)
        except StepError as error:
            if error.code == 'STT_NO_RELIABLE_SPEECH':
                raise
            logging.info('VOICE_STT_FALLBACK code=%s',error.code)
    return await asyncio.to_thread(be.transcribe,raw,language)


async def wait_wake(port):
    import serial
    print('VOICE_WAKE_LISTENING:',port,'— wake phrase is configured in WonderEcho firmware.',flush=True)
    with serial.Serial(port,115200,timeout=0) as source:
        source.reset_input_buffer() # discard wake events received during a job
        buffer=b''
        while True:
            buffer=(buffer+source.read(64))[-128:]
            if b'\xaa\x55\x03\x00\xfb' in buffer:return
            await asyncio.sleep(.05)


async def wait_for_wake(worker,ai,*,sos=False):
    settings=ai.config.get('wake',{})
    if not isinstance(settings,dict):raise StepError('VOICE_WAKE_CONFIG_INVALID')
    mode=settings.get('mode','serial')
    if mode=='serial':return await wait_wake(ai.config.get('wake_serial','/dev/wonderecho'))
    if mode!='local_ai':raise StepError('VOICE_WAKE_MODE_INVALID')
    from .voice_wake import WakeSegmenter,wait_phrase
    segmenter = None
    if worker.get('navigation_session') and worker.get('voice_chat', {}).get('enabled'):
        from .voice_runtime import StateReader
        reader = StateReader(worker)

        def patrol_busy():
            # The managed listener already checks patrol admission with BE.
            # Sample local worker state only at candidate window boundaries.
            state = reader.read()
            return state.get('connected') and state.get('status') == 'BUSY'

        segmenter = WakeSegmenter(settings, patrol_busy=patrol_busy)
    return await wait_phrase(SpeechPlayer(worker['speech']),ai,settings,segmenter,sos=sos)


@contextmanager
def controller_lock():
    """One owner for both serial wake detection and the conversation microphone."""
    if os.name=='posix' and os.geteuid()==0:raise StepError('VOICE_CHAT_RUN_AS_UBUNTU')
    import fcntl
    fd=os.open('/tmp/mar-voice-chat-'+str(os.getuid())+'.lock',os.O_CREAT|os.O_RDWR|os.O_CLOEXEC|os.O_NOFOLLOW,0o600)
    try:
        try:fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise StepError('VOICE_CHAT_ALREADY_RUNNING') from None
        yield
    finally:
        fcntl.flock(fd,fcntl.LOCK_UN);os.close(fd)


async def run_chat(worker,config_path,start_now=False,once=False,max_turns=10):
    with controller_lock():
        return await conversation(worker,config_path,start_now,once,max_turns)


async def conversation(worker,config_path,start_now=True,once=True,max_turns=10,
                       initial_catalog=None,before_dispatch=None,log_transcripts=True,start_timeout=8,
                        ai_client=None,be_client=None,history=None):
    ai=ai_client;be=be_client
    try:
        if ai is None:ai=AiClient(config_path)
        if be is None:be=VoiceClient(worker)
        return await _conversation(worker,config_path,start_now,once,max_turns,initial_catalog,
                                   before_dispatch,log_transcripts,start_timeout,ai,be,history)
    finally:
        for client,owned in ((ai,ai_client is None),(be,be_client is None)):
            close=getattr(client,'close',None)
            if owned and callable(close):close()


async def _conversation(worker,config_path,start_now=True,once=True,max_turns=10,
                        initial_catalog=None,before_dispatch=None,log_transcripts=True,start_timeout=8,
                         ai_client=None,be_client=None,history=None):
    """Called only while the CLI or managed voice daemon owns controller_lock."""
    ai=ai_client or AiClient(config_path);be=be_client or VoiceClient(worker);player=SpeechPlayer(worker['speech'])
    prepared_history=history is not None
    history=history or History(be,ai.marker)
    actions=VoiceActions(be,ai.config,ai.marker,before_dispatch)
    stt_language=ai.config.get('stt_language','auto')
    if stt_language not in ('vi','en','auto'):raise StepError('VOICE_LANGUAGE_UNSUPPORTED')
    # History is independent of MQTT and motor execution.
    health_method=getattr(ai,'health',None)
    health_checks=[asyncio.to_thread(health_method if callable(health_method) else ai.request,
                                    *(() if callable(health_method) else ('/health',)))]
    if not prepared_history:health_checks.append(asyncio.to_thread(history.recover))
    health=(await asyncio.gather(*health_checks))[0]
    if health.get('state')!='READY':raise StepError('VOICE_AI_NOT_READY')
    ai.supports_stream=health.get('speech_stream') is True
    speech_ai = ai if health.get('direct_speech') is True else None
    async def speak(text, *, slow=False):
        if slow:
            await say(player,text,log_transcripts,speech_ai,slow=True)
        else:
            await say(player,text,log_transcripts,speech_ai)
    async def phrase_staff(text,staff_result,history):
        method=getattr(ai,'phrase_staff',None)
        if not callable(method) or staff_result['code']=='BE_UNAVAILABLE':return None
        try:return await asyncio.to_thread(method,text,staff_result,history)
        except (StepError,OSError,ValueError,TypeError) as error:
            logging.info('VOICE_STAFF_REPLY_FALLBACK code=%s',getattr(error,'code',type(error).__name__))
            return None
    while True:
        if not start_now:await wait_for_wake(worker,ai)
        start_now=False
        actions.pending=None
        sid=history.state['id'] if prepared_history else await asyncio.to_thread(history.start)
        prepared_history=False
        print('VOICE_SESSION:',sid,flush=True)
        status='COMPLETED';turns=[];dispatched=False;ended=False;awaiting_more_help=False
        writer=HistoryWriter(history,max_turns);confirmation_retries=0
        try:
            catalog=initial_catalog if initial_catalog is not None else await asyncio.to_thread(actions.conversation_catalog)
            initial_catalog=None
            profile=catalog.get('speechProfile')
            if profile is None and speech_ai is not None:
                try:profile=await asyncio.to_thread(be.speech_profile)
                except (StepError,OSError) as error:
                    logging.info('VOICE_SPEECH_PROFILE_FALLBACK code=%s',getattr(error,'code',type(error).__name__))
            if profile is not None and speech_ai is not None:
                speech_ai.speech_profile(profile)
            # AI resolves the complete catalog from the BE using this interaction ID.
            candidates=[]
            directions=DirectionsDialog(actions,sid,catalog.get('navigationSession'))
            hospital_information_id=catalog.get('navigationSession',{}).get('hospitalInformationId')
            await speak(INTRO)
            for _ in range(max_turns):
                confirming=actions.pending is not None or awaiting_more_help or directions.waiting
                timeout=worker.get('voice_chat',{}).get('confirmation_timeout_sec',20) if confirming else start_timeout
                if directions.waiting:timeout=3
                if directions.state=='WAITING_DIRECTION_CONFIRMATION':
                    raw=await listen(player,start_timeout=timeout,short_reply=True)
                else:
                    raw=await listen(player,start_timeout=timeout)
                if raw is None:
                    if directions.waiting:
                        prompt=directions.silence_prompt()
                        if not prompt:break
                        await speak(prompt)
                        continue
                    if confirming and not awaiting_more_help and confirmation_retries<1:
                        confirmation_retries+=1
                        logging.info('VOICE_CONFIRMATION_RETRY: no speech captured')
                        await speak('Tôi chưa nghe rõ xác nhận. Sau tiếng bíp, bạn nói xác nhận hoặc hủy.')
                        continue
                    break
                confirmation_retries=0
                received=utcnow()
                turn_started=time.monotonic()
                try:text=await transcribe(be,speech_ai,raw,stt_language)
                except StepError as error:
                    if error.code not in ('STT_NO_RELIABLE_SPEECH','STT_TRANSCRIPT_INVALID','VOICE_CAPTURE_IS_SILENT'):
                        raise
                    print('VOICE_RETRY:',error.code,flush=True)
                    if directions.waiting:
                        prompt=directions.silence_prompt()
                        if not prompt:break
                        await speak(prompt)
                        continue
                    await speak('Tôi chưa nghe rõ. Bạn vui lòng nói lại sau tiếng bíp.')
                    continue
                finally:del raw
                stt_done=time.monotonic()
                if log_transcripts:print('USER:',text,flush=True)
                request_id=None
                ending=goodbye(text)
                plain=words(text)
                if awaiting_more_help:
                    awaiting_more_help=False
                    if plain in ('khong','khong can','khong can nua','no','no thanks','no thank you'):
                        ending=True
                    elif plain in ('co','vang','da','yes','ok','okay'):
                        reply='Bạn cần tôi giúp gì?'
                        result=dict(intent='CONTINUE_CONVERSATION',confidence=1.,sources=[],end_session=False)
                        await speak(reply)
                        writer.record(text,reply,result,received,'EXECUTED',None)
                        turns.extend([dict(role='user',content=text[:1000]),dict(role='assistant',content=reply)])
                        continue
                was_asking_directions=directions.waiting
                followup=None if ending else await directions.followup(text,speak)
                old_endpoint=(actions.pending['body']['endpointId']
                              if actions.pending is not None and changes_destination(text) else None)
                handled=None if ending or followup else await actions.consume(text,speak)
                if ending:
                    actions.pending=None;reply=GOODBYE
                    result=dict(intent='FAREWELL',confidence=1.,sources=[],end_session=True)
                elif followup:
                    result=followup
                    reply=result['speech_text']
                elif handled:
                    reply,request_id=handled
                    dispatched=bool(request_id)
                    result=dict(intent='ESCORT_CONFIRMATION',confidence=1.,sources=[],end_session=bool(request_id))
                    if reply==ASK_MORE_REPLY:
                        awaiting_more_help=True
                else:
                    result=await asyncio.to_thread(ai.ask,sid,text,turns,candidates,hospital_information_id)
                    if was_asking_directions and result.get('intent')=='EMERGENCY_SOS':
                        result=dict(result,action=None,end_session=True)
                    staff_query=result.get('staff_query')
                    if isinstance(staff_query,dict) and staff_query.get('intent') in (
                            'LOCATION','NAVIGATE','EXISTENCE','DUTY'):
                        name=staff_query.get('staff_name')
                        if isinstance(name,str) and name.strip():
                            try:
                                staff_result=await asyncio.to_thread(be.staff_question,text,
                                    staff_name=name,staff_intent=staff_query['intent'])
                            except (StepError,OSError):
                                staff_result=dict(recognized=True,code='BE_UNAVAILABLE',
                                    answer='Tôi chưa kiểm tra được ca trực hiện tại. Bạn vui lòng hỏi Phòng lễ tân.')
                            if staff_result.get('recognized'):
                                label='bác sĩ' if staff_query.get('staff_type')=='DOCTOR' else 'nhân viên'
                                recheck=('Dẫn tôi đến phòng của '+label+' '+name
                                         if staff_query['intent']=='NAVIGATE' else None)
                                spoken=await phrase_staff(text,staff_result,turns)
                                result=staff_voice_result(staff_result,text,recheck,spoken)
                    if result.get('intent')=='FAREWELL' and result.get('end_session') is True:
                        result=dict(result,speech_text=GOODBYE)
                    reply=result['speech_text']
                    action=result.get('action')
                    if action and action.get('kind')=='GIVE_DIRECTIONS':
                        result=await directions.start(action,speak)
                        reply=result['speech_text']
                    elif action and action.get('kind') in ('NAVIGATE','ESCORT') and refuses_navigation(text):
                        reply=ASK_MORE_REPLY
                        result=dict(result,action=None,speech_text=reply)
                        awaiting_more_help=True
                    elif action:
                        if result.get('answer_mode') in ('vector_store','generated','answer_cache'):
                            await speak(reply)
                        if old_endpoint is not None:
                            reply=await asyncio.to_thread(actions.prepare,action,sid,replaces_endpoint_id=old_endpoint)
                        else:
                            reply=await asyncio.to_thread(actions.prepare,action,sid)
                answer_done=time.monotonic()
                if not dispatched:
                    await speak(reply)
                reply=result.get('history_text',reply)
                writer.record(text,reply,result,received,
                    'RESOLVED' if actions.pending or request_id else 'EXECUTED',request_id)
                logging.info('VOICE_TURN_TIMING stt_ms=%d answer_ms=%d playback_ms=%d confirming=%s',
                    round((stt_done-turn_started)*1000),round((answer_done-stt_done)*1000),
                    round((time.monotonic()-answer_done)*1000),confirming)
                turns.extend([dict(role='user',content=text[:1000]),dict(role='assistant',content=reply[:1000])]);turns=turns[-8:]
                if result.get('end_session'):ended=True;break
            else:print('VOICE_SESSION_MAX_TURNS',flush=True)
            if not dispatched and not ended:await speak(GOODBYE)
        except asyncio.CancelledError:
            status='CANCELLED';raise
        except BaseException:
            status='FAILED';raise
        finally:
            async def complete_history():
                final_status=status
                try:await writer.finish()
                except Exception:final_status='FAILED'
                await asyncio.to_thread(history.close,final_status)
            try:await asyncio.shield(complete_history())
            except Exception as exc:print('VOICE_HISTORY_CLOSE_PENDING:',type(exc).__name__,flush=True)
            turns.clear();actions.pending=None
        # The independent BE job now owns MOVE and arrival SPEAK. Leave
        # the audio device free and do not cancel the job on chat shutdown.
        if once or dispatched:return dispatched
