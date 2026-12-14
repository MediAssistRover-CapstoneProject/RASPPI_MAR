"""Hold local patrol motion while BE commits a scoped observation."""
import asyncio
import hashlib
import json
import logging
import math
import time
from uuid import UUID, uuid4


REASONS = {'LOW_HORIZONTAL_POSTURE', 'PARTIAL_LOW_HORIZONTAL_POSTURE', 'END_ON_LOWER_BODY'}
TERMINAL = {'CLEAR', 'INCIDENT', 'INCONCLUSIVE', 'EXPIRED', 'CANCELLED', 'PREEMPTED'}


def bbox(value):
    if (not isinstance(value, list) or len(value) != 4
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in value)
            or min(value) < 0 or min(value[2:]) <= 0
            or value[0] + value[2] > 1.000001 or value[1] + value[3] > 1.000001):
        return None
    return value


def overlap(a, b):
    width = max(0., min(a[0]+a[2], b[0]+b[2])-max(a[0], b[0]))
    height = max(0., min(a[1]+a[3], b[1]+b[3])-max(a[1], b[1]))
    intersection = width * height
    return intersection / max(1e-9, a[2]*a[3]+b[2]*b[3]-intersection)


def report_identity(result, provider_session):
    """Only the person that produced the event owns its reporting cooldown."""
    person = result.get('person')
    if not isinstance(person, dict) and result.get('detection_kind') == 'FALL_TRANSITION':
        overlay = result.get('overlay')
        if isinstance(overlay, dict) and isinstance(overlay.get('detections'), list):
            matches = [item for item in overlay['detections'] if isinstance(item, dict)
                       and item.get('state') == 'SUSPECTED_FALL' and type(item.get('track_id')) is int]
            if len(matches) == 1:
                person = dict(track_id=matches[0]['track_id'], tracking_revision=overlay.get('tracking_revision'))
    if not isinstance(person, dict):
        candidate = result.get('floor_candidate')
        person = candidate.get('person') if isinstance(candidate, dict) else None
    if not isinstance(person, dict) or type(person.get('track_id')) is not int:
        return None
    try:revision = str(UUID(person.get('tracking_revision')))
    except (ValueError, TypeError, AttributeError):return None
    return provider_session, revision, person['track_id']


class FallObservation:
    def __init__(self, observer):
        self.observer = observer
        self.enabled = observer.config.get('observation_pause_enabled', True)
        self.task = None
        self.body = None
        self.box = None
        self.fresh_after = math.inf
        self.latest = None
        self.reporting = False
        self.incident_reported = False
        self.cooldowns = []
        self.key = None
        self.next_candidate = 0.
        self.gate_counts = {}

    def _count_gate(self, reason):
        self.gate_counts[reason] = self.gate_counts.get(reason, 0) + 1

    def diagnostics(self):
        counts = self.gate_counts
        self.gate_counts = {}
        return counts

    async def request(self, path, body=None):
        raw = await asyncio.to_thread(self.observer.be.request, path, body, timeout=2.)
        value = json.loads(raw) if isinstance(raw, (str, bytes)) else raw
        if not isinstance(value, dict):
            raise ValueError('INVALID_OBSERVATION_RESPONSE')
        return value

    def matched(self, result):
        if self.box is None or not isinstance(result, dict):
            return None
        overlay = result.get('overlay')
        if not isinstance(overlay, dict):return None
        items = overlay.get('detections', [])
        if not isinstance(items, list):return None
        if self.key is not None and overlay.get('tracking_revision') is not None:
            if overlay['tracking_revision'] != self.key[1]:return None
            items = [item for item in items if isinstance(item, dict) and item.get('track_id') == self.key[2]]
        ranked = sorted(((overlap(self.box, box), item) for item in items if isinstance(item, dict)
                         and (box := bbox(item.get('bbox'))) is not None),
                        key=lambda value: value[0], reverse=True)
        if not ranked or ranked[0][0] < .25:
            return None
        if len(ranked) > 1 and ranked[1][0] >= ranked[0][0] - .10:
            return None
        return ranked[0][1]

    def offer(self, worker, result, captured_at, captured_mono, provider_session, *, depth_candidate=None):
        if not self.enabled:
            self._count_gate('PAUSE_DISABLED')
            return
        now = time.monotonic()
        match = self.matched(result)
        if self.body is not None and captured_mono >= self.fresh_after:
            self.latest = (captured_mono, match.get('state') if match else None)
            if match is not None:self.box = bbox(match['bbox'])
        candidate = result.get('observation_candidate')
        if self.task is not None:
            if isinstance(candidate, dict):self._count_gate('OBSERVATION_ALREADY_ACTIVE')
            return
        if now < self.next_candidate:
            if isinstance(candidate, dict):self._count_gate('LOCAL_CANDIDATE_COOLDOWN')
            return
        if candidate is None:
            self._count_gate('AI_CANDIDATE_NONE')
            return
        self._count_gate('AI_CANDIDATE_SEEN')
        step = worker.active
        if not isinstance(candidate, dict):
            self._count_gate('CANDIDATE_INVALID_SHAPE')
            return
        if (type(candidate.get('version')) is not int or candidate.get('version') != 1
                or not isinstance(candidate.get('reason'), str) or candidate.get('reason') not in REASONS
                or candidate.get('phase') != 'OBSERVATION_CANDIDATE'
                or type(candidate.get('track_id')) is not int or candidate['track_id'] < 0):
            self._count_gate('CANDIDATE_INVALID_FIELDS')
            return
        if not step or step.get('stepType') != 'MOVE' or step.get('params', {}).get('mode') != 'PATROL':
            self._count_gate('STEP_NOT_PATROL_MOVE')
            return
        if not worker.connection_ready or worker.shutting_down or worker.session_fault:
            self._count_gate('WORKER_NOT_READY')
            return
        if not 0 <= now-captured_mono <= 1.5:
            self._count_gate('FRAME_STALE')
            return
        duration = candidate.get('continuous_duration_sec')
        box = bbox(candidate.get('bbox'))
        quality = candidate.get('visual_quality', {})
        if (type(duration) not in (int, float) or not math.isfinite(duration) or duration < .5
                or box is None or not isinstance(quality, dict)):
            self._count_gate('CANDIDATE_QUALITY_MISSING')
            return
        try:tracking_revision = str(UUID(candidate.get('tracking_revision')))
        except (ValueError, TypeError, AttributeError):
            self._count_gate('TRACKING_REVISION_INVALID')
            return
        # Only the locally constructed multi-exposure RGB-D request can
        # lack joints. A flag sent by an image provider cannot opt into this.
        checks = ((('person_confidence', .60),) if candidate is depth_candidate
                  else (('person_confidence', .4), ('min_keypoint_confidence', .5)))
        for key, minimum in checks:
            confidence = quality.get(key)
            if type(confidence) not in (int, float) or not math.isfinite(confidence) or not minimum <= confidence <= 1:
                self._count_gate('POSE_CONFIDENCE_LOW')
                return
        key = provider_session, tracking_revision, candidate['track_id']
        self.cooldowns = [(until, old) for until, old in self.cooldowns if until > now][-64:]
        if any(key == old for _, old in self.cooldowns):
            self._count_gate('TRACK_COOLDOWN')
            return
        manual = worker.manual_context()
        if manual is not None and manual.manual_drive.busy(manual.gamepad):
            self._count_gate('MANUAL_DRIVE_ACTIVE')
            return
        capture_id = hashlib.sha256((provider_session + ':' + tracking_revision
                                    + ':' + captured_at).encode()).hexdigest()
        self.body = dict(observationId=str(uuid4()), monitoringSessionId=self.observer.monitoring_session,
                         jobId=step['jobId'], jobStepId=step['jobStepId'], operationKey=step['operationKey'],
                         detectedAt=captured_at, trackId=candidate['track_id'], trackingRevision=tracking_revision,
                         candidateReason=candidate['reason'], continuousDurationSec=min(duration,30.), captureId=capture_id)
        self.box = box
        self.key = key
        self.latest = None
        self.reporting = self.incident_reported = False
        self.fresh_after = math.inf
        self._count_gate('OBSERVATION_REQUEST_STARTED')
        logging.info('FALL_OBSERVATION_CANDIDATE_ACCEPTED step=%s track=%d reason=%s duration=%.2f',
                     step['jobStepId'], candidate['track_id'], candidate['reason'], min(duration, 30.))
        begin_hold = getattr(worker.adapter, 'begin_fall_motion_hold', None)
        if begin_hold is not None:
            try:
                begin_hold(self.body['observationId'])
                logging.info('FALL_OBSERVATION_LOCAL_HOLD observation=%s step=%s',
                             self.body['observationId'], step['jobStepId'])
            except Exception as error:
                logging.warning('FALL_OBSERVATION_LOCAL_HOLD_FAILED code=%s', type(error).__name__)
        self.task = asyncio.create_task(self.run(worker, dict(self.body)))

    def report_id(self, result, captured_mono):
        person = result.get('person')
        person_box = bbox(person.get('bbox')) if isinstance(person, dict) else None
        match = self.matched(result)
        if (self.body is None or captured_mono < self.fresh_after
                or self.observer.camera_moving() or match is None or person_box is None
                or overlap(person_box, match['bbox']) < .5
                or person.get('track_id') is not None and person['track_id'] != match.get('track_id')):
            return None
        self.reporting = True
        return self.body['observationId']

    def report_finished(self, observation_id, success):
        if self.body is not None and self.body['observationId'] == observation_id:
            self.reporting = False
            self.incident_reported = success

    async def run(self, worker, body):
        path = '/api/v1/pi/fall-observations/' + body['observationId']
        deadline = time.monotonic() + 20.
        stop_seen = observe_started = None
        completed = False
        try:
            # Same id on retry: a lost HTTP response must never acquire two holds.
            for attempt in range(2):
                try:
                    value = await self.request('/api/v1/pi/fall-observations', body)
                    break
                except Exception:
                    if attempt:raise
                    await asyncio.sleep(.5)
            logging.info('FALL_OBSERVATION_REQUESTED observation=%s step=%s', body['observationId'], body['jobStepId'])
            while time.monotonic() < deadline:
                if value.get('state') in TERMINAL:
                    logging.info('FALL_OBSERVATION_TERMINAL observation=%s state=%s reason=%s',
                                 body['observationId'], value.get('state'), value.get('completionReason'))
                    completed = True
                    return
                if self.incident_reported:
                    completed = True
                    return
                now = time.monotonic()
                if value.get('stopConfirmedAt') is not None:
                    if stop_seen is None:
                        settle_seconds = float(value.get('settleSeconds', .5))
                        observe_seconds = float(value.get('observeSeconds', 3.))
                        if not (0 <= settle_seconds <= 5 and 0 < observe_seconds <= 15):
                            raise ValueError('INVALID_OBSERVATION_WINDOW')
                        stop_seen = now
                        self.fresh_after = now + settle_seconds
                    active = worker.active
                    manual = worker.manual_context()
                    preempted = (active is not None and active.get('jobStepId') != body['jobStepId']
                                 or manual is not None and manual.manual_drive.busy(manual.gamepad))
                    if preempted or worker.shutting_down or worker.session_fault:
                        if value.get('state') != 'OBSERVING':
                            return
                        await self.request(path + '/complete', {'outcome': 'INCONCLUSIVE'})
                        completed = True
                        return
                    moving = self.observer.camera_moving()
                    if moving and observe_started is not None:
                        # The verification window must be continuously stationary;
                        # new motion never extends the BE's bounded lease.
                        observe_started = None
                        self.fresh_after = now + settle_seconds
                    if now >= self.fresh_after and not moving and observe_started is None:
                        observe_started = now
                        logging.info('FALL_OBSERVATION_STOPPED observation=%s', body['observationId'])
                    if observe_started is not None and now-observe_started >= observe_seconds:
                        # A full fall event may be in flight. Its atomic BE commit
                        # replaces this hold with INCIDENT before releasing it.
                        if self.reporting:
                            await asyncio.sleep(.25)
                            continue
                        latest = self.latest
                        clear = latest is not None and now-latest[0] <= 1.5 and latest[1] == 'PERSON'
                        outcome = 'CLEAR' if clear else 'INCONCLUSIVE'
                        await self.request(path + '/complete', {'outcome': outcome})
                        logging.info('FALL_OBSERVATION_COMPLETED observation=%s outcome=%s', body['observationId'], outcome)
                        completed = True
                        return
                await asyncio.sleep(.5)
                value = await self.request(path)
        except asyncio.CancelledError:
            raise
        except Exception as error:
            logging.info('FALL_OBSERVATION_UNAVAILABLE observation=%s step=%s code=%s',
                         body['observationId'], body['jobStepId'], getattr(error, 'code', type(error).__name__))
        finally:
            finish_hold = getattr(worker.adapter, 'end_fall_motion_hold', None)
            if finish_hold is not None:
                finish_hold(body['observationId'])
            now = time.monotonic()
            if self.key is not None:self.cooldowns.append((now+20., self.key))
            self.next_candidate = now + (10. if completed else 15.)
            self.body = self.box = self.latest = None
            self.key = None
            self.fresh_after = math.inf
            self.task = None
            # Publish the stopped/available state after releasing the local
            # hold so BE can resume without waiting for the periodic tick.
            request_heartbeat = getattr(worker, 'request_heartbeat', None)
            if request_heartbeat is not None:
                request_heartbeat()

    async def close(self):
        task = self.task
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
