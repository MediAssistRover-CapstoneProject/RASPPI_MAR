"""Bounded enrichment of an accepted visual-only suspicion. Never creates an incident."""
import asyncio
import http.client
import json
import logging
import math
import time
from datetime import datetime

from .contracts import StepError
from .fall_ranging import is_ken, match, alternative_anchors
from .ken_floor_review import RANK


class PendingLocations:
    def __init__(self):
        self.entries = {}
        self.upload = None

    def accepted(self, event, response, key, revision):
        if (not key or not revision
                or 'trackId' not in event or event['trackId'] != key[2]
                or event.get('trackingRevision') != key[1]):
            return
        try:
            receipt = json.loads(response) if isinstance(response,(str,bytes)) else response
            if (not isinstance(receipt,dict) or receipt.get('detectionEventId') != event['eventId']
                    or not receipt.get('incidentId')
                    or receipt.get('locationPending',event.get('patientLocation') is None) is not True):
                return  # A coalesced event cannot take over another track's incident.
            when = datetime.fromisoformat(event['detectedAt'].replace('Z','+00:00')).timestamp()
        except (ValueError,KeyError,TypeError,AttributeError):
            return
        if len(self.entries) >= 8:
            self.entries.pop(next(iter(self.entries)))
        self.entries[key] = dict(event=event, detected=when, revision=revision, previous=None, attempts=0,
                                 rank=RANK.get(receipt.get('estimateMethod'),0),estimate_attempts={})

    async def _send(self, be, event_id, body, key, entry):
        for attempt in range(2):
            try:
                raw = await asyncio.to_thread(be.request, '/api/v1/pi/fall-events/'+event_id+'/location', body, timeout=2.)
                if 'estimateMethod' in body:
                    receipt = json.loads(raw) if isinstance(raw,(bytes,str)) else raw
                    method = body['estimateMethod']
                    if (isinstance(receipt,dict) and receipt.get('detectionEventId') == event_id
                            and receipt.get('estimateMethod') == method):
                        entry['rank'] = RANK[method]
                        logging.info('FALL_LOCATION_ESTIMATED event=%s method=%s range_m=%.3f',
                                     event_id,method,body['patientLocationEstimate']['rangeM'])
                    return
                logging.info('FALL_LOCATION_UPDATED event=%s range_m=%.3f',event_id,body['patientLocation']['rangeM'])
                return
            except (StepError, OSError, ValueError, http.client.HTTPException) as error:
                code = getattr(error,'code',type(error).__name__)
                if ('patientLocation' in body and code == 'NAVIGATION_SESSION_HTTP_422' and entry['attempts'] < 2
                        and time.time()-entry['detected'] < 10 and key not in self.entries):
                    # The navigation heartbeat may not have reached BE yet.
                    # Require two newer frames instead of retrying a stale fix.
                    entry['previous']=None
                    self.entries[key]=entry
                    logging.info('FALL_LOCATION_REMEASURE event=%s code=%s',event_id,code)
                    return
                if attempt or str(code).startswith('NAVIGATION_SESSION_HTTP_4'):
                    logging.info('FALL_LOCATION_UPDATE_REJECTED event=%s code=%s',event_id,code)
                    return
                await asyncio.sleep(.35)

    def observe(self, observer, result, pair, size, captured, session, revision, moving, *, estimate=None):
        if not self.entries:
            return
        now = time.time()
        for key,entry in list(self.entries.items()):
            if (key[0] != session or now-entry['detected'] > 12
                    or (revision and revision != entry['revision'])):
                del self.entries[key]
                logging.info('FALL_LOCATION_WINDOW_ENDED event=%s',entry['event']['eventId'])
        if (moving or not pair or not revision or not self.entries or observer.camera_moving()
                or (self.upload and not self.upload.done())):
            return
        overlay = result.get('overlay')
        if (not isinstance(overlay,dict) or (overlay.get('width'),overlay.get('height')) != size
                or (pair[0].width,pair[0].height) != size):
            return
        from .patrol_sensing import stamp_ns
        sample_time = datetime.fromisoformat(captured.replace('Z','+00:00')).timestamp()
        if not -.5 <= now-sample_time <= 1.5:
            return
        for key,entry in list(self.entries.items()):
            if not 0 < sample_time-entry['detected'] <= 12:
                continue
            person = dict(track_id=key[2], tracking_revision=key[1], image_width=size[0], image_height=size[1])
            box = match(result, person)
            if not is_ken(result,box):
                continue
            if (estimate and estimate.key == key and estimate.location.get('capturedAt') == captured
                    and (estimate.location.get('navigationSessionId'),estimate.location.get('initializationRevision')) == revision
                    and RANK.get(estimate.method,0) > entry['rank'] and observer.stationary_revision()==revision
                    and entry['estimate_attempts'].get(estimate.method,0) < 2):
                # Keep the original event open for a stronger fix. Never
                # promote a cluster to the verified patientLocation field.
                event = entry['event']
                entry['estimate_attempts'][estimate.method] = entry['estimate_attempts'].get(estimate.method,0)+1
                body = dict(monitoringSessionId=event['monitoringSessionId'], trackId=key[2],
                            trackingRevision=key[1], patientLocationEstimate=estimate.location,
                            estimateMethod=estimate.method)
                self.upload = asyncio.create_task(self._send(observer.be,event['eventId'],body,key,entry))
                return
            if box.get('state') not in ('SUSPECTED_FALL','PERSON_ON_FLOOR','OBSERVING'):
                # A low knee on a standing 30 cm doll is not a floor fix.
                entry['previous'] = None
                continue
            # Even when the provider's suspicion pulse has ended, the original
            # track must still have distinct body landmarks near the floor.
            person['bbox'] = box.get('bbox')
            probe = dict(result, person=person, suspected_fall=True, detection_kind='PERSON_ON_FLOOR',
                         visual_review_eligible=False)
            trial = alternative_anchors(probe,person,pair,observer.config['depth'],{})
            if trial is None:
                continue
            position = observer.patient_location(pair,probe,size,captured,revision,anchor_trial=trial)
            if not position or not -.06 <= position['floorHeightM'] <= .12:
                continue
            stamp = stamp_ns(pair[1])
            prior = entry['previous']
            entry['previous'] = (stamp,position)
            if (not prior or not 0 < stamp-prior[0] <= 1_500_000_000
                    or math.hypot(position['xM']-prior[1]['xM'],position['yM']-prior[1]['yM']) > .10):
                continue
            event = entry['event']
            del self.entries[key]
            body = dict(monitoringSessionId=event['monitoringSessionId'], trackId=key[2],
                        trackingRevision=key[1], patientLocation=position)
            entry['attempts'] += 1
            self.upload = asyncio.create_task(self._send(observer.be,event['eventId'],body,key,entry))
            return

    async def close(self):
        if self.upload is not None:
            self.upload.cancel()
            await asyncio.gather(self.upload,return_exceptions=True)
        self.entries.clear()
