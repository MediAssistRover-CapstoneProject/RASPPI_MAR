"""Ken-only, image-scoped floor review. Never feeds restricted-zone geometry."""
from dataclasses import dataclass
from datetime import datetime
import math
import time
from uuid import UUID

from .contracts import StepError
from .fall_observation import bbox, overlap
from .fall_ranging import is_ken, joints
from .patrol_sensing import stamp_ns

ALGORITHMS = ('yolov8n-pose-ken-fall-v2', 'yolov8n-pose-ken-fall-v2-base-fallback')
RANK = {'KEN_BOX_CLUSTER': 1, 'KEN_JOINT_CLUSTER': 2}


@dataclass(frozen=True)
class Estimate:
    key: tuple
    method: str
    location: dict


def project(observer, result, box, pair, size, revision, now):
    if (not pair or not observer.config.get('depth') or (pair[0].width,pair[0].height) != size
            or abs(stamp_ns(pair[0])/1e9-now) > .04):
        return None
    context = observer.adapter.worker.get('navigation_session') or {}
    can_map = (revision and context.get('session_id') == revision[0] and type(revision[1]) is int
               and revision[1] >= 1 and context.get('map_id') and context.get('map_asset_hash')
               and observer.current_revision() == revision)
    from rclpy.time import Time
    from tf2_ros import TransformException
    from .ken_estimate import estimate_sample
    rgb = pair[0]
    ros = observer.adapter.cfg['ros']
    stamp = Time.from_msg(rgb.header.stamp)
    try:
        tf = (observer.adapter.tf_buffer.lookup_transform(ros['map_frame'],rgb.header.frame_id,stamp)
              if can_map else None)
    except TransformException:
        tf = None
    try:
        if tf is None:
            # A localization gap need not conceal a stationary low object.
            # Local base coordinates are exclusively for the observation test.
            base = ros.get('base_frame','')
            if base.rsplit('/',1)[-1] != 'base_footprint':
                return None
            tf = observer.adapter.tf_buffer.lookup_transform(base,rgb.header.frame_id,stamp)
            return estimate_sample(result,box,pair,observer.config['depth'],tf.transform,
                                   observer.adapter.worker,base_only=True)
        point = estimate_sample(result,box,pair,observer.config['depth'],tf.transform,observer.adapter.worker)
    except (TransformException, StepError, ValueError, ArithmeticError):
        return None
    if not point or observer.current_revision() != revision:
        return None
    return dict(point, navigationSessionId=revision[0],initializationRevision=revision[1],
                mapId=context['map_id'],mapAssetHash=context['map_asset_hash'])


class KenFloorReview:
    """One unambiguous doll. Reset association on a new capture context or conflicting identity."""
    def __init__(self):
        self.sequence = 900_000_000
        self.reset()

    def reset(self):
        self.last = self.source = self.track = self.context = self.box = None
        self.history = []
        self.upright = None
        self.transition = False
        self.moving = None

    def _track(self, item, context, bounds, now, moving):
        incoming = item.get('track_id')
        if incoming is not None and (type(incoming) is not int or not 0 <= incoming <= 1_000_000_000):
            self.reset()
            return False
        same = (self.context == context and self.last is not None and 0 < now-self.last <= 1.15
                and (self.source is None or incoming is None or self.source == incoming))
        old = self.upright if same and not moving else None
        x,y,w,h = bounds
        falling = False
        if old and 0 < now-old[0] <= 1.35:
            left,top,width,height = old[1]
            pivot = left+width*.5
            falling = (h <= .68*height and y >= top+.33*height and w >= 1.2*width
                       and x-.2*height <= pivot <= x+w+.2*height
                       and abs(y+h-top-height) <= .4*height)
        if not same or (overlap(self.box,bounds) < (.20 if moving else .42) and not falling):
            self.reset()
        if self.track is None:
            self.sequence += 1
            self.track = incoming if incoming is not None else self.sequence
        if incoming is not None:
            self.source = incoming
        if self.moving != moving or falling:
            self.history = []
        if moving:
            self.transition = False
            self.upright = None
        if falling:
            self.transition = True
            self.upright = None
        self.context,self.last,self.box,self.moving = context,now,bounds,moving
        return True

    def _consistent(self, raw, pair, now, moving):
        if raw is None or not pair:
            self.history = []
            return None
        stamp = stamp_ns(pair[1])
        if stamp <= 0 or (self.history and stamp <= self.history[-1][0]):
            return None
        def coordinates(p):
            return p['baseXY'] if 'baseXY' in p else (p['xM'],p['yM'])
        if any(('baseXY' in p) != ('baseXY' in raw) or
               math.dist(coordinates(raw),coordinates(p)) > (.12 if moving else .085)
               for _,_,p in self.history):
            self.history = []
        self.history = [row for row in self.history if now-row[1] <= 2.4][-9:]
        self.history.append((stamp,now,raw))
        if raw['estimateMethod']=='KEN_JOINT_CLUSTER' and len(self.history)>=2 and all(
                row[2]['estimateMethod']=='KEN_JOINT_CLUSTER' for row in self.history[-2:]):
            return 'KEN_JOINT_CLUSTER'
        return 'KEN_BOX_CLUSTER' if len(self.history)>=3 else None

    def update(self, observer, result, pair, size, captured, session, revision, moving):
        """Return an independent fall-only result, optional estimate and observation request."""
        original = (result, None, None)
        overlay = result.get('overlay')
        boxes = overlay.get('detections') if isinstance(overlay,dict) else None
        if (result.get('algorithm') not in ALGORITHMS or not isinstance(boxes,list) or len(boxes)!=1
                or not is_ken(result,boxes[0]) or (overlay.get('width'),overlay.get('height'))!=size):
            self.reset()
            return original
        box = dict(boxes[0])
        bounds = bbox(box.get('bbox'))
        score = box.get('confidence')
        try:
            rev = str(UUID(overlay['tracking_revision']))
            now = datetime.fromisoformat(captured.replace('Z','+00:00')).timestamp()
            image_at = datetime.fromisoformat(overlay['captured_at'].replace('Z','+00:00')).timestamp()
        except (KeyError, TypeError, AttributeError, ValueError):
            self.reset()
            return original
        if (not bounds or type(score) not in (float,int) or not .50 <= score <= 1.
                or not -.5 <= time.time()-now <= 1.5 or abs(now-image_at) > .005
                or rev != overlay['tracking_revision'] or overlay.get('camera_moving',moving) != moving):
            self.reset()
            return original
        if not self._track(box,(session,rev,revision),bounds,now,moving):
            return original
        key = (session,rev,self.track)
        person = result.get('person')
        if person is not None:
            if (not isinstance(person,dict) or person.get('tracking_revision') != rev
                    or person.get('track_id') != box.get('track_id') or not bbox(person.get('bbox'))
                    or overlap(person['bbox'],bounds)<.6):
                self.reset()
                return original
            person = dict(person,track_id=self.track)
        source_track = box.get('track_id')
        box['track_id'] = self.track
        result = dict(result,overlay=dict(overlay,detections=[box]))
        if person is not None:
            result['person']=person
        if source_track is not None and source_track != self.track:
            # The detector can acquire a native ID after a few box-only
            # frames. Keep the initial event key across all fall consumers.
            for name in ('observation_candidate','floor_candidate','moving_floor_candidate'):
                candidate = result.get(name)
                if not isinstance(candidate,dict) or candidate.get('track_id') != source_track:
                    continue
                target = candidate.get('person') if name != 'observation_candidate' else candidate
                if (not isinstance(target,dict) or target.get('tracking_revision') != rev
                        or target.get('track_id') != source_track or not bbox(target.get('bbox'))
                        or overlap(target['bbox'],bounds)<.6):
                    continue
                candidate = dict(candidate,track_id=self.track)
                if name != 'observation_candidate':
                    candidate['person']=dict(target,track_id=self.track)
                result[name]=candidate
        width,height=size
        _,_,w,h=bounds
        aspect=w*width/(h*height)
        sparse=len(joints(box)) <= 1
        provider=result.get('suspected_fall') is True
        marked=box.get('state') in ('SUSPECTED_FALL','PERSON_ON_FLOOR')
        if not moving and not provider and not marked and aspect < .72 and score >= .65 and h >= .12:
            self.upright=(now,bounds)
            self.transition=False
        # No inference of a floor posture from a single foot or a short box alone.
        low = (aspect >= 1.35 and w*width >= 22 and h*height >= 7) or self.transition
        end_on = not low and aspect >= .85 and score >= .75 and w*width >= 18 and h*height >= 10
        relevant=provider or marked or (sparse and (low or end_on)) or box.get('state')=='OBSERVING'
        if not relevant:
            self.history=[]
            return result,None,None
        raw=project(observer,result,box,pair,size,revision,now)
        method=self._consistent(raw,pair,now,moving)
        duration = now-self.history[0][1] if self.history else 0.
        required = 2 if method == 'KEN_JOINT_CLUSTER' else 3
        stable = (method is not None and sparse and score>=.60 and
                  ((low and len(self.history)>=required and duration>=.5)
                   or (end_on and len(self.history)>=4 and duration>=1.)))
        if raw and sparse and (low or end_on) and box.get('state')=='PERSON':
            box['state']='OBSERVING'
        if moving:
            if not stable:
                return result,None,None
            # Only an observation hold. Never create a new fall suspicion from
            # a moving-camera cluster; stationary observations start from zero.
            candidate = dict(version=1,phase='OBSERVATION_CANDIDATE',
                             reason='END_ON_LOWER_BODY' if end_on else 'PARTIAL_LOW_HORIZONTAL_POSTURE',
                             track_id=self.track,
                             tracking_revision=rev,bbox=bounds,continuous_duration_sec=duration,
                             visual_quality=dict(person_confidence=score))
            box['state']='OBSERVING'
            return result,None,candidate
        if observer.camera_moving():
            self.history=[]
            return result,None,None
        estimate=None
        if method and 'baseXY' not in raw and revision and observer.stationary_revision()==revision:
            location=dict(raw,capturedAt=captured)
            location.pop('estimateMethod')
            estimate=Estimate(key,method,location)
            box.update(range_quality='ESTIMATED',map_quality='ESTIMATED',
                       depth_m=location['rangeM'],estimate_method=method)
        if (stable and (estimate or 'baseXY' in raw) and not provider and not result.get('floor_candidate')):
            result.update(suspected_fall=True,confidence=score,detection_kind='PERSON_ON_FLOOR',
                          suspicion_basis='KEN_RGBD_LOW_CLUSTER',visual_review_eligible=True)
            box['state']='PERSON_ON_FLOOR'
            provider=True
        if provider:
            if person is None:
                result['person']=dict(track_id=self.track,tracking_revision=rev,bbox=bounds,
                                      image_width=width,image_height=height)
            if (result.get('detection_kind')=='PERSON_ON_FLOOR' and sparse
                    and (marked or result.get('suspicion_basis')=='DOLL_UPRIGHT_TO_LOW')):
                result['visual_review_eligible']=True
        return result,estimate,None
