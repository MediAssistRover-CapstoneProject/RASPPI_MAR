"""Small tmpfs audio reservation shared by the managed media and voice processes."""
import json
import math
import os
from pathlib import Path
import stat
import tempfile
import time
from datetime import datetime, timezone
from contextlib import contextmanager

OVERLAY_TOPIC = '/mediassist/ai/overlay'
OVERLAY_DATA_TOPIC = 'mar.ai.overlay.v1'
OVERLAY_MAX_AGE_SEC = 3.


def overlay_joints(detection):
    """Convert provider COCO17 keypoints to compact display-only triples."""
    packed = detection.get('joints')
    raw = detection.get('keypoints')
    if isinstance(packed, list) and len(packed) <= 17:
        entries = (point for point in packed if isinstance(point, list) and len(point) == 3)
    elif isinstance(raw, dict) and len(raw) <= 17:
        entries = ((i, x, y) for i, point in raw.items()
                   if isinstance(point, (list, tuple)) and len(point) == 3
                   for x, y, score in (point,) if type(score) in (int, float) and .55 <= score <= 1)
    else:
        return []
    joints = {}
    for index, x, y in entries:
        if type(index) is str and index.isascii() and index.isdigit() and len(index) <= 2:
            index = int(index)
        if (type(index) is int and 0 <= index < 17
                and all(type(n) in (int, float) and 0 <= n <= 1 for n in (x, y))):
            joints[index] = [index, round(x, 3), round(y, 3)]
    return [joints[index] for index in sorted(joints)]


def overlay_value(value, now=None, *, algorithm=None):
    """Bound optional display metadata; it never authorizes motion or an alert."""
    if not isinstance(value,dict) or value.get('status') not in ('OK','PAUSED','DEGRADED'):
        raise ValueError('INVALID_OVERLAY_STATUS')
    stamp=value.get('captured_at')
    if not isinstance(stamp,str) or not 16<=len(stamp)<=40:raise ValueError('INVALID_OVERLAY_TIME')
    captured=datetime.fromisoformat(stamp.replace('Z','+00:00'))
    if captured.utcoffset() is None:raise ValueError('INVALID_OVERLAY_TIME')
    age=(time.time() if now is None else now)-captured.timestamp()
    if not -.5<=age<=OVERLAY_MAX_AGE_SEC:raise ValueError('STALE_OVERLAY')
    width,height=value.get('width'),value.get('height')
    if any(type(n) is not int or not 32<=n<=640 for n in (width,height)):raise ValueError('INVALID_OVERLAY_SIZE')
    raw=value.get('detections')
    if not isinstance(raw,list) or len(raw)>8:raise ValueError('INVALID_OVERLAY_DETECTIONS')
    # The original Ken-first service did not send a subject. An explicit
    # empty fallback reason means the Ken pass supplied every box. Never
    # infer Ken from a Base-only detection or merely from the model name.
    ken_only = (algorithm == 'yolov8n-pose-ken-fall-v2-base-fallback'
                and value.get('base_fallback_reason') == '')
    boxes=[]
    for detection in raw:
        if not isinstance(detection,dict):raise ValueError('INVALID_OVERLAY_BOX')
        box=detection.get('bbox');confidence=detection.get('confidence');track=detection.get('track_id')
        if (not isinstance(box,list) or len(box)!=4
                or any(type(n) not in (int,float) or not math.isfinite(n) or not 0<=n<=1 for n in box)
                or box[2]<=0 or box[3]<=0 or box[0]+box[2]>1.000001 or box[1]+box[3]>1.000001
                or type(confidence) not in (int,float) or not math.isfinite(confidence) or not 0<=confidence<=1
                or track is not None and (type(track) is not int or not 0<=track<=1_000_000_000)
                or detection.get('state') not in ('PERSON','OBSERVING','SUSPECTED_FALL','PERSON_ON_FLOOR')):
            raise ValueError('INVALID_OVERLAY_BOX')
        # Round endpoints, then derive size. Rounding x and width separately
        # can turn a valid edge box into x+width=1.0001, rejected on the next hop.
        left,top=round(box[0],4),round(box[1],4)
        right,bottom=round(min(1.,box[0]+box[2]),4),round(min(1.,box[1]+box[3]),4)
        if right<=left or bottom<=top:continue
        clean = dict(track_id=track,bbox=[left,top,round(right-left,4),round(bottom-top,4)],
                     confidence=round(confidence,3),state=detection['state'])
        source = detection.get('pose_source')
        if (detection.get('subject') == 'DOLL' or
                (detection.get('subject') is None and
                 (source in ('KEN', 'BASE_MATCHED_KEN') or (source is None and ken_only)))):
            clean['subject'] = 'DOLL'
        # Optional display-only RGB-D hints from the same frame. A range by
        # itself is never evidence of a location in the navigation map.
        quality = detection.get('range_quality')
        depth = detection.get('depth_m')
        if quality in ('MEASURED', 'ESTIMATED') and type(depth) in (int, float) and .2 <= depth <= 4.:
            clean.update(depth_m=round(depth, 3), range_quality=quality)
        elif 'range_quality' in detection or 'depth_m' in detection:
            clean['range_quality'] = 'UNAVAILABLE'
        map_quality = detection.get('map_quality')
        if map_quality in ('VERIFIED', 'ESTIMATED', 'UNAVAILABLE'):
            clean['map_quality'] = map_quality if 'depth_m' in clean else 'UNAVAILABLE'
        if (clean.get('subject') == 'DOLL' and clean.get('map_quality') == 'ESTIMATED'
                and clean.get('range_quality') == 'ESTIMATED'
                and detection.get('estimate_method') in ('KEN_JOINT_CLUSTER','KEN_BOX_CLUSTER')):
            clean['estimate_method'] = detection['estimate_method']
        joints = overlay_joints(detection)
        if joints:
            clean['joints'] = joints
        boxes.append(clean)
    return dict(captured_at=stamp,width=width,height=height,status=value['status'],
                detections=boxes if value['status']=='OK' else [])


def overlay_packet(value, session_id, sequence, now=None):
    """Stay below the lossy data-channel MTU; keep the most relevant boxes."""
    clean=overlay_value(value,now)
    ranking={'SUSPECTED_FALL':0,'PERSON_ON_FLOOR':1,'OBSERVING':2,'PERSON':3}
    clean['detections'].sort(key=lambda d:(ranking[d['state']],-d['confidence']))
    packet=dict(v=1,media_session_id=session_id,seq=sequence,**clean)
    while True:
        encoded=json.dumps(packet,separators=(',',':'),allow_nan=False).encode()
        if len(encoded)<=1200:return encoded
        if not packet['detections']:raise ValueError('OVERLAY_TOO_LARGE')
        if packet['detections'][-1].pop('joints', None) is None:
            packet['detections'].pop()


def use_media_packages():
    """Keep LiveKit's dependencies out of the vendor ROS Python environment."""
    import sys
    packages = Path(__file__).resolve().parents[1] / '.venv' / 'media-site-packages'
    if packages.is_dir():
        sys.path.insert(0, str(packages))


def state_path():
    return Path('/dev/shm')/('mar-media-'+str(os.getuid())+'.json')


@contextmanager
def bridge_lock():
    import fcntl
    path=Path('/dev/shm')/('mar-media-worker-'+str(os.getuid())+'.lock')
    fd=os.open(path,os.O_RDWR|os.O_CREAT|os.O_NOFOLLOW|os.O_CLOEXEC,0o600)
    try:
        info=os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_uid!=os.getuid():raise RuntimeError('MEDIA_LOCK_OWNER_MISMATCH')
        try:fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise RuntimeError('MEDIA_ALREADY_RUNNING') from None
        yield
    finally:os.close(fd)


@contextmanager
def yield_wake_for_prompt():
    """Signal a short patient announcement without claiming the LiveKit reservation."""
    if os.name != 'posix':
        yield
        return
    import fcntl
    fd = os.open('/dev/shm/mar-sos-prompt-' + str(os.getuid()) + '.lock',
                 os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW | os.O_CLOEXEC, 0o600)
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid():
            raise OSError('SOS_PROMPT_LOCK_OWNER_MISMATCH')
        # Multiple prompt sources may wait for AudioLock. The last one to
        # finish (or exit unexpectedly) releases the wake listener.
        fcntl.flock(fd, fcntl.LOCK_SH)
        yield
    finally:
        os.close(fd)


def sos_prompt_active():
    if os.name != 'posix':
        return False
    import fcntl
    try:
        fd = os.open('/dev/shm/mar-sos-prompt-' + str(os.getuid()) + '.lock',
                     os.O_RDWR | os.O_NOFOLLOW | os.O_CLOEXEC)
        try:
            info = os.fstat(fd)
            if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid():
                return False
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        finally:
            os.close(fd)
    except BlockingIOError:
        return True
    except OSError:
        pass
    return False


def audio_reserved():
    if os.name!='posix':return False
    path=state_path()
    try:
        info=path.lstat()
        if not stat.S_ISREG(info.st_mode) or info.st_uid!=os.getuid() or info.st_size>2048:return False
        value=json.loads(path.read_text())
        if value.get('mode')!='ASSIST' or value.get('expiresMonotonic',0)<time.monotonic():return False
        current=Path('/proc',str(int(value['pid'])),'stat').read_text().rsplit(')',1)[1].split()
        return current[0]!='Z' and current[19]==value['startTicks']
    except (OSError,ValueError,TypeError,KeyError,IndexError):return False


class Reservation:
    def __init__(self,session):
        self.path=state_path();self.session=session
        self.ticks=Path('/proc/self/stat').read_text().rsplit(')',1)[1].split()[19]

    def refresh(self):
        value=dict(pid=os.getpid(),startTicks=self.ticks,mode='ASSIST',sessionId=self.session,
                   expiresMonotonic=time.monotonic()+4.)
        fd,name=tempfile.mkstemp(prefix='.mar-media-',dir=self.path.parent)
        try:
            with os.fdopen(fd,'w') as f:json.dump(value,f)
            os.replace(name,self.path)
        finally:Path(name).unlink(missing_ok=True)

    def close(self):
        try:
            value=json.loads(self.path.read_text())
            if value.get('pid')==os.getpid() and value.get('sessionId')==self.session:self.path.unlink(missing_ok=True)
        except (OSError,ValueError):pass


def configuration(worker):
    from .contracts import StepError
    from urllib.parse import urlsplit
    value=worker.setdefault('media',{})
    for key,default in dict(enabled=False,url='wss://media.mediassistrover.duckdns.org',
                            audio_input='auto',audio_output='auto',force_relay=False).items():value.setdefault(key,default)
    uri=urlsplit(value['url'])
    if type(value['enabled']) is not bool or type(value['force_relay']) is not bool or uri.scheme!='wss' or not uri.hostname or uri.username or uri.password or uri.query or uri.fragment or uri.path not in ('','/'):
        raise StepError('INVALID_MEDIA_CONFIG')
    for key in ('audio_input','audio_output'):
        if not isinstance(value[key],(str,int)) or isinstance(value[key],bool):raise StepError('INVALID_MEDIA_AUDIO_DEVICE')
    return value
