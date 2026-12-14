"""Registered depth overlays and Ken-specific, same-exposure anchor selection.

Boxes only provide a range estimate. They never become a map coordinate, an
incident, a new track, or evidence that a foot crossed a restricted boundary.
"""
import math
from functools import lru_cache

from .contracts import StepError
from .fall_depth import measure_person, registered_depth
from .fall_observation import bbox, overlap
from .patrol_sensing import depth_at

# COCO17 indices. Start from the pelvis where possible, then use one
# anatomical segment. Do not mix an ankle with another subject's torso.
PAIRS = (
    (11, 12, 'hip', 'hip'),
    (11, 5, 'hip', 'shoulder'), (12, 6, 'hip', 'shoulder'),
    (11, 13, 'hip', 'knee'), (12, 14, 'hip', 'knee'),
    (13, 15, 'knee', 'ankle'), (14, 16, 'knee', 'ankle'),
    (5, 7, 'shoulder', 'elbow'), (6, 8, 'shoulder', 'elbow'),
    (5, 0, 'shoulder', 'head'), (6, 0, 'shoulder', 'head'),
    (5, 6, 'shoulder', 'shoulder'),
)


def is_ken(result, detection):
    if not isinstance(detection, dict) or detection.get('pose_source') == 'BASE':
        return False
    return (detection.get('subject') == 'DOLL'
            or detection.get('pose_source') in ('KEN', 'BASE_MATCHED_KEN')
            or (detection.get('pose_source') is None
                and result.get('algorithm') == 'yolov8n-pose-ken-fall-v2-base-fallback'
                and result.get('overlay', {}).get('base_fallback_reason') == ''))


def match(result, person):
    overlay = result.get('overlay')
    if not isinstance(overlay, dict) or not isinstance(person, dict):
        return None
    track = person.get('track_id')
    rev = person.get('tracking_revision')
    if type(track) is not int or track < 0 or not rev or overlay.get('tracking_revision') != rev:
        return None
    boxes = overlay.get('detections')
    if not isinstance(boxes, list) or len(boxes) > 8:
        return None
    items = [b for b in boxes if isinstance(b, dict) and type(b.get('track_id')) is int and b['track_id'] == track]
    if len(items) != 1:
        return None
    return items[0]


def joints(box):
    bounds = bbox(box.get('bbox'))
    raw = box.get('keypoints')
    if not bounds or not isinstance(raw, dict) or len(raw) > 17:
        return {}
    x, y, w, h = bounds
    points = {}
    for idx, value in raw.items():
        if not isinstance(value, (list, tuple)) or len(value) != 3:
            continue
        if type(idx) is str and idx.isascii() and len(idx) <= 2 and idx.isdigit():
            idx = int(idx)
        if type(idx) is not int or not 0 <= idx < 17 or not all(
                type(v) in (float, int) and math.isfinite(v) for v in value):
            continue
        u, v, score = value
        if x <= u < x + w and y <= v < y + h and .6 <= score <= 1:
            points[idx] = dict(x=u, y=v)
    return points


def box_estimate(values, bounds):
    """A central foreground patch for display only. Reject sparse / mixed returns."""
    import numpy as np
    h, w = values.shape
    x, y, bw, bh = bounds
    x0, x1 = round((x + .22*bw)*w), round((x + .78*bw)*w)
    y0, y1 = round((y + .18*bh)*h), round((y + .82*bh)*h)
    roi = values[y0:y1:max(1, (y1-y0)//24), x0:x1:max(1, (x1-x0)//24)]
    if roi.size < 20:
        return None
    valid = roi[(roi >= .2) & (roi <= 4.)]
    if valid.size < max(15, .35*roi.size):
        return None
    lower = np.percentile(valid, 25)
    cluster = valid[np.abs(valid-lower) <= .06]
    if cluster.size < max(12, .35*valid.size):
        return None
    return float(np.median(cluster))


def add_ranges(result, pair, size, config):
    """Use only the registered depth paired with the submitted RGB frame."""
    overlay = result.get('overlay')
    if not isinstance(overlay, dict) or (overlay.get('width'), overlay.get('height')) != size:
        return None
    boxes = overlay.get('detections')
    if not isinstance(boxes, list) or not 1 <= len(boxes) <= 8:
        return None
    for box in boxes:
        if isinstance(box, dict):
            box.pop('depth_m', None)
            box.update(range_quality='UNAVAILABLE', map_quality='UNAVAILABLE')
    if not pair or not config or (pair[0].width, pair[0].height) != size:
        return None
    frame = registered_depth(pair, config)
    if frame is None:
        return None
    values = frame[0]
    width, height = size
    for box in boxes:
        if not isinstance(box, dict) or not (bounds := bbox(box.get('bbox'))):
            continue
        points = joints(box)
        depths = {}
        for i in (11, 12, 5, 6, 13, 14, 15, 16, 7, 8, 0):
            if i not in points:
                continue
            p = points[i]
            z = depth_at(values, p['x']*width, p['y']*height)
            if z is not None:
                depths[i] = z
        for a, b, _, _ in PAIRS:
            if a not in depths or b not in depths or abs(depths[a]-depths[b]) > (.24 if is_ken(result,box) else .65):
                continue
            if math.hypot((points[a]['x']-points[b]['x'])*width, (points[a]['y']-points[b]['y'])*height) < 5:
                continue
            box.update(depth_m=round((depths[a]+depths[b])/2, 3), range_quality='MEASURED')
            break
        else:
            if any(other is not box and isinstance(other, dict) and bbox(other.get('bbox'))
                   and overlap(bounds, other['bbox']) > .1 for other in boxes):
                continue
            z = box_estimate(values, bounds)
            if z is not None:
                box.update(depth_m=round(z, 3), range_quality='ESTIMATED')
    return frame


def alternative_anchors(result, person, pair, config, diagnostics, frame=None):
    """Fallback for a provider-confirmed Ken with a unique, matching track."""
    box = match(result, person)
    if not is_ken(result, box) or not (result.get('suspected_fall') and not result.get('_depth_only_candidate')):
        return None
    if (type(box.get('confidence')) not in (float, int) or not .5 <= box['confidence'] <= 1
            or not bbox(box.get('bbox')) or not bbox(person.get('bbox'))
            or overlap(box['bbox'], person['bbox']) < .6):
        return None
    if any(b is not box and (not isinstance(b, dict) or not bbox(b.get('bbox'))
            or overlap(box['bbox'], b['bbox']) > 0) for b in result['overlay']['detections']):
        return None
    points = joints(box)
    if frame is None:
        frame = registered_depth(pair, config)
    if frame is None:
        return None
    for a, b, first, second in PAIRS:
        if a not in points or b not in points:
            continue
        trial = measure_person(pair, [points[a],points[b]], config, registered=frame)
        if trial is None:
            continue
        length = math.dist(*trial[0])
        if not .012 <= length <= (.14 if a == 11 and b == 12 else .21):
            continue
        diagnostics.update(primary_reason=diagnostics.get('reason'), reason='READY',
                           fallback_joints=[a,b], measured_anchors=2)
        return trial, [first,second]
    return None


@lru_cache(maxsize=2)
def _session_grid(path, map_hash):
    from .map_tools import load_trinary_grid
    return load_trinary_grid(path)


def ray_blocked(grid, origin, target):
    """Check the actual camera ray in the static grid, ignoring its end cell."""
    x0,y0,yaw = grid['origin']
    resolution, w, h = grid['resolution'],grid['width'],grid['height']
    c,s = math.cos(yaw),math.sin(yaw)
    def cell(x,y):
        u,v = x-x0,y-y0
        return math.floor((c*u+s*v)/resolution), math.floor((-s*u+c*v)/resolution)
    x,y = origin
    dx,dy = target[0]-x,target[1]-y
    n = min(2048, max(1, math.ceil(math.hypot(dx,dy)*2/resolution)))
    last = cell(*target)
    for i in range(n+1):
        u,v = cell(x+i*dx/n, y+i*dy/n)
        if not 0 <= u < w or not 0 <= v < h:
            return True
        if (u,v) != last and grid['data'][v*w+u] >= 65:
            return True
    return False


def clear_view(worker, tf, position):
    path = worker.get('navigation_runtime', {}).get('map_yaml')
    if not path:
        return True  # No static asset in legacy deployments.
    try:
        grid = _session_grid(path, worker['navigation_session']['map_asset_hash'])
        return not ray_blocked(grid, (tf.translation.x, tf.translation.y), (position['xM'],position['yM']))
    except (StepError, OSError, ValueError, KeyError, ImportError):
        return False
