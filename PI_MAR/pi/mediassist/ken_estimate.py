"""Single-exposure RGB-D estimate for a tracked, recumbent 30 cm Ken.

The caller owns posture, stationary-camera checks, track continuity and multi-frame
consensus. These measurements are never zone, movement or verified pose evidence.
"""
import math

from .contracts import StepError
from .fall_depth import MAX_SKEW_NS, registered_depth
from .fall_observation import bbox, overlap
from .fall_ranging import _session_grid, is_ken, joints, ray_blocked
from .patrol_sensing import camera_transform, depth_at, stamp_ns


def _candidate_box(result, box, rgb):
    overlay = result.get('overlay')
    if not isinstance(overlay, dict) or not is_ken(result, box):
        return None
    bounds = bbox(box.get('bbox'))
    boxes = overlay.get('detections')
    track, confidence = box.get('track_id'), box.get('confidence')
    if (not bounds or type(track) is not int or track < 0
            or type(confidence) not in (int, float) or not .50 <= confidence <= 1
            or (overlay.get('width'), overlay.get('height')) != (rgb.width, rgb.height)
            or not isinstance(boxes, list) or not 1 <= len(boxes) <= 8):
        return None
    matching = [item for item in boxes if isinstance(item, dict) and item.get('track_id') == track]
    if len(matching) != 1 or matching[0] != box:
        return None
    if any(other is not matching[0] and (not isinstance(other, dict) or not bbox(other.get('bbox'))
            or overlap(bounds, other['bbox']) > 0) for other in boxes):
        return None
    return bounds


def _axis(start, length, size):
    # Bound the projection cost even for a tightly cropped doll. Keep a border
    # around the box so a background wall cannot become the foreground target.
    import numpy as np
    left, right = int(start*size), min(size, math.ceil((start+length)*size))
    step = max(1, math.ceil((right-left)/56))
    margin = max(3, math.ceil((right-left)*.16))
    coords = np.arange(max(0, left-margin), min(size, right+margin), step)
    return coords, (coords >= left) & (coords < right), step


def _components(z, near):
    """Connect neighbouring samples only across small changes in optical depth."""
    import cv2
    import numpy as np
    h,w = near.shape
    links = np.zeros((2*h-1, 2*w-1), dtype=np.uint8)
    links[::2, ::2] = near
    links[::2, 1::2] = near[:, 1:] & near[:, :-1] & (np.abs(np.diff(z, axis=1)) <= .05)
    links[1::2, ::2] = near[1:] & near[:-1] & (np.abs(np.diff(z, axis=0)) <= .05)
    return cv2.connectedComponents(links, connectivity=4)[1][::2, ::2]


def _foreground(frame, bounds, tf, floor):
    import cv2
    import numpy as np
    values, matrix, distortion, _ = frame
    height, width = values.shape
    left, top, bw, bh = bounds
    if min(bw*width, bh*height) < 7:
        return None
    xs, in_x, sx = _axis(left, bw, width)
    ys, in_y, sy = _axis(top, bh, height)
    inside = in_y[:, None] & in_x[None, :]
    u,v = np.meshgrid(xs, ys)
    z = values[v,u]
    valid = np.isfinite(z) & (z >= .20) & (z <= 4.)
    count = np.count_nonzero(inside)
    if np.count_nonzero(inside & valid) < .25*count:
        return None
    z = np.where(valid, z, 0.)
    pixels = np.stack((u,v), axis=-1).astype(np.float32)
    rays = cv2.undistortPoints(pixels.reshape(-1,1,2), matrix, distortion).reshape(pixels.shape)
    rotation, offset = camera_transform(tf)
    xyz = np.dstack((rays*z[..., None], z)) @ rotation.T + offset
    above = xyz[..., 2] - floor
    border = valid & ~inside
    # A low doll projects only a few centimetres above the floor. Estimate
    # a small floor bias from the surrounding samples when they are coplanar.
    base = above[border & (abs(above) <= .045)]
    level = 0.
    if len(base) >= 12:
        median = float(np.median(base))
        if np.count_nonzero(abs(base-median) <= .008) >= .6*len(base):
            level = median
    near = valid & (above >= level+.009) & (above <= .12)
    labels = _components(z, near)
    counts = np.bincount(labels[inside])
    if len(counts) < 2:
        return None
    counts[0] = 0
    primary = int(counts.argmax())
    size = counts[primary]
    counts[primary] = 0
    if size < max(12, .08*count) or counts.max() >= size*.6:
        return None
    region = labels == primary
    selected = region & inside
    if np.count_nonzero(region & ~inside) > .25*size:
        return None
    us, vs, zs = u[selected], v[selected], z[selected]
    if np.ptp(us) < 2*sx or np.ptp(vs) < 2*sy:
        return None
    # Only use an object in the interior of the detection, with a distinct
    # surface in the surrounding image. A flat wall / floor alone fails here.
    central = (abs(us/width-left-bw/2) < bw*.32) & (abs(vs/height-top-bh/2) < bh*.32)
    points = xyz[selected]
    centre = np.median(points, axis=0)
    if (not central.any() or np.linalg.norm(np.ptp(points[:, :2], axis=0)) > .36
            or np.ptp(points[:, 2]) > .12 or np.ptp(zs) > .34):
        return None
    context = z[border]
    if (len(context) < 8 or np.count_nonzero(abs(context-np.median(zs)) > .035) < .35*len(context)
            or np.ptp(points[:, 2]) < .005 and not np.any(above[border] < centre[2]-floor-.01)):
        return None
    # Pick an observed point near the robust centre, never project a mean
    # through a gap between limbs.
    index = int(np.argmin(np.sum((points-centre)**2,axis=1)))
    return points[index], zs[index], us, vs, zs, sx, sy


def _map_visible(worker, tf, x, y):
    grid = _session_grid(worker['navigation_runtime']['map_yaml'],worker['navigation_session']['map_asset_hash'])
    if ray_blocked(grid, (tf.translation.x, tf.translation.y), (x,y)):
        return False
    ox,oy,yaw = grid['origin']
    c,s = math.cos(yaw), math.sin(yaw)
    ix = math.floor((c*(x-ox)+s*(y-oy))/grid['resolution'])
    iy = math.floor((-s*(x-ox)+c*(y-oy))/grid['resolution'])
    return (0 <= ix < grid['width'] and 0 <= iy < grid['height']
            and grid['data'][iy*grid['width']+ix] == 0)


def estimate_sample(result, box, pair, config, tf, worker, *, base_only=False):
    """Return a candidate for this exposure. Base measurements cannot be mapped."""
    import cv2
    import numpy as np
    if not pair or not config or tf is None or not worker:
        return None
    try:
        rgb,depth,rgb_info,depth_info = pair
        bounds = _candidate_box(result, box, rgb)
        stamp = stamp_ns(rgb)
        if (not bounds or stamp <= 0 or not rgb.header.frame_id
                or config.get('registered_depth_verified') is False or config.get('enabled') is False
                or any(abs(stamp_ns(m)-stamp) > MAX_SKEW_NS for m in (depth,rgb_info,depth_info))):
            return None
        frame = registered_depth(pair,config)
        if frame is None:
            return None
        floor = config.get('floor_z_m',0.)
        cluster = _foreground(frame,bounds,tf,floor)
        if cluster is None:
            return None
        point, z, us, vs, zs, sx, sy = cluster
        method = 'KEN_BOX_CLUSTER'
        for joint in joints(box).values():
            u,v = joint['x']*rgb.width, joint['y']*rgb.height
            d = depth_at(frame[0],u,v)
            if d is None:
                continue
            nearby = (abs(us-u) <= max(2,sx)) & (abs(vs-v) <= max(2,sy))
            if np.any(nearby & (abs(zs-d) <= .035)):
                method = 'KEN_JOINT_CLUSTER'
                break
        x,y = round(float(point[0]),4), round(float(point[1]),4)
        if base_only:
            return dict(baseXY=(x,y),estimateMethod=method)
        if not _map_visible(worker,tf,x,y):
            return None
        return dict(xM=x, yM=y, rangeM=round(float(z),4), depthSkewMs=round(frame[3]/1e6,3),
                    floorHeightM=round(float(point[2]-floor),4), estimateMethod=method)
    except (StepError, ValueError, TypeError, KeyError, AttributeError, IndexError, ArithmeticError,
            OSError, ImportError, cv2.error):
        return None
