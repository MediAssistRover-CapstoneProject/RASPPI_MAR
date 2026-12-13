"""Detect narrow passages on a frontier route in the planner thread."""
import math
from dataclasses import dataclass

from .footprint import cached_body_clear


@dataclass(frozen=True)
class Passage:
    center: tuple
    normal: tuple
    width: float
    clearance: float
    landing: tuple

    def project(self, point):
        dx = point[0] - self.center[0]
        dy = point[1] - self.center[1]
        nx, ny = self.normal
        return dx * nx + dy * ny, dy * nx - dx * ny

    def crossed(self, pose):
        # The radius encloses every corner, including the rear of a loaded robot.
        depth, across = self.project((pose['x_m'], pose['y_m']))
        return depth >= self.clearance and abs(across) <= self.width / 2

    def waypoint(self):
        return dict(x_m=self.landing[0], y_m=self.landing[1],
                    yaw_rad=math.atan2(self.normal[1], self.normal[0]))

    def clear_on(self, snapshot, pose, cfg):
        """Reject an occluded passage even if the original goal is still free."""
        footprint = cfg['footprint']
        if not cached_body_clear(snapshot, pose, footprint)['clear']:
            return False
        if self.crossed(pose):
            return True
        extent = {name: size + cfg['stop_margin_m'] for name, size in footprint.items()}
        waypoint = self.waypoint()
        throat = dict(waypoint, x_m=self.center[0], y_m=self.center[1])
        # The union of forward-facing padded footprints along this straight
        # segment is one rectangle. Also catches an obstacle between endpoints.
        extent['front'] += math.dist(self.center, self.landing)
        return cached_body_clear(snapshot, throat, extent)['clear']


def _wall_segments(grid, u, v, radius):
    """Nearby wall fragments in the original raster. Ignore isolated returns."""
    width, height = grid['width'], grid['height']
    raw = grid['data']
    walls = set()
    for y in range(max(0, v-radius), min(height, v+radius+1)):
        for x in range(max(0, u-radius), min(width, u+radius+1)):
            if 65 <= raw[y*width+x] <= 100 and (x-u)**2 + (y-v)**2 <= radius**2:
                walls.add((x, y))
    segments = []
    while walls:
        group = [walls.pop()]
        for x, y in group:
            for i in range(x-1, x+2):
                for j in range(y-1, y+2):
                    if (i, j) in walls:
                        walls.remove((i, j))
                        group.append((i, j))
        if len(group) >= 3:
            segments.append(group)
    # Bound the pair search even if a wall is a solid mass of occupied cells.
    return [sorted(group, key=lambda p: (p[0]-u)**2 + (p[1]-v)**2)[:48]
            for group in sorted(segments, key=len, reverse=True)[:6]]


def find_passage(snapshot, pose, path, cfg):
    """Find a nearby throat crossed by the route and a known-free landing.

    A raw-connectivity route can hug a wall. Use it only to identify the
    opening. Nav2 computes the actual trajectory to the far side.
    """
    footprint = cfg['footprint']
    margin = cfg['stop_margin_m']
    radius = math.hypot(max(footprint['front'], footprint['rear']),
                        max(footprint['left'], footprint['right']))
    resolution = snapshot['resolution']
    clearance = radius + margin + resolution
    start = pose['x_m'], pose['y_m']
    if len(path) < 2 or math.dist(start, path[-1]) < clearance:
        return None
    ox, oy, angle = snapshot['origin']
    c, s = math.cos(angle), math.sin(angle)

    def world(cell):
        x, y = (cell[0]+.5)*resolution, (cell[1]+.5)*resolution
        return ox + c*x - s*y, oy + s*x + c*y

    # Limit work to the immediate approach. A second doorway can be considered
    # after crossing this one. Never coarsen unknowns into free cells.
    window = min(48, math.ceil(2*clearance/resolution))
    previous = None
    checked = set()
    blocked = None
    for point in path:
        if math.dist(start, point) > 4*clearance:
            break
        if previous is not None and math.dist(previous, point) < radius/2:
            continue
        previous = point
        x, y = point[0]-ox, point[1]-oy
        u = math.floor((c*x+s*y)/resolution)
        v = math.floor((-s*x+c*y)/resolution)
        segments = _wall_segments(snapshot, u, v, window)
        for index, first in enumerate(segments):
            for second in segments[index+1:]:
                gap, a, b = min((math.dist(a, b), a, b) for a in first for b in second)
                if (a, b) in checked or gap*resolution > 3*clearance:
                    continue
                checked.add((a, b))
                left, right = world(a), world(b)
                mid = ((left[0]+right[0])/2, (left[1]+right[1])/2)
                width = gap*resolution
                nx, ny = (left[1]-right[1])/width, (right[0]-left[0])/width
                if (start[0]-mid[0])*nx + (start[1]-mid[1])*ny > 0:
                    nx, ny = -nx, -ny
                # The opening must be ahead of the robot, on the selected
                # route, with room for the whole body beyond the two jambs.
                depth = (mid[0]-start[0])*nx + (mid[1]-start[1])*ny
                if depth < resolution or math.dist(start, mid) > 3*clearance:
                    continue
                landing_distance = clearance + max(.10, 2*resolution)
                landing = mid[0]+nx*landing_distance, mid[1]+ny*landing_distance
                passage = Passage(mid, (nx, ny), width, clearance, landing)
                if blocked and math.dist(blocked.center, mid) > radius:
                    continue  # Do not skip a blocked approach for a later door.
                if not _crosses(path, passage, resolution):
                    continue
                # Reject parallel corridor walls and gaps truncated by the
                # search window. A real doorway opens up beyond its throat.
                if not _widens(snapshot, passage, resolution):
                    continue
                if passage.clear_on(snapshot, pose, cfg):
                    return passage
                if blocked is None:
                    blocked = passage
    # Let the controller log the blocked aperture and defer the original
    # cluster instead of dispatching the distant frontier directly.
    return blocked


def _crosses(path, passage, resolution):
    last, _ = passage.project(path[0])
    for point in path[1:]:
        depth, across = passage.project(point)
        if last <= 0 <= depth and abs(across) < passage.width/2 + resolution:
            return True
        last = depth
    return False


def _widens(snapshot, passage, resolution):
    ox, oy, angle = snapshot['origin']
    c, s = math.cos(angle), math.sin(angle)
    nx, ny = passage.normal
    width, height = snapshot['width'], snapshot['height']
    half = math.ceil(passage.width/(2*resolution)) + 1
    for step in range(-half, half+1):
        x = passage.landing[0] - ox - step*ny*resolution
        y = passage.landing[1] - oy + step*nx*resolution
        u = math.floor((c*x+s*y)/resolution)
        v = math.floor((-s*x+c*y)/resolution)
        if not (0 <= u < width and 0 <= v < height and 0 <= snapshot['data'][v*width+u] <= 25):
            return False
    return True
