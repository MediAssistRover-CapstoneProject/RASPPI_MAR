"""Conservative reachable-frontier planning on real OccupancyGrid data. No motor access."""
import asyncio
from collections import deque
import hashlib
import heapq
import math


def excluded_goal(x,y,goals):
    # A reached viewpoint is not a failed route. Keep the larger retry buffer
    # only for failed goals; otherwise a small initial map can lose every goal.
    for g in goals:
        if math.hypot(x-g[0], y-g[1]) < (g[2] if len(g)>2 else .35):
            return True
    return False


def source_signature(snapshot):
    geometry=tuple(snapshot[k] for k in ('width','height','resolution','origin','frame_id'))
    return hashlib.sha256(repr(geometry).encode()+snapshot['data']).hexdigest()


def neighbors(i,w,h,diagonal=False):
    x,y=i%w,i//w
    if x+1<w:yield i+1
    if x:yield i-1
    if y+1<h:yield i+w
    if y:yield i-w
    if diagonal:
        for dx,dy in ((1,1),(1,-1),(-1,1),(-1,-1)):
            if 0<=x+dx<w and 0<=y+dy<h:yield (y+dy)*w+x+dx


def squared_distances(cells,w,h,boundary=True):
    """Exact Euclidean distances to blocked cell centres, in squared cells, O(w*h)."""
    far=(w+h+1)**2
    def line(values):
        # A column without obstacles can never win the horizontal pass.
        n=len(values);sites=[0]*n;cuts=[-math.inf]+[math.inf]*n;k=-1
        for q,value in enumerate(values):
            if value == far:continue
            if k<0:
                sites[0]=q;k=0;continue
            previous=sites[k]
            cross=((value+q*q)-(values[previous]+previous*previous))/(2*(q-previous))
            while cross<=cuts[k]:
                k-=1;previous=sites[k]
                cross=((value+q*q)-(values[previous]+previous*previous))/(2*(q-previous))
            k+=1;sites[k]=q;cuts[k]=cross;cuts[k+1]=math.inf
        if k<0:return values
        result=[0]*n;k=0
        for q in range(n):
            while cuts[k+1]<q:k+=1
            previous=sites[k];delta=q-previous;result[q]=delta*delta+values[previous]
        return result
    # Binary input: two vertical sweeps give exact nearest rows. No floating
    # point cuts are required for the first axis. Never mutate the raw map.
    blocked=bytearray(cells)
    if boundary:
        blocked[:w]=blocked[-w:]=b'\1'*w
        blocked[::w]=blocked[w-1::w]=b'\1'*h
    distance=[far]*(w*h)
    if not any(blocked):return distance
    for x in range(w):
        last=None
        for y,i in enumerate(range(x,w*h,w)):
            if blocked[i]:last=y
            if last is not None:
                delta=y-last;distance[i]=delta*delta
        last=None
        for y in range(h-1,-1,-1):
            i=y*w+x
            if blocked[i]:last=y
            elif last is not None:
                delta=last-y
                if delta*delta<distance[i]:distance[i]=delta*delta
    for y in range(h):distance[y*w:(y+1)*w]=line(distance[y*w:(y+1)*w])
    return distance


def visible(grid,start,end):
    """Supercover ray through safe planner cells, including both sides of a corner."""
    ox,oy,a=grid['origin'];c,s=math.cos(a),math.sin(a);cell=grid['cell'];w,h=grid['width'],grid['height']
    def point(p):
        dx,dy=p[0]-ox,p[1]-oy
        return ((c*dx+s*dy)/cell,(-s*dx+c*dy)/cell)
    x,y=point(start);ex,ey=point(end);ix,iy=math.floor(x),math.floor(y);gx,gy=math.floor(ex),math.floor(ey)
    dx,dy=ex-x,ey-y;sx=1 if dx>0 else -1;sy=1 if dy>0 else -1
    tx=((ix+(1 if sx>0 else 0))-x)/dx if dx else math.inf
    ty=((iy+(1 if sy>0 else 0))-y)/dy if dy else math.inf
    stepx=abs(1/dx) if dx else math.inf;stepy=abs(1/dy) if dy else math.inf
    def free(u,v):return 0<=u<w and 0<=v<h and grid['safe'][v*w+u]
    for _ in range(w+h+2):
        if not free(ix,iy):return False
        if ix==gx and iy==gy:return True
        if abs(tx-ty)<1e-10:
            if not free(ix+sx,iy) or not free(ix,iy+sy):return False
            ix+=sx;iy+=sy;tx+=stepx;ty+=stepy
        elif tx<ty:ix+=sx;tx+=stepx
        else:iy+=sy;ty+=stepy
    return False


def _visible_gain(sight, cells, origin, edge):
    """Count distinct sampled unknown contacts visible from a candidate pose."""
    w,h=sight['width'],sight['height']
    point=(origin%w+.5,origin//w+.5)
    contacts=set()
    for i in edge[::max(1,math.ceil(len(edge)/12))]:
        if visible(sight,point,(i%w+.5,i//w+.5)):
            contacts.update(j for j in neighbors(i,w,h) if cells[j]==1)
    return len(contacts)


def _refinement_viewpoint(edges, cells, width, height, candidates, cost, baseline, visit_cells):
    """Prefer a useful second look on a visit the robot already needs to make."""
    # Sample rays through observed free space. A sightline is not a motion path.
    sight = dict(width=width, height=height, origin=(0., 0., 0.), cell=1.,
                 safe=bytes(value == 0 for value in cells))

    def center(i):
        return i % width + .5, i // width + .5

    # Limit both the change in travel cost and the amount of ray tracing per plan.
    eligible = [i for i in candidates if cost[i] <= cost[baseline] + visit_cells]
    best = None
    for edge in heapq.nlargest(8, edges, key=len):
        samples = edge[::math.ceil(len(edge) / 16)]
        contacts = {i: [j for j in neighbors(i, width, height) if cells[j] == 1] for i in samples}
        # A single missing pixel can give several frontier cells around it.
        if len({j for adjacent in contacts.values() for j in adjacent}) < 3:
            continue
        anchor = center(min(edge, key=lambda i: cost[i]))
        views = []
        for i in eligible:
            separation = math.dist(center(i), anchor)
            if separation <= 2 * visit_cells:
                views.append((abs(separation - visit_cells), cost[i], i))
        for offset, travel, i in heapq.nsmallest(8, views):
            gain = set()
            for front, adjacent in contacts.items():
                if visible(sight, center(i), center(front)):
                    gain.update(adjacent)
            if len(gain) >= 3:
                rank = (-len(gain), travel, offset, i)
                if best is None or rank < best:
                    best = rank
    return best[-1] if best else None


def plan(snapshot,pose,cfg):
    """Unknown is not free. Inflate the full swept-body bound, including map edges."""
    width,height,res=snapshot['width'],snapshot['height'],snapshot['resolution']
    origin=snapshot['origin'];raw=snapshot['data']
    if (type(width) is not int or type(height) is not int or not 0<width*height<=4_000_000
            or len(raw)!=width*height or not math.isfinite(res) or res<=0
            or len(origin)!=3 or not all(math.isfinite(v) for v in origin)
            or not all(math.isfinite(pose.get(k,math.nan)) for k in ('x_m','y_m','yaw_rad'))):
        raise ValueError('INVALID_EXPLORATION_GRID')
    # Coarsen only the planner; the SLAM map and saved artifacts stay unchanged.
    stride=max(1,math.ceil(width/300),math.ceil(height/300))
    w,h=math.ceil(width/stride),math.ceil(height/stride);cell=res*stride;n=w*h
    cells=bytearray(n)  # 0 known free <=25, 1 unknown/uncertain, 2 occupied >=65
    for y in range(height):
        for x in range(width):
            value=raw[y*width+x];i=(y//stride)*w+x//stride
            if 65<=value<=100:cells[i]=2
            elif not 0<=value<=25 and cells[i]!=2:cells[i]=1
    c,s=math.cos(origin[2]),math.sin(origin[2])
    dx,dy=pose['x_m']-origin[0],pose['y_m']-origin[1]
    px,py=(c*dx+s*dy)/cell,(-s*dx+c*dy)/cell
    signature=hashlib.sha256(repr((width,height,res,origin)).encode()+cells).hexdigest()
    result=dict(state='BLOCKED',reason='MAP_POSE_OUTSIDE_FREE',frontier_count=0,
                frontier_cells=0,ignored_frontier_cells=0,reachable_free_area_m2=0.,
                signature=signature,source_signature=source_signature(snapshot),path=[],goal=None)
    if not (0<=px<w and 0<=py<h):return result
    seed=int(py)*w+int(px)
    if cells[seed]!=0:return result
    # Raw connectivity defines the room. Unknown outside closed walls is excluded.
    # For Nav2 the reachability flood is also the candidate ranking graph.
    # Keep its parents, never use those raw edges as an actuator path.
    parents={seed:None};cost={seed:0};q=deque([seed]);frontiers=set()
    while q:
        i=q.popleft();x,y=i%w,i//w
        if x in (0,w-1) or y in (0,h-1):frontiers.add(i)
        for j in neighbors(i,w,h):
            if cells[j]==1:frontiers.add(i)
            elif cells[j]==0 and j not in parents:
                parents[j]=i;cost[j]=cost[i]+1;q.append(j)
    result['reachable_free_area_m2']=round(len(parents)*cell*cell,3)
    clusters=[];small_edges=[];remaining=set(frontiers)
    for i in sorted(frontiers):
        if i not in remaining:continue
        remaining.remove(i);group=[i];q=deque([i])
        while q:
            for j in neighbors(q.popleft(),w,h,True):
                if j in remaining:remaining.remove(j);group.append(j);q.append(j)
        if len(group)*cell>=cfg['frontier_min_length_m']:clusters.append(group)
        else:
            result['ignored_frontier_cells'] += len(group)
            if len(group) >= 3 and len(group) * cell >= .5 * cfg['frontier_min_length_m']:
                small_edges.append(group)
    result.update(frontier_count=len(clusters),frontier_cells=sum(map(len,clusters)))
    footprint=cfg['footprint']
    body_radius=max(math.hypot(footprint[a],footprint[b]) for a in ('front','rear') for b in ('left','right'))
    radius=body_radius+cfg['stop_margin_m']
    # The robot and obstacle each occupy an entire cell, not only their centres.
    # Two half diagonals preserve clearance for every point of a traversed cell.
    clearance_cells=radius/cell+math.sqrt(2)
    padding=math.ceil(clearance_cells)
    distance=squared_distances(bytearray(1 if value==2 else 0 for value in cells),w,h,boundary=False)
    unknown=squared_distances(bytearray(1 if value==1 else 0 for value in cells),w,h)
    threshold=clearance_cells**2
    # Unknown remains forbidden to the entire rotating body. It is not a measured
    # obstacle and does not gain the additional obstacle stand-off buffer.
    unknown_threshold=(body_radius/cell+math.sqrt(2))**2
    safe=bytes(1 if cells[i]==0 and distance[i]>threshold and unknown[i]>unknown_threshold else 0 for i in range(n))
    obstacle_clearance=max(0.,math.sqrt(distance[seed])*cell-math.sqrt(2)*cell)
    unknown_clearance=max(0.,math.sqrt(unknown[seed])*cell-math.sqrt(2)*cell)
    result.update(planner_cell_m=cell,clearance_radius_m=radius,body_radius_m=body_radius,
                  seed_clearance_m=min(obstacle_clearance,unknown_clearance),
                  seed_obstacle_clearance_m=obstacle_clearance,seed_unknown_clearance_m=unknown_clearance)
    nav2=cfg.get('frontier_controller')=='nav2'
    from .footprint import cached_body_clear as body_clear
    actual=body_clear(snapshot,pose,footprint)
    result.update(planning_backend='nav2' if nav2 else 'reactive',seed_body_clear=actual['clear'],seed_block_kind=actual['kind'])
    if not actual['clear'] or not nav2 and not safe[seed]:
        result['reason']='ROBOT_FOOTPRINT_NOT_CLEAR_IN_MAP';return result
    deferred = cfg.get('_deferred_clusters', ())
    defer_radius = max(.35, 2 * body_radius)
    deferred_anchors = [(*anchor, defer_radius) for anchor, _ in deferred]
    excluded = [*cfg.get('_excluded_goals', ()), *deferred_anchors]
    excluded.extend((*point, defer_radius) for anchor, point in deferred if point != anchor)
    if not clusters and not cfg.get('visit_known_space',False):
        if deferred:
            result['reason'] = 'FRONTIER_CLUSTER_DEFERRED'
            return result
        result.update(state='NO_FRONTIERS',reason='NO_SIGNIFICANT_REACHABLE_FRONTIER')
        return result
    def world(i):
        x=(min(width,(i%w+1)*stride)+i%w*stride)*res*.5
        y=(min(height,(i//w+1)*stride)+i//w*stride)*res*.5
        return (origin[0]+c*x-s*y,origin[1]+s*x+c*y)

    # Temporarily cut only the blocked opening in the routing graph. A
    # different viewpoint behind the same door must not restart that loop.
    closed = set()
    for passage in cfg.get('_blocked_passages', ()):
        nx, ny = passage.normal
        count = math.ceil(passage.width / cell) + 2
        for offset in range(-count, count+1):
            x = passage.center[0] - ny*offset*cell/2 - origin[0]
            y = passage.center[1] + nx*offset*cell/2 - origin[1]
            u, v = math.floor((c*x+s*y)/cell), math.floor((-s*x+c*y)/cell)
            if 0 <= u < w and 0 <= v < h:
                closed.add(v*w+u)
    if seed in closed:
        # The robot stopped in the doorway. Flooding from this cell would
        # connect both sides of the temporary cut.
        result['reason'] = 'FRONTIER_CLUSTER_DEFERRED'
        return result
    if not nav2 or closed:
        # The reactive controller needs inflated cells. A deferred doorway
        # requires a fresh flood with that opening removed from the graph.
        parents={seed:None};cost={seed:0};q=deque([seed])
        while q:
            i=q.popleft()
            for j in neighbors(i,w,h):
                if (cells[j]==0 if nav2 else safe[j]) and j not in parents and j not in closed:
                    parents[j]=i;cost[j]=cost[i]+1;q.append(j)
    def approach_heading(i):
        previous=parents[i]
        if previous is None:return pose['yaw_rad']
        gx,gy=world(i);px,py=world(previous)
        return math.atan2(gy-py,gx-px)

    extent={k:v+cfg['stop_margin_m'] for k,v in footprint.items()}
    # Most candidate headings are grid-aligned. If the padded box enters a
    # blocked cell even at a face centre, an expensive polygon test will also
    # reject it. Round inward and only test on the native map. This shortcut
    # can never approve a goal, even in an empty corridor.
    offsets=tuple(max(0,math.floor((extent[k]-1e-7)/cell+.5))
                  for k in ('front','left','rear','right'))
    def axis_blocked(i,yaw):
        if stride!=1:return False
        quarter=(yaw-origin[2])/(math.pi/2)
        axis=round(quarter)
        if abs(quarter-axis)>1e-10:return False
        col,row=i%w,i//w
        for k,(u,v) in enumerate(((1,0),(0,1),(-1,0),(0,-1))):
            step=offsets[(k-axis)%4]
            x,y=col+step*u,row+step*v
            if not (0<=x<w and 0<=y<h) or cells[y*w+x]:return True
        return False

    def frontier_heading(i,frontier):
        gx,gy=world(i);fx,fy=world(frontier)
        desired=math.atan2(fy-gy,fx-gx)
        if safe[i]:return desired
        if not nav2:return None
        # Reject guaranteed overlap before the more expensive polygon/raster
        # checks. If a blocked coarse cell fits inside the body's inscribed
        # circle, no orientation can make this candidate valid. Native blocked
        # cells contain their centres. For coarsened cells, a half-diagonal
        # accounts for the unknown location of a blocked source pixel.
        inscribed=max(0.,min(footprint.values())+cfg['stop_margin_m']-(cell/math.sqrt(2) if stride>1 else 0.))
        if min(distance[i],unknown[i])<=(inscribed/cell)**2:return None
        # An observation goal does not require a full turn. A rectangle can
        # enter a narrow door in one orientation even when its circumscribed
        # disc does not fit. Validate the complete padded body on the original
        # observed grid; Nav2 still owns collision checking along the route.
        approach=approach_heading(i);tried=[]
        for yaw in (desired,approach,pose['yaw_rad'],approach+math.pi):
            if any(abs(math.atan2(math.sin(yaw-old),math.cos(yaw-old)))<.01 for old in tried):continue
            tried.append(yaw)
            if axis_blocked(i,yaw):continue
            if body_clear(snapshot,dict(x_m=gx,y_m=gy,yaw_rad=yaw),extent)['clear']:
                return yaw
        return None
    best=None;frontier_anchor=None
    # Prefer large frontiers, but never declare completion when some are blocked.
    def cluster_anchor(group):
        # A representative of the entire edge stays stable when the nearest
        # approach cell slides along it between scans.
        mean_x=sum(i%w for i in group)/len(group)
        mean_y=sum(i//w for i in group)/len(group)
        return world(min(group,key=lambda i:((i%w-mean_x)**2+(i//w-mean_y)**2,i)))

    # Only spend rays when there is a choice. Score from observed free floor,
    # not through walls. Contact count is a proxy for information, never a
    # clearance test or evidence that any unseen cell has become free.
    sight = (dict(width=w,height=h,origin=(0.,0.,0.),cell=1.,
                  safe=bytes(value==0 for value in cells))
             if nav2 and len(clusters)>1 else None)
    attempted_groups = 0
    for group in sorted(clusters,key=lambda g:(-len(g),min(g))):
        if closed and not any(i in parents for i in group):
            continue
        anchor = cluster_anchor(group)
        if excluded_goal(*anchor, deferred_anchors):
            continue
        if attempted_groups >= 32:
            break
        attempted_groups += 1
        q=deque(sorted(i for i in group if not closed or i in parents));source={i:i for i in q};depth=0
        goal=None;heading=None
        # Frontier search uses four-neighbour (Manhattan) steps while inflation
        # uses Euclidean distance, so a diagonal stand-off needs up to sqrt(2) more steps.
        max_depth=math.ceil(padding*math.sqrt(2))+3+(math.ceil(.25/cell) if nav2 else 0)
        while q and depth<=max_depth:
            layer=list(q)
            q.clear()
            # The first eligible cell in cost order is the same winner as the
            # minimum of all valid cells at this depth. Stop testing footprints
            # once that winner is known.
            for i in sorted((i for i in layer if i in parents),key=lambda i:(cost[i],i)):
                ux=(i%w+.5)*cell;uy=(i//w+.5)*cell
                wx=origin[0]+c*ux-s*uy;wy=origin[1]+s*ux+c*uy
                if excluded_goal(wx,wy,excluded):continue
                yaw=frontier_heading(i,source[i])
                if yaw is not None:
                    goal=i;heading=yaw;break
            if goal is not None:break
            for i in layer:
                for j in neighbors(i,w,h):
                    if cells[j]==0 and j not in closed and j not in source:source[j]=source[i];q.append(j)
            depth+=1
        if goal is not None:
            repeats=sum(math.hypot(anchor[0]-x,anchor[1]-y)<.45 for x,y in cfg.get('_recent_frontiers',()))
            if sight:
                gain=_visible_gain(sight,cells,goal,group)
                turn=abs(math.remainder(heading-pose['yaw_rad'],math.tau))
                # Equivalent travel distance for rotating at configured
                # speed. Bound the bonus to avoid long detours or starvation.
                rotation=turn*cfg['speed_mps']/max(.1,cfg['angular_rps'])
                score=(cost[goal]*cell+min(.45,rotation))/(1.+min(gain,12)/12.)
            else:
                score=cost[goal]*cell-.05*min(len(group),20)
            # Close to a running Nav2 destination, prefer previewing another
            # visible cluster. Keep the old one eligible if it is the only
            # way through. Selecting a preview does not cancel the action.
            previous=cfg.get('_arrival_anchor')
            if previous and math.dist(anchor,previous)<.35:
                score+=1.2
            score+=min(3.,1.2*repeats)
            if best is None or score<best[0]:best=(score,goal,source[goal],heading);frontier_anchor=anchor
    # A reachable observation goal takes priority over driving previously
    # mapped floor. Visiting such floor remains a bounded fallback.
    visiting=False
    refinement = None
    if best is None and cfg.get('visit_known_space',False) and nav2:
        visited=bytearray(n)
        for vx,vy in [*cfg.get('_visited_poses',[]),(pose['x_m'],pose['y_m'])]:
            dx,dy=vx-origin[0],vy-origin[1]
            u,v=math.floor((c*dx+s*dy)/cell),math.floor((-s*dx+c*dy)/cell)
            if 0<=u<w and 0<=v<h:visited[v*w+u]=1
        # A nearby path on the other side of a wall did not visit this room.
        # Measure distance through connected known-free cells, not across walls.
        distance_to_path=[n+1]*n;q=deque(i for i in range(n) if visited[i] and cells[i]==0)
        for i in q:distance_to_path[i]=0
        visit_radius=cfg.get('visit_radius_m',.6)
        threshold=visit_radius/cell
        # A radius-only flood left deeper cells at the same sentinel value.
        # Measure real distance through the doorway for the interior score.
        depth_limit=max(2.,2*visit_radius)/cell
        while q:
            i=q.popleft()
            if distance_to_path[i]>=depth_limit:continue
            for j in neighbors(i,w,h):
                if cells[j]==0 and distance_to_path[j]>distance_to_path[i]+1:
                    distance_to_path[j]=distance_to_path[i]+1;q.append(j)
        uncovered=[i for i in parents if safe[i] and distance_to_path[i]>threshold]
        candidates=[]
        for i in uncovered:
            ux=(i%w+.5)*cell;uy=(i//w+.5)*cell
            wx,wy=origin[0]+c*ux-s*uy,origin[1]+s*ux+c*uy
            if not excluded_goal(wx,wy,excluded):candidates.append(i)
        if candidates:
            # A region with appreciable unvisited floor gets a goal inside it,
            # rather than another observation point outside the door. Keep a
            # frontier goal when the interior would require a long detour.
            # A fixed 1.2 m depth / .35 m2 threshold skipped compact rooms:
            # the whole room could be visible from the hall but never entered.
            # Require one body radius beyond the visited neighbourhood and a
            # connected patch large enough for two physical body areas instead.
            # This changes goal ranking only; the full-circle goal clearance,
            # raw-free connectivity and Nav2's oriented sweep remain mandatory.
            interior={i for i in candidates if distance_to_path[i]*cell>=visit_radius+body_radius}
            minimum_area=max(.08,2*(footprint['front']+footprint['rear'])*(footprint['left']+footprint['right']))
            remaining=set(candidates);nearby=[]
            for seed_i in candidates:
                if seed_i not in remaining:continue
                remaining.remove(seed_i);region=[seed_i];queue=deque([seed_i])
                while queue:
                    for j in neighbors(queue.popleft(),w,h):
                        if j in remaining:remaining.remove(j);region.append(j);queue.append(j)
                if len(region)*cell*cell>=minimum_area:
                    nearby.extend(i for i in region if i in interior and cost[i]*cell<=6.)
            if nearby:
                goal=min(nearby,key=lambda i:(cost[i]*cell-1.5*min(2.,distance_to_path[i]*cell),i))
            else:
                goal=min(candidates,key=lambda i:(cost[i],-distance[i],i))
            if not clusters and small_edges:
                edges = [group for group in small_edges if all(i in parents for i in group)
                         and not excluded_goal(*cluster_anchor(group), deferred_anchors)]
                refinement = _refinement_viewpoint(edges, cells, w, h, nearby or candidates, cost, goal, threshold)
                if refinement is not None:
                    goal = refinement
            best=(cost[goal]*cell,goal,goal,approach_heading(goal));visiting=True
        elif not clusters and not uncovered and not deferred:
            result.update(state='NO_FRONTIERS',reason='OBSERVED_AND_VISITED_REACHABLE_SPACE')
            return result
    relocating=False
    if best is None and attempted_groups and nav2 and cfg.get('_excluded_goals'):
        # A failed frontier does not require waiting at the same scan origin.
        # Choose another known-free viewpoint; Nav2 still validates the actual
        # oriented footprint and the entire route before authorizing motion.
        recent=cfg['_excluded_goals'][-1]
        failed_heading=math.atan2(recent[1]-pose['y_m'],recent[0]-pose['x_m'])
        viewpoints=[]
        for i in parents:
            distance_m=cost[i]*cell
            if not safe[i] or not .4<=distance_m<=1.2:continue
            ux=(i%w+.5)*cell;uy=(i//w+.5)*cell
            wx,wy=origin[0]+c*ux-s*uy,origin[1]+s*ux+c*uy
            if excluded_goal(wx,wy,excluded):continue
            bearing=math.atan2(wy-pose['y_m'],wx-pose['x_m'])
            difference=abs(math.atan2(math.sin(bearing-failed_heading),math.cos(bearing-failed_heading)))
            viewpoints.append((abs(distance_m-.7)-.2*difference,i))
        if viewpoints:
            _,goal=min(viewpoints);best=(cost[goal]*cell,goal,goal,approach_heading(goal));visiting=relocating=True
    if best is None:
        if deferred:
            result['reason'] = 'FRONTIER_CLUSTER_DEFERRED'
            return result
        result['reason']='FRONTIERS_UNREACHABLE' if cfg.get('_excluded_goals') else 'FRONTIERS_BLOCKED_BY_FOOTPRINT';return result
    _,goal,frontier,goal_yaw=best
    path=[];i=goal
    while i is not None:path.append(world(i));i=parents[i]
    path.reverse();gx,gy=world(goal);fx,fy=world(frontier)
    approach=math.atan2(gy-path[-2][1],gx-path[-2][0]) if len(path)>1 else pose['yaw_rad']
    reason = 'APPROACH_FRONTIER'
    if relocating:
        reason = 'REOBSERVE_FROM_NEW_VIEWPOINT'
    elif refinement is not None:
        reason = 'REOBSERVE_SMALL_EDGE'
    elif visiting:
        reason = 'VISIT_UNTRAVERSED_FREE_SPACE'
    result.update(state='FRONTIERS_PRESENT',reason=reason,path=path,
                  goal=dict(x_m=gx,y_m=gy,yaw_rad=approach if visiting else goal_yaw),
                  planning_grid=dict(width=w,height=h,cell=cell,origin=origin,
                      safe=safe))
    if not visiting and frontier_anchor is not None:result['goal']['frontier_anchor']=frontier_anchor
    if nav2 and cfg.get('vehicle') == 'rigid':
        from .mapping_doorway import find_passage
        result['passage'] = find_passage(snapshot, pose, path, cfg)
    return result


class Tracker:
    def __init__(self,cfg):
        self.cfg=cfg;self.result=None;self.since=None;self.samples=0;self.revision=None
        self.complete=False;self.progress_signature=None;self.progress_at=None

    def observe(self,result,now,revision,elapsed,travel):
        previous=self.result;self.result=result
        if result['state']=='NO_FRONTIERS':
            if previous is None or previous['state']!='NO_FRONTIERS' or previous['signature']!=result['signature']:
                self.since=now;self.samples=0;self.revision=None
            if revision!=self.revision:self.samples+=1;self.revision=revision
            self.complete=(elapsed>=self.cfg['coverage_min_duration_sec'] and travel>=self.cfg['coverage_min_travel_m']
                           and result['reachable_free_area_m2']>=self.cfg['coverage_min_area_m2']
                           and self.samples>=3 and now-self.since>=self.cfg['coverage_stable_sec'])
        else:
            self.since=None;self.samples=0;self.complete=False
        if self.progress_signature!=result['signature']:
            self.progress_signature=result['signature'];self.progress_at=now

    def status(self):
        r=self.result or {}
        goal=r.get('goal')
        return dict(enabled=True,state='COMPLETE' if self.complete else r.get('state','PLANNING'),
                    reason=r.get('reason','WAITING_FOR_PLAN'),frontier_count=r.get('frontier_count',0),
                    frontier_cells=r.get('frontier_cells',0),ignored_frontier_cells=r.get('ignored_frontier_cells',0),
                    reachable_free_area_m2=r.get('reachable_free_area_m2',0.),
                    goal={k:goal[k] for k in ('x_m','y_m','yaw_rad')} if goal else None,
                    **{k:r[k] for k in ('planning_backend','planner_cell_m','clearance_radius_m','body_radius_m',
                        'seed_obstacle_clearance_m','seed_unknown_clearance_m','seed_body_clear','seed_block_kind') if k in r})


PLAN_SOFT_LIMIT_SEC = 3.
PLAN_HARD_LIMIT_SEC = 6.


class FrontierWorker:
    """Planning runs outside the MQTT/lease loop; stale plans never drive."""
    def __init__(self,cfg):
        self.cfg=cfg;self.run=None;self.task=None;self.tracker=Tracker(cfg)
        self.submitted_at=self.observed_at=0.;self.pending_revision=None
        self.observed_revision=None
        self.pending_pose=self.observed_seed=self.handoff=None
        self.late_retry=False
        self.hold_at=None;self.hold_signature=None
        self.excluded=[];self.deferred=[];self.replan=False
        self.blocked_passages = []
        self.visited=[];self.recent_frontiers=[]

    def reset(self,run,*,keep_visited=False):
        if self.task:self.task.cancel()
        self.run=run;self.task=None;self.tracker=Tracker(self.cfg)
        self.submitted_at=self.observed_at=0.
        self.observed_revision=None
        self.pending_pose=self.observed_seed=self.handoff=None
        self.late_retry=False
        self.hold_at=None;self.hold_signature=None
        self.excluded=[];self.replan=False
        if not keep_visited:
            self.visited = []
            self.deferred = []
            self.blocked_passages = []
        self.recent_frontiers=[]

    def exclude_goal(self,goal,now,ttl=30.,radius=.35,*,arrived=False):
        self.excluded.append((goal['x_m'],goal['y_m'],now+ttl,radius));self.excluded=self.excluded[-64:]
        anchor=goal.get('frontier_anchor')
        if anchor is not None:
            self.recent_frontiers.append((*anchor,now+max(ttl,30.)))
            self.recent_frontiers=self.recent_frontiers[-16:]
        candidate=self.tracker.result
        self.invalidate_plan()
        if (arrived and self.observed_seed and candidate
                and candidate.get('planning_backend')=='nav2' and candidate.get('seed_body_clear')
                and candidate.get('goal') and not candidate.get('passage')
                and candidate['reason'] in ('APPROACH_FRONTIER','VISIT_UNTRAVERSED_FREE_SPACE','REOBSERVE_SMALL_EDGE')):
            # Only retain a different destination, never a velocity. On the
            # next tick verify the new map and pose after the stop handshake.
            next_goal=candidate['goal']
            point=next_goal['x_m'],next_goal['y_m']
            if (math.dist(point,(goal['x_m'],goal['y_m']))>=max(radius,.25)
                    and not (anchor and next_goal.get('frontier_anchor')
                             and math.dist(anchor,next_goal['frontier_anchor'])<.35)):
                self.handoff=candidate,self.observed_seed

    def defer_cluster(self, goal, now, ttl=30., *, passage=None):
        """Pause the failed frontier and nearby viewpoints for this run only."""
        point = (goal['x_m'], goal['y_m'])
        anchor = tuple(goal.get('frontier_anchor') or point)
        self.deferred.append((anchor, point, now + ttl))
        self.deferred = self.deferred[-64:]
        if passage is not None:
            self.blocked_passages.append((passage, now + ttl))
            self.blocked_passages = self.blocked_passages[-16:]
        self.invalidate_plan()

    def invalidate_plan(self):
        # Do not corrupt the timestamp of a plan still running in the executor.
        # Discard that result and submit a new plan with the exclusion applied.
        self.replan=True
        self.handoff=None
        self.tracker.result=None
        self.tracker.complete=False

    def no_progress(self,now,holding):
        signature=self.tracker.progress_signature
        if not holding or self.hold_at is None:
            self.hold_at=now if holding else None;self.hold_signature=signature
            return False
        # Grid flicker is not physical progress and cannot restart this clock.
        self.hold_signature=signature
        return now-self.hold_at>=min(self.cfg['frontier_no_progress_sec'],self.cfg['blocked_timeout_sec'])

    def record_visit(self, pose):
        point=(pose['x_m'],pose['y_m'])
        if not self.visited or math.hypot(point[0]-self.visited[-1][0],point[1]-self.visited[-1][1])>=.15:
            self.visited.append(point);self.visited=self.visited[-4096:]

    def poll(self,snapshot,pose,revision,now,run,elapsed,travel,*,active_goal=None):
        if self.run!=run:self.reset(run)
        self.record_visit(pose)
        handoff,self.handoff=self.handoff,None
        if self.task and self.task.done():
            finished=self.task
            self.task=None
            try:result=finished.result()
            except Exception:
                if not self.replan:return None,'EXPLORATION_PLAN_FAILED'
            else:
                # Polling pauses during room exit. A superseded plan's age
                # includes that pause and cannot time out the next plan.
                if not self.replan:
                    age=now-self.submitted_at
                    if age>PLAN_SOFT_LIMIT_SEC:
                        if self.late_retry or age>=PLAN_HARD_LIMIT_SEC:return None,'EXPLORATION_PLAN_TIMEOUT'
                        self.late_retry=True
                        self.invalidate_plan()
                    else:
                        self.late_retry=False
                        self.observed_at=now
                        self.observed_revision=self.pending_revision
                        self.observed_seed=(self.submitted_at,self.pending_pose) if self.pending_pose else None
                        self.tracker.observe(result,now,self.pending_revision,elapsed,travel)
        if self.task and now-self.submitted_at>PLAN_SOFT_LIMIT_SEC:
            # asyncio cancellation cannot stop the thread already tracing the
            # map. Give it a bounded grace interval without spawning a second
            # planner or starting a new goal from its overdue result.
            if self.late_retry or now-self.submitted_at>=PLAN_HARD_LIMIT_SEC:return None,'EXPLORATION_PLAN_TIMEOUT'
            return None,None
        point=pose['x_m'],pose['y_m']
        near=bool(active_goal and math.dist(point,(active_goal['x_m'],active_goal['y_m']))<.20)
        interval=.45 if near else 1.
        if self.task is None and (self.replan or self.tracker.result is None or now-self.submitted_at>=interval):
            self.replan=False
            self.pending_revision=revision;self.submitted_at=now
            self.pending_pose=dict(pose)
            self.excluded=[g for g in self.excluded if now<g[2]]
            self.deferred = [group for group in self.deferred if now < group[2]]
            self.blocked_passages = [item for item in self.blocked_passages if now < item[1]]
            self.recent_frontiers=[g for g in self.recent_frontiers if now<g[2]]
            options={**self.cfg,'_excluded_goals':[(x,y,radius) for x,y,_,radius in self.excluded],
                     '_blocked_passages':[door for door, _ in self.blocked_passages],
                     '_deferred_clusters':[(anchor, point) for anchor, point, _ in self.deferred],
                     '_recent_frontiers':[(x,y) for x,y,_ in self.recent_frontiers], '_visited_poses':list(self.visited)}
            if near:
                options['_arrival_anchor']=active_goal.get('frontier_anchor')
            self.task=asyncio.create_task(asyncio.to_thread(plan,snapshot,dict(pose),options))
        if handoff and active_goal is None:
            candidate,(at,seed)=handoff
            if (0<=now-at<=1. and math.dist(point,(seed['x_m'],seed['y_m']))<=.10
                    and abs(math.remainder(pose['yaw_rad']-seed['yaw_rad'],math.tau))<=.15
                    and candidate['source_signature']==source_signature(snapshot)):
                from .footprint import body_clear
                if body_clear(snapshot,pose,self.cfg['footprint'])['clear']:
                    # One-shot hint. Never count as another coverage sample.
                    return {**candidate,'handoff':True},None
        if self.tracker.result and now-self.observed_at>PLAN_SOFT_LIMIT_SEC:return None,None
        return self.tracker.result,None


def guidance(result,pose):
    if not result or result['state']!='FRONTIERS_PRESENT':return None
    gx,gy=result['goal']['x_m'],result['goal']['y_m']
    distance=math.hypot(gx-pose['x_m'],gy-pose['y_m'])
    tolerance=min(.06,max(.02,result.get('planner_cell_m',.1)*.75))
    if distance<tolerance:return dict(yaw=result['goal']['yaw_rad'],hold=True)
    # Use a waypoint ahead on this newly planned path, never a straight line
    # through walls to the final frontier.
    path=result['path'];nearest=min(range(len(path)),key=lambda i:math.hypot(path[i][0]-pose['x_m'],path[i][1]-pose['y_m']))
    point=path[-1]
    previous=None;grid=result.get('planning_grid')
    for p in path[nearest:]:
        if grid and not visible(grid,(pose['x_m'],pose['y_m']),p):
            if previous is None:return dict(yaw=pose['yaw_rad'],hold=True)
            break
        point=p
        previous=p
        if math.hypot(p[0]-pose['x_m'],p[1]-pose['y_m'])>=.25:break
    return dict(yaw=math.atan2(point[1]-pose['y_m'],point[0]-pose['x_m']),hold=False)
