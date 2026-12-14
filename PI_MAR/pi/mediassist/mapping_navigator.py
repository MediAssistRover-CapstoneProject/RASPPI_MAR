"""Frontier goals use Humble Nav2; its velocities stay isolated until selected by MAR."""
import math,time
from pathlib import Path
from .contracts import StepError
from .footprint import cached_body_clear as body_clear
from .motion_braking import MAPPING_ESCAPE_SPEED_MPS


ROOM_EXIT_SPEED_MPS = .15
ROOM_EXIT_LOOKAHEAD_M = .25


def frontier_replan_delay(cfg):
    # The active action replans at 1 Hz. Allow one full update after braking
    # vetoes its velocity before replacing the target.
    return max(1.5,cfg.get('frontier_blocked_replan_sec',1.5))


def frontier_is_observed(snapshot, anchor):
    """Require a known patch around the old frontier, including the far side."""
    ox,oy,yaw=snapshot['origin']
    dx,dy=anchor[0]-ox,anchor[1]-oy
    cell=snapshot['resolution']
    u=(math.cos(yaw)*dx+math.sin(yaw)*dy)/cell
    v=(-math.sin(yaw)*dx+math.cos(yaw)*dy)/cell
    margin=.25/cell
    left,right=math.floor(u-margin),math.floor(u+margin)
    bottom,top=math.floor(v-margin),math.floor(v+margin)
    width,height=snapshot['width'],snapshot['height']
    if not (0<=left<=right<width and 0<=bottom<=top<height):
        return False
    data=snapshot['data']
    return all(value<=25 or 65<=value<=100
               for row in range(bottom,top+1)
               for value in data[row*width+left:row*width+right+1])


def translation_sweep_clear(snapshot,pose,view,footprint,margin,translation,zones=None,*,max_length=.15,allow_padding_escape=True):
    """Check a fixed-yaw segment against observed grid and raw scan."""
    points=view.get('obstacle_points')
    dx,dy=translation;length=math.hypot(dx,dy)
    if points is None or not 0.<length<=max_length+1e-9:
        return False
    steps=max(1,math.ceil(length/.01));bound=length/steps/2.
    # Half-step padding covers the space between sampled body polygons.
    extent={name:value+margin+bound for name,value in footprint.items()}
    # A return outside the swept bounding box cannot touch the padded body.
    # Keep the same raw points within the box for every sample and escape check.
    left,right=-extent['rear']+min(dx,0.),extent['front']+max(dx,0.)
    bottom,top=-extent['right']+min(dy,0.),extent['left']+max(dy,0.)
    points=[(x,y) for x,y in points if left<=x<=right and bottom<=y<=top]
    yaw=pose['yaw_rad'];c,s=math.cos(yaw),math.sin(yaw);path=[];padded_clear=True;initial_clear=None
    for i in range(steps+1):
        x,y=dx*i/steps,dy*i/steps
        clear=not any(-extent['rear']<=px-x<=extent['front'] and -extent['right']<=py-y<=extent['left'] for px,py in points)
        sample=dict(x_m=pose['x_m']+c*x-s*y,y_m=pose['y_m']+s*x+c*y,yaw_rad=yaw)
        clear=clear and body_clear(snapshot,sample,extent)['clear']
        if initial_clear is None:initial_clear=clear
        if not clear:
            if initial_clear:return False # not an existing overlap: ordinary collision rejection
            padded_clear=False
        path.append((sample['x_m'],sample['y_m'],yaw))
    if not padded_clear:
        if not allow_padding_escape:return False
        # An existing padding overlap must not imprison a physically clear
        # chassis. Permit only a fixed-yaw retreat that leaves every initial
        # contact, never a rotation, physical overlap or new contact.
        from .cargo_recovery import padding_escape_clear
        obstacles=[(pose['x_m']+c*x-s*y,pose['y_m']+s*x+c*y) for x,y in points]
        if not padding_escape_clear(snapshot,path,footprint,obstacles,zones,padding=margin+bound):return False
        # Occupied-cell overlap must not hide unknown cells in the same body
        # check. Keep the full unknown/boundary reserve at every sample.
        raw=snapshot['data']
        class UnknownOnly:
            def __getitem__(self,index):
                value=raw[index]
                return 0 if 65<=value<=100 else value
        # A virtual view avoids copying a potentially large map in the lease loop.
        known={**snapshot,'data':UnknownOnly()}
        for x,y,a in path:
            if not body_clear(known,dict(x_m=x,y_m=y,yaw_rad=a),extent)['clear']:return False
        last=dict(x_m=path[-1][0],y_m=path[-1][1],yaw_rad=yaw)
        if not body_clear(snapshot,last,extent)['clear']:return False
        if any(-extent['rear']<=px-dx<=extent['front'] and -extent['right']<=py-dy<=extent['left'] for px,py in points):return False
    if zones is not None:
        try:zones.validate_path(path)
        except StepError:return False
    return True


def lateral_sweep_clear(snapshot,pose,view,footprint,margin,distance):
    return translation_sweep_clear(snapshot,pose,view,footprint,margin,(0.,distance))


def rotation_sweep_clear(snapshot,pose,view,footprint,margin,angle,zones=None):
    """Check every oriented body along an observation turn, including unknown."""
    points=view.get('obstacle_points') if view else None
    if not view or view.get('valid') is not True or points is None or not 0.<abs(angle)<=math.tau+1.e-8:
        return False
    radius=math.hypot(max(footprint['front'],footprint['rear'])+margin,
                      max(footprint['left'],footprint['right'])+margin)
    steps=max(1,math.ceil(radius*abs(angle)/.01));bound=radius*abs(angle)/steps/2.
    extent={name:value+margin+bound for name,value in footprint.items()};path=[]
    for i in range(steps+1):
        a=angle*i/steps;c,s=math.cos(a),math.sin(a)
        if any(-extent['rear']<=c*x+s*y<=extent['front'] and -extent['right']<=-s*x+c*y<=extent['left'] for x,y in points):return False
        sample={**pose,'yaw_rad':pose['yaw_rad']+a}
        if not body_clear(snapshot,sample,extent)['clear']:return False
        path.append((pose['x_m'],pose['y_m'],sample['yaw_rad']))
    if zones is not None:
        try:zones.validate_path(path)
        except StepError:return False
    return True


class MappingNavigator:
    def __init__(self,adapter,exploration):
        self.adapter=adapter;self.exploration=exploration;self.target=None;self.result=None;self.started=0.
        self.best_distance=math.inf;self.progress_at=0.;self.velocity_missing_at=None;self.progress_pose=None
        self.path=();self.side=None;self.side_pending=False;self.side_attempts=[];self.side_run=None
        self.velocity_blocked_at=None
        self.stationary_at = None
        self.side_progress=None
        self.observation=None;self.observation_attempts=[];self.observation_failure=None
        self.lidar_reactive=None
        self.recovery_wait_at=None;self.recovery_reason=None
        self.retarget_evidence = None
        self.retarget_after = 0.
        self.trail_session = None
        self.trail = []
        self.egress = None
        self.egress_retry_at = 0.
        self.rotation_sample = None
        self.passage = None
        self.passage_goal = None
        self.last_failure = None

    def record_trail(self, session, pose, now):
        """Record actual travel within a single SLAM graph."""
        if self.trail_session != session:
            self.trail_session = session
            self.trail.clear()
            self.egress_retry_at = 0.
            self.last_failure = None
        if self.egress is not None:
            return
        odom = getattr(self.adapter,'odom_pose_sample',None)
        if not odom or not -.05 <= now-odom[1] <= .35:
            return
        point = (pose['x_m'],pose['y_m'])
        odom_point = tuple(odom[0][:2])
        if self.trail:
            last,last_odom = self.trail[-1]
            step = math.dist(last,point)
            if step < .075:
                return
            if step > .24 or abs(step-math.dist(last_odom,odom_point)) > .055:
                self.trail.clear()
            else:
                # Trim small loops when exploration comes back to a recent point.
                for index in range(len(self.trail)-2,max(-1,len(self.trail)-12),-1):
                    if math.dist(self.trail[index][0],point) < .055:
                        del self.trail[index+1:]
                        return
        self.trail.append((point,odom_point))
        del self.trail[:-64]

    def try_trail_escape(self, pose, now, snapshot, view, odom):
        if now < self.egress_retry_at or len(self.trail) < 4:
            return False
        origin = point = (pose['x_m'],pose['y_m'])
        targets = []
        total = 0.
        for previous,_ in reversed(self.trail):
            segment = math.dist(point,previous)
            if segment < .035:
                continue
            if segment > .19 or total+segment > .80:
                break
            targets.append(previous)
            point = previous
            total += segment
        if total < .24 or math.dist(origin,targets[-1]) < .22:
            return False
        self.egress = dict(targets=targets,yaw=pose['yaw_rad'],map_origin=origin,odom_origin=odom,
                           started=now,progress_at=now,progress_origin=origin)
        if not any(self.trail_velocity(pose,now,snapshot,view)):
            return False
        self.egress_retry_at = now+22.
        return True

    def trail_velocity(self, pose, now, snapshot, view):
        state = self.egress
        def stop(reason):
            self.egress = None
            self.recovery_reason = reason
            return 0.,0.,0.
        cfg = self.exploration.cfg
        odom = getattr(self.adapter,'odom_pose_sample',None)
        if (not odom or not -.05<=now-odom[1]<=.35 or getattr(self.adapter,'motion_uncertain',False)
                or not view or not view.get('valid') or view.get('nearest_lidar_m',0.)<=cfg['lidar_stop_distance_m']):
            return stop('ROOM_EXIT_SENSORS_NOT_READY')
        point = (pose['x_m'],pose['y_m'])
        delta = tuple(v-o for v,o in zip(point,state['map_origin']))
        odom_delta = tuple(v-o for v,o in zip(odom[0][:2],state['odom_origin'][:2]))
        rotation = state['yaw']-state['odom_origin'][2]
        c,s = math.cos(rotation),math.sin(rotation)
        expected = (c*odom_delta[0]-s*odom_delta[1],s*odom_delta[0]+c*odom_delta[1])
        if (math.dist(delta,expected) > .055
                or abs(math.remainder(pose['yaw_rad']-state['yaw'],math.tau)) > .10
                or abs(math.remainder(odom[0][2]-state['odom_origin'][2],math.tau)) > .10):
            return stop('ROOM_EXIT_POSE_CHANGED')
        if now-state['started'] > 18.:
            return stop('ROOM_EXIT_TIME_LIMIT')
        if math.dist(point,state['progress_origin']) >= .015:
            state['progress_at'] = now
            state['progress_origin'] = point
        elif now-state['progress_at'] > 1.5:
            return stop('ROOM_EXIT_NO_PROGRESS')
        targets = state['targets']
        while targets and math.dist(point,targets[0]) <= .028:
            targets.pop(0)
        if not targets:
            return stop('ROOM_EXIT_REPLAN')
        motion = self.adapter.cfg['motion']
        c,s = math.cos(pose['yaw_rad']),math.sin(pose['yaw_rad'])
        velocity = None
        for index,dest in enumerate(targets):
            dx,dy = dest[0]-point[0],dest[1]-point[1]
            distance = math.hypot(dx,dy)
            if distance <= .028:
                continue
            if distance > ROOM_EXIT_LOOKAHEAD_M:
                break
            # Look through nearly straight breadcrumbs, then slow for the
            # actual corner. A clear diagonal must not skip a turn and double back.
            if any(abs(dx*(py-point[1])-dy*(px-point[0]))>.025*distance
                   for px,py in targets[:index]):
                break
            a,b = c*dx+s*dy,-s*dx+c*dy
            if (a < 0. and not (motion.get('allow_reverse') and cfg.get('reverse_enabled'))
                    or abs(b) > .001 and not motion.get('allow_strafe')):
                break
            extent,margin,zones=cfg['footprint'],cfg['stop_margin_m'],getattr(self.adapter,'zones',None)
            clear=translation_sweep_clear(snapshot,pose,view,extent,margin,(a,b),zones,
                                          max_length=ROOM_EXIT_LOOKAHEAD_M,allow_padding_escape=False)
            if not clear and (velocity is not None or not translation_sweep_clear(
                    snapshot,pose,view,extent,margin,(a,b),zones,max_length=ROOM_EXIT_LOOKAHEAD_M)):
                break
            # Padding-only contacts can be released at a creep, never at
            # room-exit speed. An actual contact cannot authorize motion.
            cruise=ROOM_EXIT_SPEED_MPS if clear else MAPPING_ESCAPE_SPEED_MPS
            speed = min(cruise,cfg['speed_mps'],max(.02,distance*.9))
            if a < 0.:
                speed = min(speed,cfg.get('max_reverse_mps',.10)*distance/-a,
                            motion.get('max_reverse_speed_mps',.10)*distance/-a)
            velocity = (speed*a/distance,speed*b/distance,0.)
        if velocity is None:
            return stop('ROOM_EXIT_TRAIL_BLOCKED')
        self.recovery_reason = 'MAPPING_FOLLOW_EXIT_TRAIL'
        return velocity

    def rotation_oscillating(self, velocity, pose, now, replan_after):
        x,y,yaw = velocity
        if math.hypot(x,y) >= .03:
            self.rotation_sample = None
            return False
        if abs(yaw) < .10:
            return False
        sign = 1 if yaw>0 else -1
        point = (pose['x_m'],pose['y_m'])
        sample = self.rotation_sample
        if sample is None or math.dist(point,sample[0]) >= .04:
            self.rotation_sample = (point,now,sign,0)
            return False
        origin,start,last,flips = sample
        flips += sign != last
        self.rotation_sample = (origin,start,sign,flips)
        return flips >= 2 and now-start >= replan_after

    @property
    def active(self):return self.target is not None or self.side is not None or self.side_pending or self.observation is not None or self.egress is not None
    async def stop(self):
        manual_active=self.side is not None or self.observation is not None or self.egress is not None
        self.egress=None
        self.passage = None
        self.passage_goal = None
        self.rotation_sample=None
        self.side=None;self.side_pending=False
        self.side_progress=None
        self.observation=None
        self.velocity_blocked_at=None
        self.stationary_at = None
        self.recovery_wait_at=None;self.recovery_reason=None
        self.retarget_evidence = None
        if self.target is None and not manual_active:return
        try:
            if not await self.adapter.stop():raise StepError('GOAL_STOP_UNCONFIRMED')
        finally:self.target=None;self.result=None

    def resume_after_sensor_hold(self, hold_started, now):
        """Count time without usable sensors separately from lack of progress."""
        if self.egress is not None:
            self.egress['progress_at'] += max(0., now-max(hold_started,self.egress['progress_at']))
            self.egress['started'] += max(0., now-max(hold_started,self.egress['started']))
        if self.target is None:
            return
        self.progress_at += max(0., now - max(hold_started, self.progress_at))
        self.velocity_missing_at = None
        self.velocity_blocked_at = None
        self.stationary_at = None
        self.rotation_sample = None
        self.retarget_evidence = None

    async def retarget_observed(self, plan, snapshot, pose, now):
        """Retire an en-route frontier only after two distinct map revisions agree."""
        if self.passage is not None:
            return False
        target = self.target
        goal = plan.get('goal') or {}
        anchor = target.get('frontier_anchor') if target else None
        alternative = goal.get('frontier_anchor')
        revision = self.exploration.observed_revision
        point = (pose['x_m'], pose['y_m'])
        if (anchor is None or alternative is None or revision is None or now < self.retarget_after
                or now-self.started < 3. or self.result is None or self.result.done()
                or (self.progress_pose is not None and now - self.progress_at < 1.)
                or math.dist(point, (target['x_m'],target['y_m'])) < .40
                or math.dist(anchor, alternative) < .50
                or plan.get('seed_obstacle_clearance_m',0.) < plan.get('clearance_radius_m',.25)+.07
                or plan.get('seed_unknown_clearance_m',0.) < plan.get('body_radius_m',.21)+.05):
            self.retarget_evidence = None
            return False
        previous = self.retarget_evidence
        if previous and revision == previous[0]:
            return False
        if not frontier_is_observed(snapshot, anchor):
            self.retarget_evidence = None
            return False
        self.retarget_evidence = (revision, alternative)
        if not previous or math.dist(previous[1],alternative) > .40:
            return False
        await self.stop()
        self.exploration.exclude_goal(target,now,ttl=8.,radius=.20)
        self.retarget_after = now+5.
        return True

    def note_velocity_limit(self,requested,applied,now):
        """A blocked translation replans; an ordinary in-place alignment does not."""
        wanted=math.hypot(*requested[:2])>.01
        blocked=math.hypot(*applied[:2])<=.005
        if self.target is not None and wanted and blocked:
            if self.velocity_blocked_at is None:self.velocity_blocked_at=now
        else:self.velocity_blocked_at=None

    def start_sideways(self,run,pose,now,snapshot,view,odom_speed):
        """Try one of eight bounded translations; yaw stays fixed until replanning."""
        motion=self.adapter.cfg.get('motion',{});cfg=self.exploration.cfg
        if cfg['vehicle']!='rigid' or motion.get('chassis_model')!='MENTORPI_M1_MECANUM':
            self.side_pending=False;self.recovery_reason='RECOVERY_UNSUPPORTED'
            return
        if self.side_run!=run:
            self.side_run=run;self.side_attempts=[];self.observation_attempts=[];self.observation_failure=None
            self.recovery_wait_at=None
        if self.target is not None or self.side is not None or self.observation is not None or self.egress is not None:return
        self.side_attempts=[p for p in self.side_attempts if now-p[2]<30.]
        x,y,yaw=pose['x_m'],pose['y_m'],pose['yaw_rad']
        odom=getattr(self.adapter,'odom_pose_sample',None)
        twist=getattr(self.adapter,'odom_twist_sample',None)
        if (not odom or not -.05<=now-odom[1]<=.35
                or not twist or not -.05<=now-twist[1]<=.35 or math.hypot(*twist[0][:2])>.02
                or abs(twist[0][2])>.03 or getattr(self.adapter,'motion_uncertain',False)
                or odom_speed.get('age_sec',math.inf)>.35 or abs(odom_speed.get('value',math.inf))>.02):
            if self.recovery_wait_at is None:self.recovery_wait_at=now
            self.side_pending=now-self.recovery_wait_at<2.
            self.recovery_reason='WAITING_FOR_RECOVERY_STOP' if self.side_pending else 'RECOVERY_STOP_TIMEOUT'
            return
        self.side_pending=False;self.recovery_wait_at=None
        if (not view or not view.get('valid')
                or view.get('nearest_lidar_m',0.)<=cfg['lidar_stop_distance_m']):
            self.recovery_reason='RECOVERY_SCAN_NOT_READY';return
        if self.try_trail_escape(pose,now,snapshot,view,odom[0]):
            return
        point=None
        if self.path:
            nearest=min(range(len(self.path)),key=lambda i:math.hypot(x-self.path[i][0],y-self.path[i][1]))
            point=next(((px,py) for px,py in self.path[nearest+1:] if math.hypot(px-x,py-y)>=.12),None)
        desired_yaw=math.atan2(point[1]-y,point[0]-x) if point else yaw
        # Reuse the vendor-style hysteretic side choice only as a preference.
        # MAR still checks the complete known map/scan sweep and owns velocity.
        if (cfg.get('frontier_lidar_avoidance',True)
                and all(key in view for key in ('front_m','left_m','right_m'))
                and view['front_m']<=cfg.get('turn_clearance_m',.2)):
            if self.lidar_reactive is None:
                from .lidar_reactive import LidarReactive
                self.lidar_reactive=LidarReactive()
            preference,reason=self.lidar_reactive.current(view,cfg,cfg.get('scan_max_age_sec',.4),now,run)
            length=math.hypot(*preference[:2])
            if reason=='LIDAR_SIDE_ESCAPE' and length>.005:
                direction=(preference[0]/length,preference[1]/length)
                if self.start_translation(pose,now,snapshot,view,odom[0],[direction]):return
            elif reason=='LIDAR_TURN_TO_CLEAR_SIDE' and preference[2]:
                desired_yaw=yaw+math.copysign(math.pi/2,preference[2])
        desired=(0.,0.)
        if point is not None:
            dx,dy=point[0]-x,point[1]-y;c,s=math.cos(yaw),math.sin(yaw)
            forward,side=c*dx+s*dy,-s*dx+c*dy;norm=math.hypot(forward,side)
            if norm>1.e-6:desired=(forward/norm,side/norm)
        diagonal=math.sqrt(.5)
        directions=[(1.,0.),(0.,1.),(0.,-1.),(-1.,0.),
                    (diagonal,diagonal),(diagonal,-diagonal),(-diagonal,diagonal),(-diagonal,-diagonal)]
        directions=[(a,b) for a,b in directions
                    if (a>=0. or motion.get('allow_reverse') is True and cfg.get('reverse_enabled'))
                    and (not b or motion.get('allow_strafe') is True)]
        # A missing/unreachable frontier path is not a missing escape direction.
        # Prefer increasing physical clearance from nearby scan returns, using
        # path alignment only as a tie-breaker. Sweeps still authorize motion.
        f=cfg['footprint']
        def gap(px,py):
            return math.hypot(max(-f['rear']-px,px-f['front'],0.),max(-f['right']-py,py-f['left'],0.))
        nearby=[(px,py) for px,py in view.get('obstacle_points',()) if gap(px,py)<.25]
        baseline=min((gap(px,py) for px,py in nearby),default=0.)
        length=cfg.get('frontier_escape_min_m',.1)
        def rank(d):
            gain=min((gap(px-d[0]*length,py-d[1]*length) for px,py in nearby),default=baseline)-baseline
            return (-gain,-(d[0]*desired[0]+d[1]*desired[1]))
        directions.sort(key=rank)
        # Crossing a doorway with a fixed heading generally needs less room
        # than turning the entire chassis. Observe by rotating only if none
        # of the clearance-checked translations is available.
        if not self.start_translation(pose,now,snapshot,view,odom[0],directions):
            self.start_observation(pose,now,snapshot,view,odom[0],desired_yaw)

    def start_translation(self,pose,now,snapshot,view,odom,directions):
        cfg=self.exploration.cfg;motion=self.adapter.cfg.get('motion',{})
        if len(self.side_attempts)>=4:
            self.recovery_reason='RECOVERY_ATTEMPT_BUDGET';return False
        x,y=pose['x_m'],pose['y_m']
        margin=cfg['stop_margin_m']
        for direction in directions:
            if direction[0]<0. and not (motion.get('allow_reverse') is True and cfg.get('reverse_enabled')):continue
            if direction[1] and motion.get('allow_strafe') is not True:continue
            if any(math.hypot(x-px,y-py)<.20 and a*direction[0]+b*direction[1]>.99
                   for px,py,_,a,b in self.side_attempts):continue
            for length in (cfg.get('frontier_escape_max_m',.15),cfg.get('frontier_escape_min_m',.10)):
                translation=tuple(v*length for v in direction)
                if translation_sweep_clear(snapshot,pose,view,cfg['footprint'],margin,translation,
                                           getattr(self.adapter,'zones',None)):
                    self.side=(now,dict(pose),odom,translation)
                    self.side_progress=(0.,now)
                    self.side_attempts.append((x,y,now,*direction))
                    self.velocity_blocked_at=None
                    self.recovery_reason='MAPPING_REPOSITIONING'
                    return True
        self.recovery_reason='RECOVERY_NO_CLEAR_TRANSLATION'
        return False

    def start_observation(self,pose,now,snapshot,view,odom,desired_yaw):
        cfg=self.exploration.cfg
        if not cfg.get('frontier_observation_rotation',True):return False
        self.observation_attempts=[p for p in self.observation_attempts if now-p[2]<30.]
        if any(math.hypot(pose['x_m']-x,pose['y_m']-y)<.25 for x,y,_ in self.observation_attempts):return False
        failed=self.observation_failure
        if failed is not None and now-failed[2]<1. and math.hypot(pose['x_m']-failed[0],pose['y_m']-failed[1])<.05:return False
        maximum=min(math.tau,cfg.get('frontier_observation_max_rad',math.tau))
        delta=math.atan2(math.sin(desired_yaw-pose['yaw_rad']),math.cos(desired_yaw-pose['yaw_rad']))
        sign=(1. if delta>0 else -1.) if abs(delta)>.15 else (1. if view.get('left_m',0.)>=view.get('right_m',0.) else -1.)
        candidates=[]
        if abs(delta)>.15:candidates.append(math.copysign(min(abs(delta),maximum),delta))
        candidates.append(sign*maximum)
        candidates.extend((sign*min(math.pi/2,maximum),-sign*min(math.pi/2,maximum)))
        zones=getattr(self.adapter,'zones',None)
        for angle in candidates:
            if abs(angle)<.15:continue
            if rotation_sweep_clear(snapshot,pose,view,cfg['footprint'],cfg['stop_margin_m'],angle,zones):
                self.observation=dict(started=now,origin=dict(pose),odom_origin=odom,
                    previous_yaw=odom[2],previous_at=now,accumulated=0.,target=angle,best=0.,progress_at=now)
                self.observation_attempts.append((pose['x_m'],pose['y_m'],now));self.observation_failure=None
                self.velocity_blocked_at=None
                self.recovery_reason='MAPPING_OBSERVING_ROTATION'
                return True
        self.observation_failure=(pose['x_m'],pose['y_m'],now)
        return False

    def observation_velocity(self,pose,now,snapshot,view):
        state=self.observation;cfg=self.exploration.cfg
        def stop():self.observation=None;return 0.,0.,0.
        if state is None:return 0.,0.,0.
        odom=getattr(self.adapter,'odom_pose_sample',None);twist=getattr(self.adapter,'odom_twist_sample',None)
        if (not odom or not -.05<=now-odom[1]<=.35 or not twist or not -.05<=now-twist[1]<=.35
                or math.hypot(*twist[0][:2])>.03 or getattr(self.adapter,'motion_uncertain',False)
                or not view or not view.get('valid') or view.get('nearest_lidar_m',0.)<=cfg['lidar_stop_distance_m']):return stop()
        origin=state['origin'];o=state['odom_origin'];position=odom[0]
        wrap=lambda a:math.atan2(math.sin(a),math.cos(a))
        if (math.hypot(position[0]-o[0],position[1]-o[1])>.025
                or math.hypot(pose['x_m']-origin['x_m'],pose['y_m']-origin['y_m'])>.04
                or abs(wrap((pose['yaw_rad']-origin['yaw_rad'])-(position[2]-o[2])))>.15):return stop()
        step=wrap(position[2]-state['previous_yaw']);dt=max(0.,now-state['previous_at'])
        if abs(step)>.15+cfg['angular_rps']*dt:return stop()
        state['accumulated']+=step;state['previous_yaw']=position[2];state['previous_at']=now
        sign=math.copysign(1.,state['target']);progress=sign*state['accumulated'];remaining=abs(state['target'])-progress
        if progress<-.03 or remaining<=.03:return stop()
        cap=min(.8,cfg['angular_rps'])
        if now-state['started']>min(90.,3.+1.5*abs(state['target'])/max(.1,cap)):return stop()
        if progress>=state['best']+.02:state['best']=progress;state['progress_at']=now
        elif now-state['progress_at']>1.5:return stop()
        rate=min(cap,max(.1,remaining))
        horizon=cfg.get('scan_max_age_sec',.4)+.35+rate/2.4
        angle=sign*min(remaining,rate*horizon)
        if not rotation_sweep_clear(snapshot,pose,view,cfg['footprint'],cfg['stop_margin_m'],angle,
                                    getattr(self.adapter,'zones',None)):return stop()
        return 0.,0.,sign*rate

    def sideways_velocity(self,pose,now,snapshot,view):
        if self.egress is not None:return self.trail_velocity(pose,now,snapshot,view)
        if self.observation is not None:return self.observation_velocity(pose,now,snapshot,view)
        if self.side is None:return 0.,0.,0.
        started,origin,odom_origin,translation=self.side
        odom=getattr(self.adapter,'odom_pose_sample',None)
        def stop():
            self.side=None
            self.side_progress=None
            return 0.,0.,0.
        if not odom or not -.05<=now-odom[1]<=.35:return stop()
        dx,dy=odom[0][0]-odom_origin[0],odom[0][1]-odom_origin[1]
        c,s=math.cos(odom_origin[2]),math.sin(odom_origin[2])
        forward,side=c*dx+s*dy,-s*dx+c*dy
        map_dx,map_dy=pose['x_m']-origin['x_m'],pose['y_m']-origin['y_m']
        map_yaw=origin['yaw_rad'];odom_yaw=odom[0][2]-odom_origin[2]
        map_forward=math.cos(map_yaw)*map_dx+math.sin(map_yaw)*map_dy
        map_side=-math.sin(map_yaw)*map_dx+math.cos(map_yaw)*map_dy
        yaw_error=pose['yaw_rad']-map_yaw
        distance=math.hypot(*translation);ux,uy=translation[0]/distance,translation[1]/distance
        progress=forward*ux+side*uy;cross=-forward*uy+side*ux
        if (abs(cross)>.025 or math.hypot(map_forward-forward,map_side-side)>.04 or progress<-.001
                or abs(math.atan2(math.sin(yaw_error),math.cos(yaw_error)))>.10
                or abs(math.atan2(math.sin(odom_yaw),math.cos(odom_yaw)))>.10):return stop()
        remaining=distance-progress
        if remaining<=.008:return stop()
        cfg=self.exploration.cfg
        speed_cap=min(MAPPING_ESCAPE_SPEED_MPS,cfg['speed_mps'])
        if ux<0:
            speed_cap=min(speed_cap,cfg.get('max_reverse_mps',.1)/abs(ux),
                          self.adapter.cfg['motion'].get('max_reverse_speed_mps',.1)/abs(ux))
        timeout=min(12.,2.+distance/max(.005,min(.02,speed_cap)))
        if now-started>timeout:return stop()
        best,at=self.side_progress if self.side_progress is not None else (0.,started)
        if progress>=best+.005:self.side_progress=(progress,now)
        elif now-at>1.5:return stop()
        if (not view or not view.get('valid')
                or view.get('nearest_lidar_m',0.)<=cfg['lidar_stop_distance_m']):return stop()
        if not translation_sweep_clear(snapshot,pose,view,cfg['footprint'],cfg['stop_margin_m'],
                                       (ux*remaining,uy*remaining),getattr(self.adapter,'zones',None)):
            return stop()
        speed=min(speed_cap,max(.02,remaining))
        return ux*speed,uy*speed,0.
    async def failed_goal(self, goal, pose, now, reason, *, ttl=20., radius=.25, recover=True, passage=None):
        """Confirm the stop before releasing a waypoint or changing clusters."""
        passage = self.passage or passage
        destination = self.passage_goal or goal
        await self.stop()
        anchor = destination.get('frontier_anchor') or (destination['x_m'], destination['y_m'])
        point = (pose['x_m'], pose['y_m']) if pose else None
        run = getattr(self.exploration, 'run', None)
        last = self.last_failure
        repeated = (point and last and last[3] and last[0] == run and now-last[1] < 30.
                    and math.dist(last[2], anchor) < .4 and math.dist(last[3], point) < .2)
        if passage or repeated:
            self.exploration.defer_cluster(destination, now, passage=passage)
            self.last_failure = None
            self.adapter.node.get_logger().warning(
                f'MAPPING_CLUSTER_DEFERRED run={run} reason={reason} anchor={anchor} '
                f'pose={point} exit={passage.landing if passage else None} ttl_sec=30')
            return (0., 0., 0.), 'FRONTIER_CLUSTER_DEFERRED'
        self.last_failure = (run, now, anchor, point)
        self.exploration.exclude_goal(goal, now, ttl=ttl, radius=radius)
        self.side_pending = recover
        return (0., 0., 0.), reason

    def needs_exit_approach(self, plan, pose, now):
        """A doorway may first enter the local search window en route."""
        passage = plan.get('passage')
        if (self.passage or not passage or not self.target or not plan.get('goal')
                or now - self.progress_at < 1. or self.result is None or self.result.done()):
            return False
        if self.progress_pose and math.hypot(pose['x_m']-self.progress_pose['x_m'],
                                             pose['y_m']-self.progress_pose['y_m']) >= .05:
            return False
        def anchor(goal):
            return goal.get('frontier_anchor') or (goal['x_m'], goal['y_m'])
        # Only interrupt a stalled trip to the same cluster, never a healthy
        # crossing or a trip whose replacement happens to be behind a door.
        return (math.dist(anchor(plan['goal']), anchor(self.target)) < passage.clearance
                and passage.project((pose['x_m'],pose['y_m']))[0] < 0)

    async def tick(self,plan,pose,now):
        returning = plan.get('reason') == 'RETURNING_TO_START'
        from geometry_msgs.msg import PoseStamped
        from nav2_msgs.action import NavigateToPose
        if self.passage is not None and self.passage.crossed(pose):
            await self.stop()
            self.last_failure = None
            self.exploration.invalidate_plan()
            self.adapter.node.get_logger().info(
                f'MAPPING_EXIT_CLEARED run={self.exploration.run} pose={pose["x_m"],pose["y_m"]}')
            return (0., 0., 0.), 'ROOM_EXIT_CLEARED'
        if not returning and self.needs_exit_approach(plan, pose, now):
            await self.stop()
            self.exploration.invalidate_plan()
            self.adapter.node.get_logger().info(
                f'MAPPING_EXIT_REPLAN run={self.exploration.run} center={plan["passage"].center}')
            return (0., 0., 0.), 'REPLANNING_EXIT_APPROACH'
        if self.result is not None and self.result.done():
            terminal=self.result.result();target=self.target
            if self.passage is not None:
                reason = 'ROOM_EXIT_SHORT_OF_CLEARANCE' if terminal.status == 4 else 'ROOM_EXIT_NAV2_FAILED'
                return await self.failed_goal(target, pose, now, reason)
            if not returning and terminal.status != 4:
                return await self.failed_goal(target, pose, now, 'REPLANNING_UNREACHABLE_FRONTIER',
                                              recover=terminal.status == 6)
            await self.stop()
            if returning:
                return (0.,0.,0.), 'RETURN_FINISHED' if terminal.status==4 else 'RETURN_ROUTE_UNAVAILABLE'
            self.last_failure = None
            self.exploration.exclude_goal(target,now,ttl=5.,radius=.12,arrived=True)
            return (0.,0.,0.),'OBSERVING_FRONTIER'
        if self.target is None:
            goal=plan['goal']
            if returning:
                self.last_failure = None
            passage = None if returning else plan.get('passage')
            if passage:
                if passage.project((pose['x_m'], pose['y_m']))[0] >= 0:
                    self.exploration.invalidate_plan()
                    return (0., 0., 0.), 'REPLANNING_EXIT_APPROACH'
                goal = passage.waypoint()
            if math.hypot(goal['x_m']-pose['x_m'],goal['y_m']-pose['y_m'])<.06:
                self.exploration.exclude_goal(goal,now,ttl=5.,radius=.08);return (0.,0.,0.),'OBSERVING_FRONTIER'
            if not self.adapter.nav.server_is_ready():raise StepError('NAV2_MAPPING_NOT_READY')
            msg=PoseStamped();msg.header.frame_id=self.adapter.cfg['ros']['map_frame'];msg.header.stamp=self.adapter.node.get_clock().now().to_msg()
            msg.pose.position.x=float(goal['x_m']);msg.pose.position.y=float(goal['y_m'])
            msg.pose.orientation.z=math.sin(goal['yaw_rad']/2);msg.pose.orientation.w=math.cos(goal['yaw_rad']/2)
            request=NavigateToPose.Goal();request.pose=msg
            request.behavior_tree=str(Path(__file__).resolve().parents[1]/'config/navigate_no_recovery.xml')
            self.path=tuple(plan.get('path',()))
            self.adapter.clear_navigation_velocity()
            sent=self.adapter.nav.send_goal_async(request)
            try:handle=await self.adapter.future(sent,timeout=2)
            except BaseException:self.adapter._defer_motion_cancel(sent);raise
            if not handle.accepted:
                if returning:
                    return (0., 0., 0.), 'RETURN_ROUTE_UNAVAILABLE'
                return await self.failed_goal(plan['goal'], pose, now, 'REPLANNING_REJECTED_FRONTIER',
                                              passage=passage)
            self.adapter.goal=handle;self.target=dict(goal);self.result=handle.get_result_async();self.started=now
            # An unavailable server, send timeout or rejection must never
            # leave the next run holding a waypoint with no action handle.
            if passage:
                self.passage = passage
                self.passage_goal = dict(plan['goal'])
                self.adapter.node.get_logger().info(
                    f'MAPPING_EXIT_LOCKED run={self.exploration.run} center={passage.center} '
                    f'landing={passage.landing} clearance_m={passage.clearance:.3f} '
                    f'destination={self.passage_goal}')
            self.recovery_reason=None
            self.velocity_blocked_at=None
            self.path=tuple(plan.get('path',()))
            self.best_distance=math.hypot(goal['x_m']-pose['x_m'],goal['y_m']-pose['y_m']);self.progress_at=now;self.velocity_missing_at=None
            self.progress_pose=dict(pose)
        distance=math.hypot(self.target['x_m']-pose['x_m'],self.target['y_m']-pose['y_m'])
        # A path around a wall can initially lead away from the goal. Measure
        # actual translation as well as goal distance; retain a total timeout
        # so oscillation cannot keep an unreachable goal alive indefinitely.
        moved=self.progress_pose is not None and math.hypot(pose['x_m']-self.progress_pose['x_m'],pose['y_m']-self.progress_pose['y_m'])>=.05
        if distance<self.best_distance-.04 or moved:
            self.best_distance=min(self.best_distance,distance);self.progress_at=now;self.progress_pose=dict(pose)
        cfg=getattr(self.exploration,'cfg',{})
        if (self.velocity_blocked_at is not None
                and now-self.velocity_blocked_at>=frontier_replan_delay(cfg)):
            return await self.failed_goal(self.target, pose, now, 'REPLANNING_BLOCKED_FRONTIER',
                                          ttl=10., radius=.15)
        if (now-self.progress_at>cfg.get('frontier_stall_sec',8.)
                or now-self.started>cfg.get('frontier_goal_timeout_sec',60.)):
            return await self.failed_goal(self.target, pose, now, 'REPLANNING_STALLED_FRONTIER')
        velocity,fresh=self.adapter.navigation_velocity()
        odom = getattr(self.adapter, 'odom_twist_sample', None)
        stopped=(odom is not None and -.05 <= now - odom[1] <= .35
                 and all(abs(v)<=.01 for v in odom[0]) and len(odom[0])==3)
        if not fresh:
            self.rotation_sample=None
            self.stationary_at = None
            if self.velocity_missing_at is None:self.velocity_missing_at=now
            # A verified standstill with no new Nav2 command can replan after
            # two controller planning cycles. Keep the cold-start grace period.
            fast_retry=stopped and not moved and not returning and not self.passage
            missing,minimum=(2.,3.) if fast_retry else (3.,5.)
            if now-self.velocity_missing_at>=missing and now-self.started>=minimum:
                return await self.failed_goal(self.target, pose, now, 'REPLANNING_STALE_NAV2', recover=False)
            return (0.,0.,0.),'WAITING_FOR_NAV2_VELOCITY'
        self.velocity_missing_at=None
        replan_after = cfg.get('frontier_stationary_replan_sec', 2.)
        stationary = not returning and not moved and max(map(abs, velocity)) <= .005 and stopped
        if stationary:
            if self.stationary_at is None:
                self.stationary_at = now
            elif now - self.stationary_at >= replan_after:
                return await self.failed_goal(self.target, pose, now, 'REPLANNING_STATIONARY_FRONTIER',
                                              ttl=10., radius=.15, recover=False)
        else:
            self.stationary_at = None
        if not returning and (self.passage or len(self.trail)>=4) and self.rotation_oscillating(velocity,pose,now,replan_after):
            return await self.failed_goal(self.target, pose, now, 'REPLANNING_ROTATION_OSCILLATION')
        return velocity, 'MAPPING_EXIT_TO_HALL' if self.passage else 'FOLLOW_FRONTIER_NAV2'
