"""ROS-independent localization evidence. A fresh TF alone is not a localization proof."""
import math
from .contracts import StepError

DEFAULTS = dict(enabled=False, mode='global', max_sensor_age_sec=.6, max_pose_age_sec=.8,
                max_xy_std_m=.15, max_yaw_std_rad=.20, min_scan_match=.60,
                min_known_fraction=.50, min_valid_beams=40, match_distance_m=.12,min_particle_support=.85,
                stable_sec=3., stable_scans=8, bootstrap_timeout_sec=60.,
                max_tf_amcl_distance_m=.35, max_tf_amcl_yaw_rad=.4,
                tracking_quality_grace_sec=2.0, tracking_max_pose_age_sec=8.0, tracking_min_scan_match=.55,
                tracking_recovery_sec=10., stationary_recovery_sec=60.)

def configuration(raw):
    cfg={**DEFAULTS, **raw}
    if type(cfg['enabled']) is not bool or cfg['mode'] not in ('global','seed','manual'):
        raise StepError('INVALID_LOCALIZATION_CONFIG')
    bounds={'max_sensor_age_sec':(.1,2), 'max_pose_age_sec':(.2,1), 'max_xy_std_m':(.02,.5),
            'max_yaw_std_rad':(.03,.6), 'min_scan_match':(.3,1), 'min_known_fraction':(.1,1),
            'min_valid_beams':(10,1000), 'match_distance_m':(.02,.3), 'stable_sec':(1,15),
            'stable_scans':(3,100), 'bootstrap_timeout_sec':(10,300),
            'max_tf_amcl_distance_m':(.05,.6), 'max_tf_amcl_yaw_rad':(.05,.7)}
    bounds['min_particle_support']=(.7,1)
    bounds['tracking_quality_grace_sec']=(0.,2.)
    bounds['tracking_max_pose_age_sec']=(.8,10.)
    bounds['tracking_min_scan_match']=(.4,1.)
    bounds['tracking_recovery_sec']=(2.,30.)
    bounds['stationary_recovery_sec']=(10.,120.)
    for key,(lo,hi) in bounds.items():
        value=cfg[key]
        if type(value) not in (int,float) or not math.isfinite(value) or not lo<=value<=hi:
            raise StepError('INVALID_LOCALIZATION_CONFIG',key)
    for key in ('stable_scans','min_valid_beams'):
        if type(cfg[key]) is not int:raise StepError('INVALID_LOCALIZATION_CONFIG',key)
    if cfg['enabled']:
        if not cfg.get('map_id') or not cfg.get('map_asset_hash'):raise StepError('LOCALIZATION_MAP_REQUIRED')
        if cfg['mode']=='seed':
            pose=cfg.get('initial_pose',{})
            if any(type(pose.get(k)) not in (int,float) or not math.isfinite(pose[k]) for k in ('x_m','y_m','yaw_rad')):
                raise StepError('INITIAL_POSE_REQUIRED')
            if abs(pose['yaw_rad'])>math.pi:raise StepError('INVALID_INITIAL_YAW')
    return cfg

def angle(value):return math.atan2(math.sin(value),math.cos(value))

def covariance_std(cov):
    if len(cov)!=36 or any(not math.isfinite(v) for v in cov):raise ValueError('covariance')
    x,y,a=cov[0],cov[7],cov[35];xy,xa,ya=cov[1],cov[5],cov[11]
    if min(x,y,a)<=0 or any(abs(cov[i]-cov[j])>1e-6 for i,j in ((1,6),(5,30),(11,31))):raise ValueError('covariance')
    if min(x*y-xy*xy,x*a-xa*xa,y*a-ya*ya)<-1e-10:raise ValueError('covariance')
    if x*y*a+2*xy*xa*ya-x*ya*ya-y*xa*xa-a*xy*xy < -1e-10:raise ValueError('covariance')
    return math.sqrt((x+y+math.sqrt((x-y)**2+4*xy*xy))/2),math.sqrt(a)

class QualityGate:
    def __init__(self,cfg):self.cfg=configuration(cfg);self.reset()
    def reset(self):
        self.since=None;self.count=0;self.last_scan=None;self.previous_pose=None
        self.had_lock=False;self.last_good_at=None;self.recovering=False;self.tracking=False
        self.precise_since=None;self.precise_count=0
    def update(self,now,sample):
        c=self.cfg;reasons=[];metrics={}
        # Remember the established hypothesis while stopped for a short dropout.
        # This permits fast re-verification, never motion on stale evidence.
        recovery_window=c['stationary_recovery_sec'] if sample.get('stationary') is True else c['tracking_recovery_sec']
        if (self.had_lock and not self.tracking and self.last_good_at is not None
                and now-self.last_good_at>recovery_window):
            self.had_lock=False;self.recovering=False
            self.since=None;self.count=0;self.last_scan=None
        established=self.tracking or self.had_lock
        for key,code in (('map_verified','MAP_NOT_VERIFIED'),('amcl_active','AMCL_NOT_ACTIVE'),('tf_fresh','TF_NOT_READY')):
            if sample.get(key) is not True:reasons.append(code)
        if sample.get('body_clear') is not True:
            reasons.append('LOCALIZATION_FOOTPRINT_UNAVAILABLE' if sample.get('body_clear') is None
                           else 'LOCALIZATION_FOOTPRINT_NOT_CLEAR')
        if sample.get('amcl_tf_ready') is False:reasons.append('AMCL_TF_NOT_READY')
        pose_limit=max(c['max_pose_age_sec'],c['tracking_max_pose_age_sec']) if established else c['max_pose_age_sec']
        for key,limit in (('scan_age_sec',c['max_sensor_age_sec']),('odom_age_sec',c['max_sensor_age_sec']),('pose_age_sec',pose_limit)):
            age=sample.get(key)
            if type(age) not in (int,float) or not math.isfinite(age) or not 0<=age<=limit:reasons.append(key.upper()+'_STALE')
        try:
            xy,yaw=covariance_std(sample.get('covariance',[]));metrics.update(xy_std_m=xy,yaw_std_rad=yaw)
            if xy>c['max_xy_std_m'] or yaw>c['max_yaw_std_rad']:reasons.append('AMCL_UNCERTAIN')
        except (ValueError,TypeError):reasons.append('AMCL_COVARIANCE_INVALID')
        try:
            p,a=sample['pose'],sample['amcl_pose']
            # Compare AMCL with TF at the AMCL timestamp, not with a moving
            # robot's newer TF pose. Current pose still drives jump/body checks.
            aligned=sample.get('amcl_tf_pose',p)
            if any(not math.isfinite(p[k]) or not math.isfinite(a[k]) for k in ('x_m','y_m','yaw_rad')):raise ValueError()
            if any(not math.isfinite(aligned[k]) for k in ('x_m','y_m','yaw_rad')):raise ValueError()
            if sample.get('amcl_tf_ready') is not False and (
                    math.hypot(aligned['x_m']-a['x_m'],aligned['y_m']-a['y_m'])>c['max_tf_amcl_distance_m']
                    or abs(angle(aligned['yaw_rad']-a['yaw_rad']))>c['max_tf_amcl_yaw_rad']):
                reasons.append('TF_AMCL_DISAGREE')
            if self.previous_pose:
                old,at=self.previous_pose;dt=max(0,now-at)
                if math.hypot(p['x_m']-old['x_m'],p['y_m']-old['y_m'])>.3+.35*dt or abs(angle(p['yaw_rad']-old['yaw_rad']))>.4+.6*dt:reasons.append('POSE_JUMP')
            self.previous_pose=(dict(p),now)
        except KeyError:reasons.append('POSE_UNAVAILABLE')
        except (TypeError,ValueError):reasons.append('POSE_INVALID')
        # AMCL publishes after motion thresholds, not at every controller tick.
        # Bridge an older correction with live map TF, odom and fresh laser
        # agreement; never reuse a fixed robot pose or accept stale sensors.
        correction_held=established and sample.get('pose_age_sec',math.inf)>2.
        scan_min=min(c['min_scan_match'],c['tracking_min_scan_match']) if established else c['min_scan_match']
        for key,minimum in (('scan_match',scan_min),('known_fraction',c['min_known_fraction']),('valid_beams',c['min_valid_beams'])):
            value=sample.get(key)
            if type(value) not in (int,float) or not math.isfinite(value) or value<minimum:reasons.append(key.upper()+'_LOW')
            if type(value) in (int,float) and math.isfinite(value):metrics[key]=value
        if c['mode']=='global':
            support=sample.get('particle_support',0.)
            if not math.isfinite(support) or support<c['min_particle_support']:reasons.append('PARTICLES_NOT_CONVERGED')
            metrics['particle_support']=support if math.isfinite(support) else None
        for key in ('pose_age_sec','scan_age_sec','tf_pose_age_sec','tf_error','amcl_tf_error',
                    'scan_tf_error','raw_scan_age_sec','scan_receive_age_sec','scan_received_count',
                    'scan_queue_length','transformable_scan_count',
                    'footprint_kind','footprint_cell'):
            if key in sample:metrics[key]=sample[key]
        if sample.get('scan_tf_error') and 'scan_match' not in sample:
            reasons=[r for r in reasons if r not in ('SCAN_MATCH_LOW','KNOWN_FRACTION_LOW','VALID_BEAMS_LOW')]
            reasons.append('SCAN_TF_UNAVAILABLE')
        warnings=['AMCL_CORRECTION_HELD_WITH_LIVE_SCAN'] if correction_held and not reasons else []
        if established and 'KNOWN_FRACTION_LOW' in reasons:
            # Unknown endpoints are common at doors and beyond a saved map.
            # They cannot invalidate an established hypothesis if enough laser
            # endpoints still match actual walls. Bootstrap remains strict.
            if (sample.get('scan_match',0)>=c['min_scan_match']
                    and sample.get('valid_beams',0)*sample.get('scan_match',0)>=c['min_valid_beams']):
                reasons.remove('KNOWN_FRACTION_LOW');warnings.append('KNOWN_FRACTION_LOW')
        if (reasons and not correction_held and self.tracking and self.last_good_at is not None
                and 0<=now-self.last_good_at<=c['tracking_quality_grace_sec']
                and set(reasons)<={'SCAN_MATCH_LOW','KNOWN_FRACTION_LOW'}
                and sample.get('scan_match',0)>=.45):
            # Bounded hysteresis for scan-quality flicker only. Stale sensors,
            # TF loss, uncertain covariance and pose jumps still stop at once.
            return dict(ready=True,reason='TRACKING_SCAN_GRACE',reasons=[],warnings=reasons,
                        stable_scans=self.count,metrics=metrics)
        if reasons:
            transient={'SCAN_AGE_SEC_STALE','ODOM_AGE_SEC_STALE','POSE_AGE_SEC_STALE',
                       'SCAN_MATCH_LOW','KNOWN_FRACTION_LOW','VALID_BEAMS_LOW',
                       'TF_NOT_READY','AMCL_TF_NOT_READY','SCAN_TF_UNAVAILABLE',
                       'LOCALIZATION_FOOTPRINT_UNAVAILABLE','POSE_UNAVAILABLE'}
            # A missing transform withholds READY and wheel authorization now,
            # but does not prove that the established map hypothesis changed.
            # Keep its bounded recovery memory so fresh evidence can resume in
            # .5 s instead of repeating bootstrap until MOVE's 5 s hold expires.
            # A brief scan or scan-TF gap can coincide with a mild covariance
            # spike. Keep recovery memory while withholding READY until fresh
            # sensor and covariance evidence passes the checks above.
            scan_unavailable = 'scan_match' not in metrics and (
                'SCAN_AGE_SEC_STALE' in reasons or 'SCAN_TF_UNAVAILABLE' in reasons)
            scan_supports_pose = (metrics.get('scan_match',0)>=c['min_scan_match']
                                  and metrics.get('valid_beams',0)>=c['min_valid_beams'])
            if (sample.get('footprint_kind')=='unknown' and sample.get('tf_fresh') is True
                    and sample.get('amcl_tf_ready') is True and
                    metrics.get('scan_match',0)>=max(.75,c['min_scan_match'])
                    and scan_supports_pose):
                # Preserve the established hypothesis for re-verification only.
                # An unknown edge still withholds READY until the whole body fits.
                transient.add('LOCALIZATION_FOOTPRINT_NOT_CLEAR')
            # A moderate turn covariance spike still withholds READY. Preserve
            # the prior hypothesis only when fresh, aligned geometry supports
            # it, so sparse AMCL publication cannot restart bootstrap forever.
            strong_scan_support = (sample.get('tf_fresh') is True
                and sample.get('amcl_tf_ready') is True
                and metrics.get('scan_match',0)>=max(.75,c['min_scan_match'])
                and sample.get('known_fraction',0)>=c['min_known_fraction']
                and metrics.get('valid_beams',0)>=c['min_valid_beams']
                and set(reasons)<={'AMCL_UNCERTAIN'})
            recovery_covariance_ratio=1.5 if strong_scan_support else 1.25
            if (metrics.get('xy_std_m',math.inf)<=recovery_covariance_ratio*c['max_xy_std_m']
                    and metrics.get('yaw_std_rad',math.inf)<=recovery_covariance_ratio*c['max_yaw_std_rad']
                    and (scan_supports_pose or scan_unavailable)):
                transient.add('AMCL_UNCERTAIN')
            self.recovering=bool(self.had_lock and self.last_good_at is not None and 0<=now-self.last_good_at<=recovery_window
                                 and set(reasons)<=transient)
            if not self.recovering:self.had_lock=False
            self.tracking=False
            self.precise_since=None;self.precise_count=0
            self.since=None;self.count=0;self.last_scan=None
            return dict(ready=False,reason=reasons[0],reasons=reasons,stable_scans=0,metrics=metrics)
        # Shorter acquisition only after the independent global scan search.
        # Every scan must be distinct, current, stationary and AMCL-confirmed.
        precise=(not established and c.get('scan_bootstrap') is True and c['mode']=='global'
                 and sample.get('unique_seed') is True and sample.get('stationary') is True
                 and sample.get('amcl_tf_ready') is True and metrics['scan_match']>=.82
                 and metrics['known_fraction']>=.8 and metrics['particle_support']>=.94
                 and metrics['xy_std_m']<=.065 and metrics['yaw_std_rad']<=.09)
        if not precise:self.precise_since=None;self.precise_count=0
        if sample.get('scan_sequence')!=self.last_scan:
            self.last_scan=sample.get('scan_sequence');self.count+=1
            if self.since is None:self.since=now
            if precise:
                if self.precise_since is None:self.precise_since=now
                self.precise_count+=1
        needed_scans,needed_sec=(2,.5) if self.recovering else (c['stable_scans'],c['stable_sec'])
        if precise and self.precise_count>=needed_scans and now-self.precise_since>=1.5:
            needed_sec=min(needed_sec,1.5)
        ready=self.tracking or (self.count>=needed_scans and self.since is not None and now-self.since>=needed_sec)
        if ready:self.had_lock=True;self.last_good_at=now;self.recovering=False;self.tracking=True
        return dict(ready=ready,reason='LOCALIZED' if ready else 'VERIFYING',reasons=[],warnings=warnings,stable_scans=self.count,metrics=metrics)

class GridMatcher:
    """Checks laser hit endpoints against occupied cells; never interprets unknown as free."""
    def __init__(self,width,height,resolution,origin,cells,distance=.12):
        if width<1 or height<1 or width*height>4_000_000 or len(cells)!=width*height or resolution<=0:raise ValueError('grid')
        self.w,self.h,self.r,self.origin,self.cells=width,height,resolution,origin,cells
        # Build once per loaded map. Each scan endpoint is then an O(1) lookup,
        # rather than a Python search through hundreds of neighbouring cells.
        from .frontier_mapping import squared_distances
        self.distance_field=None
        if any(v>=65 for v in cells):
            distances=squared_distances(bytearray(v>=65 for v in cells),width,height,boundary=False)
            self.near_occupied=bytes(d*resolution*resolution<=distance*distance+1e-12 for d in distances)
            # Keep the exact field used for matching, in the same float32
            # representation as the bounded global search (at most 1.2 MB).
            if width*height<=300000:
                from array import array
                self.distance_field=array('f',distances)
        else:self.near_occupied=bytes(width*height)
    def index(self,x,y):
        ox,oy,yaw=self.origin;c,s=math.cos(yaw),math.sin(yaw);dx,dy=x-ox,y-oy
        return math.floor((c*dx+s*dy)/self.r),math.floor((-s*dx+c*dy)/self.r)
    def score(self,points):
        matched=known=0;total=len(points)
        for x,y in points:
            u,v=self.index(x,y)
            if not 0<=u<self.w or not 0<=v<self.h:continue
            if self.cells[v*self.w+u]>=0:known+=1
            if self.near_occupied[v*self.w+u]:matched+=1
        return dict(scan_match=matched/total if total else 0.,known_fraction=known/total if total else 0.,valid_beams=total)


def bootstrap_verdict(status,initialized,ever_ready,elapsed,timeout,error):
    """Timeout requests operator help; later fresh, converged evidence can still pass."""
    if not initialized:return {**status,'ready':False,'reason':error}
    if not status['ready'] and not ever_ready and elapsed>timeout:
        return {**status,'ready':False,'reason':'BOOTSTRAP_TIMEOUT_NEEDS_INITIAL_POSE'}
    return status

def particle_support(particles,pose):
    """Weighted support near the reported hypothesis; multiple global hypotheses are not ready."""
    if len(particles)<50:return 0.
    total=near=0.
    for x,y,a,weight in particles:
        if not all(math.isfinite(v) for v in (x,y,a,weight)) or weight<0:return 0.
        total+=weight
        if math.hypot(x-pose['x_m'],y-pose['y_m'])<=.5 and abs(angle(a-pose['yaw_rad']))<=.5:near+=weight
    return near/total if total>0 else 0.

def guarded_pose(status,received_age,ros_now,map_id,asset_hash,frame_id='map'):
    empty={'value':None,'age_sec':None,'fresh':False}
    try:
        if not 0<=received_age<=.75 or status.get('ready') is not True:return empty
        if status['map_id']!=map_id or status['map_asset_hash']!=asset_hash or status['frame_id']!=frame_id:return empty
        if not 0<=ros_now-status['observed_at_sec']<=1.:return empty
        p=status['pose']
        if any(type(p[k]) not in (int,float) or not math.isfinite(p[k]) for k in ('x_m','y_m','yaw_rad')):return empty
        age=status['pose_age_sec']+received_age
        if not 0<=age<=1.:return empty
        return dict(value=dict(map_id=map_id,**{k:p[k] for k in ('x_m','y_m','yaw_rad')}),age_sec=age,fresh=True)
    except (KeyError,TypeError,ValueError):return empty


def tracking_pose(status, received_age, ros_now, map_id, asset_hash, frame_id, live_tf):
    """Use current map->base TF after AMCL lock; require recent quality evidence.

    AMCL does not need to publish a new pose at every MOVE control tick. The
    localization node still evaluates scans, odometry, covariance and map
    identity, while current TF carries odometry between AMCL corrections.
    """
    empty={'value':None,'age_sec':None,'fresh':False}
    try:
        if status.get('ready') is not True or not 0<=received_age<=1.25:
            return empty
        if (status['map_id']!=map_id or status['map_asset_hash']!=asset_hash
                or status['frame_id']!=frame_id):
            return empty
        if not -.5<=ros_now-status['observed_at_sec']<=1.5:
            return empty
        if live_tf.get('fresh') is not True or not 0<=live_tf['age_sec']<=1.:
            return empty
        pose=live_tf['value']
        if pose['map_id']!=map_id or any(
                type(pose[key]) not in (int,float) or not math.isfinite(pose[key])
                for key in ('x_m','y_m','yaw_rad')):
            return empty
        return {'value':dict(pose),'age_sec':live_tf['age_sec'],'fresh':True}
    except (KeyError,TypeError,ValueError):
        return empty
