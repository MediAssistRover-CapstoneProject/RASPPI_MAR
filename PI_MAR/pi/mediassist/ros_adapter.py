"""ROS2 Humble adapter for the inspected MentorPi source. Commissioning required."""
import asyncio
import json
import math
import threading
import time
from datetime import datetime, timezone
from .contracts import StepError, parse_timestamp
from .store import utcnow
from .adapters import validate_remote_result
from .cargo_recovery import CargoRecovery

# A successful Nav2 action is followed by a measurement on the current map.
POST_ALIGNMENT_POSITION_TOLERANCE_M=.10
FINAL_YAW_TOLERANCE_RAD=.10
PLANNER_NO_ROUTE_TOPIC = '/mediassist/navigation/planner_no_route'
POSE_RESEED_REQUIRED = 'POSE_RESEED_REQUIRED'


def planner_goal_key(goal):
    stamp = goal.header.stamp
    pose = goal.pose
    return (goal.header.frame_id, stamp.sec, stamp.nanosec, pose.position.x, pose.position.y,
            pose.orientation.z, pose.orientation.w)


class RosAdapter(CargoRecovery):
    simulated = False

    def __init__(self, config, remote):
        import rclpy
        from rclpy.node import Node
        from rclpy.action import ActionClient
        from rclpy.qos import qos_profile_sensor_data
        from nav2_msgs.action import NavigateToPose, ComputePathToPose, Spin
        from nav2_msgs.msg import Costmap
        from nav_msgs.msg import Odometry, Path
        from sensor_msgs.msg import Range, LaserScan
        from geometry_msgs.msg import PoseStamped, Twist
        from std_msgs.msg import UInt16, String
        from ros_robot_controller_msgs.msg import SetPWMServoState
        from rcl_interfaces.srv import GetParameters
        from lifecycle_msgs.srv import GetState
        from std_srvs.srv import Trigger
        from tf2_ros import Buffer, TransformListener
        self.rclpy, self.cfg, self.remote = rclpy, config, remote
        from .configuration import validate_config
        validate_config(config)
        from .navigation_setup import native_turn_authority
        self.native_turn_checked=native_turn_authority(getattr(self,'worker',{}).get('navigation_runtime',{}),config)
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node("mediassist_runtime")
        if self.native_turn_checked:
            self.node.get_logger().info("NATIVE_TURN_CHECK_OWNER local_static_map=True legacy_prediction=False")
        from .navigation_zones import NavigationZones
        self.zones=NavigationZones(self.node,config['ros']['map_frame'],config['motion']['lidar_braking']['footprint']) if config['motion'].get('lidar_braking') else None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        self.nav = ActionClient(self.node, NavigateToPose, config["ros"]["navigate_action"])
        self.planner = ActionClient(self.node, ComputePathToPose, config["ros"]["compute_path_action"])
        self.spin = ActionClient(self.node, Spin, '/spin')
        from .nav2_startup import NODES
        self.nav2_states={name:self.node.create_client(GetState,'/'+name+'/get_state') for name in NODES}
        self.nav2_state_request=GetState.Request
        self.nav2_manager_active=self.node.create_client(Trigger,'/lifecycle_manager_navigation/is_active')
        self.nav2_manager_request=Trigger.Request
        self.plan_goal, self.motion_uncertain, self.event_sink = None, False, None
        self.motion_uncertainty_reasons = set()
        self.pending_motion_goals = set()
        self.map_client = self.node.create_client(GetParameters, "/map_server/get_parameters")
        self.pwm = self.node.create_publisher(SetPWMServoState, config["ros"]["pwm"], 10)
        self.lease = self.node.create_publisher(String, config["ros"]["lease"], 10)
        self.lock = threading.Lock()
        self.planner_notice = None
        self.planner_request = None
        self.node.create_subscription(PoseStamped, PLANNER_NO_ROUTE_TOPIC, self._planner_no_route, 10)
        self.local_alignment_costmap = None
        self.resume_global_costmap = None
        self.patrol_pause = None
        geometry=getattr(self,'worker',{}).get('navigation_runtime',{}).get('geometry',{})
        if geometry.get('profile')=='cargo' or getattr(self,'localization_required',False):
            self.node.create_subscription(Costmap, '/local_costmap/costmap_raw', self._cache_local_alignment_costmap, 1)
        if getattr(self,'localization_required',False):
            self.node.create_subscription(Costmap, '/global_costmap/costmap_raw',
                                          lambda msg: setattr(self, 'resume_global_costmap', msg), 1)
        self.samples, self.goal, self.lease_speed, self.goal_feedback = {}, None, None, None
        from .battery import BatteryEstimator
        self.battery = BatteryEstimator(config.get('battery'))
        self.battery_telemetry_enabled = False
        self.latest_navigation_path=None
        self.navigation_guidance_path = None
        self.navigation_guidance_tracking = False
        def navigation_path(message):
            with self.lock:
                self.latest_navigation_path=(message,time.monotonic())
        self.node.create_subscription(Path,'/plan',navigation_path,1)
        if self.native_turn_checked:
            self.node.create_subscription(String,'/mediassist/navigation/blockage',
                                          self._controller_blockage_sample,1)
        self.nav_velocity_sample=None
        self.odom_twist_sample=None
        self.navigation_velocity_output=self.node.create_publisher(Twist,config['ros']['raw_cmd_vel'],1)
        from nav2_msgs.msg import SpeedLimit
        self.navigation_speed_output=self.node.create_publisher(SpeedLimit,'/mediassist/navigation_speed_limit',10)
        def nav_velocity(msg):
            with self.lock:self.nav_velocity_sample=((float(msg.linear.x),float(msg.linear.y),float(msg.angular.z)),time.monotonic())
        self.node.create_subscription(Twist,'/mediassist/nav2_cmd_vel',nav_velocity,1)
        for side in ("left", "right"):
            self.node.create_subscription(Range, config["ros"][side + "_range"], lambda m, s=side: self._sample(s, float(m.range)), qos_profile_sensor_data)
        self.node.create_subscription(UInt16, config["ros"]["battery"], lambda m: self._sample("battery", int(m.data)), qos_profile_sensor_data)
        self.node.create_subscription(LaserScan, config["ros"]["scan"], self._scan_sample, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, config["ros"]["odom"], self._odometry_sample, qos_profile_sensor_data)
        self.node.create_subscription(String, "/mediassist/safety_state", lambda m: self._sample("gate", m.data), 10)
        if getattr(self,'localization_required',False):
            self.node.create_subscription(String,"/mediassist/localization/status",self._localization_status,10)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        from rclpy.executors import ExternalShutdownException
        try:
            self.rclpy.spin(self.node)
        except ExternalShutdownException:
            pass
        except Exception:
            import logging
            self.mark_motion_uncertain('ROS_EXECUTOR_LOST')
            logging.exception("ROS executor stopped unexpectedly")

    def _sample(self, key, value):
        if key == 'battery' and getattr(self, 'battery', None) is not None:
            self.battery.update(value)
        with self.lock: self.samples[key] = (value, time.monotonic())

    def _scan_sample(self,msg):
        with self.lock:
            now=time.monotonic()
            self.samples['scan']=(bool(msg.ranges),now)
            self.scan_message_sample=(msg,now)

    def _odometry_sample(self,msg):
        t=msg.twist.twist;now=time.monotonic()
        with self.lock:
            self.samples['odom_speed']=(max(abs(t.linear.x),abs(t.linear.y),abs(t.angular.z)),now)
            # Local diagnostics only: do not change the MQTT telemetry contract.
            self.odom_twist_sample=((float(t.linear.x),float(t.linear.y),float(t.angular.z)),now)
            p=msg.pose.pose.position
            q=msg.pose.pose.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            self.odom_pose_sample=((float(p.x),float(p.y),yaw),now)

    def clear_navigation_velocity(self):
        with self.lock:self.nav_velocity_sample=None
        self.navigation_resume_ramp=None

    def navigation_velocity(self):
        with self.lock:sample=self.nav_velocity_sample
        if not sample or time.monotonic()-sample[1]>.25 or not all(math.isfinite(x) for x in sample[0]):return (0.,0.,0.),False
        return sample[0],True

    def publish_navigation_velocity(self,speed,rotation_only=False,state=None):
        from geometry_msgs.msg import Twist
        # Reuse the current loop's snapshot for quality and zone policy. Never
        # retain this state between ticks; legacy callers still sample on entry.
        if state is None and (getattr(self,'localization_required',False) or getattr(self,'zones',None) is not None):
            state=self.telemetry()
        if getattr(self,'localization_required',False):
            quality=state.get('localization',{})
            if quality.get('reason')==POSE_RESEED_REQUIRED:
                self.hold_navigation_velocity()
                return False
            if quality.get('ready') is True and quality.get('reason')=='TRACKING_SCAN_GRACE':
                # A brief, bounded quality dip slows the same Nav2 goal before
                # holding it. Do not reset AMCL or race ahead at full speed.
                speed=min(speed,.15)
        runtime=getattr(self,'worker',{}).get('navigation_runtime',{})
        pursuit=runtime.get('controller')=='REGULATED_PURSUIT'
        holonomic=(runtime.get('controller')=='HOLONOMIC_DWB'
                   and self.cfg['motion'].get('allow_strafe') is True)
        if holonomic:
            motion=self.cfg['motion']
            reverse_cap=min(motion.get('max_reverse_speed_mps',0.),
                            (motion.get('lidar_braking') or {}).get('max_reverse_mps',.10))
        (x,y,z),fresh=self.navigation_velocity();msg=Twist()
        requested_input=(x,y,z)
        limit=min(self.cfg['motion']['max_angular_speed_rps'],
                  getattr(self,'move_angular_cap',math.inf))
        if fresh:
            if not holonomic or rotation_only:y=0.
            if holonomic and rotation_only:x=0.
            if getattr(self,'zones',None) is not None:
                requested_speed=speed
                zone_pose=state.get('map_pose')
                if hasattr(self,'navigation_speed_output') and hasattr(self.zones,'speed_cap'):
                    controller_limit=self.zones.speed_cap(zone_pose,speed,(x,y,z))
                    if controller_limit>0:self.navigation_speed_limit(controller_limit)
                speed=(self.zones.directional_cap(zone_pose,speed,(x,y,z))
                    if hasattr(self.zones,'directional_cap') else self.zones.cap(zone_pose,speed))
                if speed<=0:z=0.
                self.last_zone_policy={'requested_speed_mps':requested_speed,'effective_speed_cap_mps':speed,
                    'zone_count':len(self.zones.zones),'profile_hash':getattr(self,'navigation_profile_hash',None)}
            # The norm, not each component, is capped for diagonal Mecanum travel.
            if x<0.:
                forward_only=runtime.get('forward_only',False)
                reverse_allowed=not forward_only and self.cfg['motion'].get('allow_reverse') is True
                if not reverse_allowed:x=0.
                elif not holonomic:x=max(x,-self.cfg['motion'].get('max_reverse_speed_mps',0.))
            if self.cfg['motion'].get('allow_strafe') is not True:y=0.
            scale=min(1.,min(speed,self.cfg['max_speed_mps'])/max(math.hypot(x,y),1e-9))
            if holonomic:
                scale=min(scale,limit/max(abs(z),1e-9))
                if x<0.:scale=min(scale,reverse_cap/(-x))
            elif pursuit and abs(x)>.01 and not rotation_only:
                scale=min(scale,limit/max(abs(z),1e-9))
            msg.linear.x=x*scale;msg.linear.y=y*scale
            # Keep the entire DWB trajectory, including reverse and lateral
            # direction, when a hardware/job/zone ceiling is lower than Nav2's.
            # RPP retains its existing forward-arc scaling.
            turn=z*scale if holonomic or pursuit and abs(x)>.01 and not rotation_only else z
            msg.angular.z=max(-limit,min(turn,limit))
            ramp=getattr(self,'navigation_resume_ramp',None)
            if ramp is not None:
                requested=(msg.linear.x,msg.linear.y,msg.angular.z)
                resumed=ramp.update(requested,time.monotonic())
                if pursuit or rotation_only or holonomic:
                    # Nav2 already regulates braking and curvature. A resume-only
                    # ramp must never retain a faster old command near a goal or
                    # independently lag yaw and translation through a corner.
                    axis=max(range(2),key=lambda i:abs(requested[i])) if (
                        math.hypot(*requested[:2])>.01 and not rotation_only) else 2
                    want,limited=requested[axis],resumed[axis]
                    factor=min(1.,abs(limited/want)) if abs(want)>1e-9 and want*limited>0 else 0.
                    msg.linear.x,msg.linear.y,msg.angular.z=(v*factor for v in requested)
                else:msg.linear.x,msg.linear.y,msg.angular.z=resumed
                if all(abs(a-b)<.001 for a,b in zip(requested,resumed)):
                    self.navigation_resume_ramp=None
        elif getattr(self,'navigation_resume_ramp',None) is not None:self.navigation_resume_ramp.reset()
        from .safety import navigation_yaw
        # DWB/smoother can ask for a turn below the motor gate's 0.1 rad/s
        # deadband. Keep its direction and let the downstream gate veto an
        # obstructed turn; otherwise Nav2 can wait forever at a valid path.
        # Apply the zone cap again after smoothing, scaling yaw with any final
        # translation clamp. A ramp cannot reintroduce motion in a blocked zone.
        if speed<=0:msg.linear.x=msg.linear.y=msg.angular.z=0.
        elif pursuit and not rotation_only and abs(msg.linear.x)>speed:
            ratio=speed/abs(msg.linear.x);msg.linear.x*=ratio;msg.angular.z*=ratio
        # Preserve RPP's curvature during translation. Wheels already turn;
        # small yaw is a steering correction, not a tiny stationary motor drive.
        # Only a deliberate in-place turn needs the minimum turn command.
        translating=math.hypot(msg.linear.x,msg.linear.y)
        if not ((pursuit and translating>.01 or holonomic and translating>1.e-9)
                and not rotation_only):
            msg.angular.z=navigation_yaw(msg.angular.z)
        if not holonomic or rotation_only:msg.linear.y=0.
        if rotation_only:msg.linear.x=0.
        # A resume ramp may retain a previous higher output while decelerating.
        # A zone cap must also bound the final command after that ramp.
        if holonomic:
            reverse_allowed=(not runtime.get('forward_only',False)
                             and self.cfg['motion'].get('allow_reverse') is True)
            if msg.linear.x<0. and not reverse_allowed:msg.linear.x=0.
            ceiling=max(0.,min(speed,self.cfg['max_speed_mps']))
            scale=min(1.,ceiling/max(math.hypot(msg.linear.x,msg.linear.y),1e-9),
                      limit/max(abs(msg.angular.z),1e-9))
            if msg.linear.x<0.:
                scale=min(scale,reverse_cap/(-msg.linear.x))
            msg.linear.x*=scale;msg.linear.y*=scale;msg.angular.z*=scale
        else:
            lower=0. if runtime.get('forward_only',False) else -speed
            msg.linear.x=max(lower,min(msg.linear.x,speed))
            msg.angular.z=max(-limit,min(msg.angular.z,limit))
        if (not rotation_only and not getattr(self,'native_turn_checked',False)
                and runtime.get('geometry',{}).get('profile')=='cargo'
                and math.hypot(msg.linear.x,msg.linear.y)<=.01 and msg.angular.z):
            pose=(state or {}).get('map_pose',{})
            if pose.get('fresh') and not self._cargo_map_allows_turn(pose['value'],msg.angular.z):
                self.node.get_logger().warning('CARGO_TURN_BLOCKED_BY_MAP; stop and select another approach')
                raise StepError('NAV_GATE_BLOCKED')
        self.navigation_velocity_output.publish(msg)
        self.last_navigation_output=(msg.linear.x,msg.linear.y,msg.angular.z)
        self.last_navigation_input=requested_input
        self.last_navigation_publish_at=time.monotonic()
        return fresh

    def navigation_speed_limit(self,speed):
        from nav2_msgs.msg import SpeedLimit
        if type(speed) not in (int,float) or not math.isfinite(speed) or not 0<speed<=self.cfg['max_speed_mps']:
            raise StepError('SPEED_POLICY_EXCEEDED')
        previous=getattr(self,'last_navigation_speed_limit',None);now=time.monotonic()
        if previous and abs(previous[0]-speed)<.001 and now-previous[1]<1.:return
        msg=SpeedLimit();msg.header.stamp=self.node.get_clock().now().to_msg()
        msg.percentage=False;msg.speed_limit=float(speed)
        self.navigation_speed_output.publish(msg)
        self.last_navigation_speed_limit=(speed,now)

    def hold_navigation_velocity(self):
        from geometry_msgs.msg import Twist
        self.navigation_velocity_output.publish(Twist())
        self.clear_navigation_velocity();self.lease_message(False)
        from .mapping_control import HolonomicRamp
        self.navigation_resume_ramp=HolonomicRamp()

    def begin_fall_motion_hold(self, observation_id):
        released = asyncio.Event()
        self.fall_motion_hold = (observation_id, released)
        try:
            self.hold_navigation_velocity()
        except Exception:
            self.end_fall_motion_hold(observation_id)
            raise

    def end_fall_motion_hold(self, observation_id):
        hold = getattr(self, 'fall_motion_hold', None)
        if hold is not None and hold[0] == observation_id:
            self.fall_motion_hold = None
            hold[1].set()

    def _cache_local_alignment_costmap(self, msg):
        self.local_alignment_costmap = msg

    def _localization_status(self,msg):
        try:
            if len(msg.data)>16384:return
            status=json.loads(msg.data)
            if not isinstance(status,dict):return
            with self.lock:
                self.samples['localization_status']=(status,time.monotonic())
                context=getattr(self,'active_navigation_context',None)
                observed=status.get('observed_at_sec')
                revision=status.get('initialization_revision')
                reasons=status.get('reasons')
                if (getattr(self,'localization_required',False) and isinstance(context,dict)
                        and type(revision) is int and revision>0 and revision==context.get('initialization_revision')
                        and all(status.get(k)==context.get(k) for k in ('session_id','map_id','map_asset_hash'))
                        and status.get('ready') is False
                        and (status.get('reason')=='POSE_JUMP' or isinstance(reasons,list) and 'POSE_JUMP' in reasons)
                        and type(observed) in (int,float)
                        and -.5<=self.node.get_clock().now().nanoseconds/1e9-observed<=1.5):
                    self.pose_reseed_revision=revision
        except (ValueError,TypeError):pass

    def _controller_blockage_sample(self,msg):
        if len(msg.data)>1024:return
        try:
            value=json.loads(msg.data)
            if (not isinstance(value,dict) or value.get('phase') not in
                    ('PREDICTED_SWEEP','CURRENT_LOCAL_FOOTPRINT','PIVOT_SWEEP','PIVOT_BRAKING_SWEEP')):
                return
            frame=value.get('frameId')
            if not isinstance(frame,str) or not frame or len(frame)>80:return
            pose={name:value.get(name) for name in ('xM','yM','yawRad')}
            if any(type(v) not in (int,float) or not math.isfinite(v) for v in pose.values()):return
            report={'phase':value['phase'],'frameId':frame,'controllerPose':pose}
            cell=value.get('costCell');cost=value.get('cellCost')
            if (isinstance(cell,list) and len(cell)==2 and all(type(v) is int and 0<=v<100000 for v in cell)
                    and type(cost) is int and 254<=cost<=255):
                report.update(costCell=cell,cellCost=cost)
            self._sample('controller_blockage',report)
        except (ValueError,TypeError,OverflowError):
            return

    def navigation_stop_diagnostic(self,state,started=None):
        now=time.monotonic()
        with self.lock:
            quality=self.samples.get('localization_status')
            blockage=self.samples.get('controller_blockage')
        report={'rawMapTfFresh':getattr(self,'raw_map_tf_fresh',None),
                'mapPoseFresh':state.get('map_pose',{}).get('fresh') is True}
        scan_age=state.get('scan',{}).get('age_sec')
        if type(scan_age) in (float,int) and math.isfinite(scan_age):
            report['scanAgeSec']=round(scan_age,3)
        if quality and 0<=now-quality[1]<=1.25:
            status=quality[0]
            report['localizationReason']=str(status.get('reason','UNKNOWN'))[:80]
            metrics=status.get('metrics',{})
            kind=metrics.get('footprint_kind') if isinstance(metrics,dict) else None
            if kind in ('occupied','unknown','boundary','clear'):
                report['mapFootprintKind']=kind
                cell=metrics.get('footprint_cell')
                if isinstance(cell,list) and len(cell)==2 and all(type(v) is int for v in cell):
                    report['mapFootprintCell']=cell
        if started is not None and blockage and started<=blockage[1]<=now and now-blockage[1]<=1.5:
            report.update(blockage[0])
        return report

    def telemetry(self):
        with self.lock:
            snapshot = dict(self.samples)
            reseed_revision = getattr(self,'pose_reseed_revision',None)
        snapshot.pop('controller_blockage',None)
        now = time.monotonic()
        data = {key: {"value": v if not isinstance(v, float) or math.isfinite(v) else None,
                      "age_sec": max(0, now - at)} for key, (v, at) in snapshot.items()}
        if getattr(self, 'battery_telemetry_enabled', False) and getattr(self, 'battery', None) is not None:
            battery = self.battery.snapshot()
            if battery is not None:
                data['battery'] = battery
        # Localization diagnostics stay on the local ROS topic/file.
        localization=data.pop('localization_status',None)
        try:
            from rclpy.time import Time
            transform = self.tf_buffer.lookup_transform(self.cfg["ros"]["map_frame"], self.cfg["ros"]["base_frame"], Time())
            t, q = transform.transform.translation, transform.transform.rotation
            age = (self.node.get_clock().now().nanoseconds - Time.from_msg(transform.header.stamp).nanoseconds) / 1e9
            reason = 'FUTURE_STAMP' if age < 0 else 'STALE_STAMP' if age > 1. else 'READY'
            self.raw_map_tf_diagnostic = {'reason': reason, 'age_sec': round(age, 4)}
            data["map_pose"] = {"value": {"map_id": self.cfg["map_id"], "x_m": t.x, "y_m": t.y,
                                          "yaw_rad": math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))},
                                "age_sec": max(0.0, age), "fresh": 0 <= age <= 1.0}
        except Exception as error:
            self.raw_map_tf_diagnostic = {'reason': type(error).__name__}
            data["map_pose"] = {"value": None, "age_sec": None, "fresh": False}
        self.raw_map_tf_fresh=data["map_pose"]["fresh"]
        if getattr(self,'localization_required',False):
            from .localization import tracking_pose
            data['map_pose']=tracking_pose(localization['value'] if localization else {},
                localization['age_sec'] if localization else math.inf,self.node.get_clock().now().nanoseconds/1e9,
                self.cfg['map_id'],self.cfg['map_asset_sha256'],self.cfg['ros']['map_frame'],data['map_pose'])
            context=getattr(self,'worker',{}).get('navigation_session')
            if context:
                from .navigation_session import expired
                status=localization['value'] if localization else {}
                valid=(not expired(context) and status.get('session_id')==context['session_id'])
                data['localization']={'ready':bool(valid and status.get('ready') is True),
                    'reason':str(status.get('reason','LOCALIZATION_STATUS_MISSING'))[:100] if valid else 'NAVIGATION_SESSION_EXPIRED_OR_CHANGED',
                    'session_id':context['session_id'],'map_id':self.cfg['map_id'],'map_asset_hash':self.cfg['map_asset_sha256'],
                    'initialization_revision':status.get('initialization_revision',0),'age_sec':localization['age_sec'] if localization else 999.}
                if valid and self.worker.get('localization',{}).get('publish_metrics') is True:
                    data['localization']['scan_bootstrap']=self.worker['localization'].get('scan_bootstrap') is True
                    metrics=status.get('metrics',{})
                    if isinstance(metrics,dict):
                        for name in ('scan_match','xy_std_m','yaw_std_rad','verification_sec'):
                            v=status.get(name) if name=='verification_sec' else metrics.get(name)
                            if type(v) in (float,int) and math.isfinite(v) and v>=0:
                                data['localization'][name]=round(v,4)
                if valid and data['map_pose']['fresh']:
                    data['map_pose']['value'].update(navigation_session_id=context['session_id'],initialization_revision=status.get('initialization_revision',0))
                else:data['map_pose']={'value':None,'fresh':False,'age_sec':None}
                if valid and reseed_revision is not None:
                    quality=data['localization']
                    verified=False
                    if (type(quality['initialization_revision']) is int
                            and quality['initialization_revision']>reseed_revision
                            and (status.get('mode')=='seed' or (status.get('mode')=='global'
                            and status.get('scan_verified') is True
                            and self.worker.get('localization',{}).get('scan_bootstrap') is True))
                            and quality['reason']=='LOCALIZED' and data['map_pose']['fresh']):
                        with self.lock:
                            if (self.pose_reseed_revision==reseed_revision
                                    and self.samples.get('localization_status', (None,))[0] is status):
                                self.pose_reseed_revision=None
                                verified=True
                    if not verified:
                        quality.update(ready=False,reason=POSE_RESEED_REQUIRED)
                        data['map_pose']={'value':None,'fresh':False,'age_sec':None}
        return data

    def require_navigation_reseed_if_jumped(self,state,code):
        if state.get('localization',{}).get('reason')==POSE_RESEED_REQUIRED:
            self.hold_navigation_velocity()
            raise StepError(code,details={'causeCode':POSE_RESEED_REQUIRED})

    def check_capabilities(self, wf):
        if wf["code"] not in self.cfg["allowed_workflows"]: raise StepError("WORKFLOW_NOT_COMMISSIONED")
        missing = set(wf["required_capabilities"]) - set(self.cfg["capabilities"])
        if missing: raise StepError("CAPABILITY_MISSING", ",".join(sorted(missing)))
        if "nav2" in wf["required_capabilities"]:
            if not all(self.cfg["motion"][x] for x in ("commissioned", "cart_footprint_validated", "watchdog_validated")):
                raise StepError("MOTION_NOT_COMMISSIONED")
        if "cargo_lock" in wf["required_capabilities"] and not self.cfg["servo"]["commissioned"]:
            raise StepError("SERVO_NOT_COMMISSIONED")

    async def future(self, future, timeout=5):
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > deadline: raise StepError("ROS_RESPONSE_TIMEOUT")
            await asyncio.sleep(0.02)
        return future.result()

    def lease_message(self, enabled, speed=0.0, *, mapping_escape_velocity=None):
        from std_msgs.msg import String
        if not self.rclpy.ok(context=self.node.context):
            if enabled:
                raise StepError("ROS_CONTEXT_UNAVAILABLE")
            return False
        enabled = enabled and getattr(self, 'fall_motion_hold', None) is None
        if enabled:
            # A manual or foreground drive can legitimately change the pose.
            self.patrol_pause = None
        payload={"enabled": enabled, "max_speed_mps": speed if enabled else 0.0}
        if enabled and mapping_escape_velocity is not None:
            payload["mapping_escape_velocity"]=mapping_escape_velocity
        self.lease.publish(String(data=json.dumps(payload)))
        return True

    def mark_motion_uncertain(self, reason):
        with self.lock:
            self.motion_uncertain = True
            self.motion_uncertainty_reasons.add(reason)

    def _defer_motion_cancel(self, future):
        # Acceptance can arrive after the coroutine was cancelled. Keep its
        # identity until stop observes rejection or a terminal physical action.
        self.mark_motion_uncertain('MOTION_ACCEPTANCE_PENDING')
        with self.lock:self.pending_motion_goals.add(future)
        future.add_done_callback(self._late_cancel)

    async def _stop_motion_goal(self, handle):
        if handle is None or not handle.accepted:return
        result = handle.get_result_async()
        if not result.done():await self.future(handle.cancel_goal_async(), timeout=2)
        terminal = await self.future(result, timeout=3)
        if terminal.status not in (4, 5, 6):raise StepError('ACTION_NOT_TERMINAL')

    def _confirm_motion_stopped(self):
        # Only the worker's fresh stationary-odometry check may clear a
        # transient stop fault. Executor/mapping faults require reconciliation.
        with self.lock:
            if self.pending_motion_goals or self.goal is not None:return False
            reasons=self.motion_uncertainty_reasons
            if self.motion_uncertain and not reasons:return False
            reasons.difference_update(('ACTION_STOP_PENDING','ODOMETRY_STOP_PENDING','MOTION_ACCEPTANCE_PENDING'))
            self.motion_uncertain=bool(reasons)
            return not self.motion_uncertain

    async def stop(self):
        self.lease_speed = None
        if hasattr(self,'navigation_velocity_output'):
            from geometry_msgs.msg import Twist
            self.navigation_velocity_output.publish(Twist());self.clear_navigation_velocity()
        if not self.lease_message(False):
            self.mark_motion_uncertain('ROS_CONTEXT_UNAVAILABLE')
            return False
        # ComputePathToPose cannot actuate wheels. Cancel it without treating
        # delayed planner cleanup as an unresolved NavigateToPose/Spin action.
        plan=self.plan_goal;self.plan_goal=None
        if plan is not None and plan.accepted:
            try:
                if not plan.get_result_async().done():plan.cancel_goal_async()
            except Exception as exc:
                self.node.get_logger().warning('PLANNER_CANCEL_PENDING code='+str(getattr(exc,'code',type(exc).__name__)))
        confirmed = True
        handle=self.goal
        try:
            await self._stop_motion_goal(handle)
            self.goal=None
        except Exception as exc:
            self.node.get_logger().warning('STOP_CONFIRMATION_PENDING action=goal code='+str(getattr(exc,'code',type(exc).__name__)))
            confirmed=False
        with self.lock:pending=tuple(self.pending_motion_goals)
        for future in pending:
            if not future.done():
                confirmed=False
                continue
            try:
                await self._stop_motion_goal(future.result())
                with self.lock:self.pending_motion_goals.discard(future)
            except Exception as exc:
                self.node.get_logger().warning('STOP_CONFIRMATION_PENDING action=late_motion code='+str(getattr(exc,'code',type(exc).__name__)))
                confirmed=False
        if not confirmed:self.mark_motion_uncertain('ACTION_STOP_PENDING')
        return confirmed

    def _late_cancel(self, future):
        try:
            handle = future.result()
            if handle.accepted: handle.cancel_goal_async()
        except Exception:
            pass
        # _defer_motion_cancel retains the future; a later stop must observe
        # its terminal result and stationary odometry before clearing the fault.

    def _late_plan_cancel(self, future):
        try:
            handle=future.result()
            if handle.accepted:handle.cancel_goal_async()
        except Exception as exc:
            self.node.get_logger().warning('PLANNER_CANCEL_PENDING code='+str(getattr(exc,'code',type(exc).__name__)))

    def _planner_no_route(self, message):
        key = planner_goal_key(message)
        with self.lock:
            if self.planner_request == key:
                self.planner_notice = key

    def _send_plan(self, goal, track_route_failure):
        if hasattr(self, 'planner_request'):
            with self.lock:
                self.planner_request = planner_goal_key(goal.goal) if track_route_failure else None
                self.planner_notice = None
        return self.planner.send_goal_async(goal)

    async def _confirmed_planner_no_route(self):
        if getattr(self, 'planner_request', None) is None:
            return False
        # The action result and the diagnostic travel on different ROS topics.
        deadline = time.monotonic() + .15
        while True:
            with self.lock:
                if self.planner_notice == self.planner_request:
                    return True
            if time.monotonic() >= deadline:
                return False
            await asyncio.sleep(.01)

    async def _check_map(self, map_id):
        from rcl_interfaces.srv import GetParameters
        from .map_tools import map_fingerprint
        if map_id != self.cfg["map_id"] or not self.cfg["map_asset_sha256"]:
            raise StepError("MAP_NOT_COMMISSIONED")
        if not self.map_client.service_is_ready(): raise StepError("MAP_SERVER_UNAVAILABLE")
        key=(map_id,self.cfg['map_asset_sha256'])
        verified=getattr(self,'_map_verified',None)
        # The immutable map/session is already checked by local localization.
        # Avoid repeating a ROS parameter RPC + file hash for every short leg.
        if verified and verified[0]==key and time.monotonic()-verified[1]<5.:return
        request = GetParameters.Request(names=["yaml_filename"])
        response = await self.future(self.map_client.call_async(request))
        if not response.values or map_fingerprint(response.values[0].string_value) != self.cfg["map_asset_sha256"]:
            self._map_verified=None
            raise StepError("MAP_ASSET_MISMATCH")
        self._map_verified=(key,time.monotonic())

    def _check_graph(self):
        from .velocity_graph import check_velocity_graph
        now=time.monotonic()
        if now-getattr(self,'last_graph_verified_at',-math.inf)<.5:return
        try:check_velocity_graph(self.node, self.cfg['ros'])
        except StepError as exc:
            if hasattr(self,'node'):self.node.get_logger().error('VELOCITY_GRAPH_NOT_READY '+str(exc))
            raise
        self.last_graph_verified_at=now

    async def _prerequisites(self, p):
        if self.motion_uncertain: raise StepError("GOAL_STOP_UNCONFIRMED")
        if not all(self.cfg["motion"][k] for k in ("commissioned", "cart_footprint_validated", "watchdog_validated")):
            raise StepError("MOTION_NOT_COMMISSIONED")
        if p["max_speed_mps"] > self.cfg["max_speed_mps"]: raise StepError("SPEED_POLICY_EXCEEDED")
        self._check_graph()
        await self._check_map(p["map_id"])
        # Never start a goal on a stale pose. Give an already accepted operation
        # a bounded opportunity to recover a delayed sample without blocking MQTT.
        deadline=time.monotonic()+2.
        while True:
            state=self.telemetry()
            ready=self._navigation_context(allow_localization_pause=True,state=state)
            if not self.health(state)["sensors_ready"]: raise StepError("SENSORS_NOT_READY")
            if ready and state["map_pose"]["fresh"]:break
            self.hold_navigation_velocity()
            if time.monotonic()>=deadline:
                raise StepError("LOCALIZATION_NOT_READY" if getattr(self,'localization_required',False) else "MAP_TF_NOT_READY")
            await asyncio.sleep(.05)
        self._navigation_context(state=state)

    def navigation_diagnostic(self,state,phase):
        """One sample/sec, so missing progress can be located without a motor test."""
        now=time.monotonic()
        if now-getattr(self,'_nav_diagnostic_at',-math.inf)<1.:return
        self._nav_diagnostic_at=now
        import logging
        velocity,fresh=self.navigation_velocity()
        gate=state.get('gate',{}).get('value',{})
        if isinstance(gate,str):
            try:gate=json.loads(gate)
            except (ValueError,TypeError):gate={}
        if not isinstance(gate,dict):gate={}
        logging.info('NAV_MOTION %s',json.dumps(dict(phase=phase,nav_velocity=velocity,
            nav_fresh=fresh,output=getattr(self,'last_navigation_output',None),
            input_at_publish=getattr(self,'last_navigation_input',None),
            output_age_sec=round(now-getattr(self,'last_navigation_publish_at',now),3),
            gate_reason=gate.get('reason'),applied_velocity=gate.get('applied_velocity'),
            odom=state.get('odom_speed'),localization=state.get('localization'),
            map_pose=state.get('map_pose'),zone_policy=getattr(self,'last_zone_policy',None),
            odom_twist=getattr(self,'odom_twist_sample',None)),separators=(',',':')))

    def _navigation_context(self,allow_localization_pause=False,state=None):
        if getattr(self,'worker',{}).get('navigation_session'):
            from .navigation_session import command_context
            return command_context({'navigationContext':getattr(self,'active_navigation_context',None)},self.worker,self.cfg,self,
                                   require_localization=not allow_localization_pause,state=state)
        return True

    def _pose(self, endpoint_id):
        from geometry_msgs.msg import PoseStamped
        endpoint = self.cfg["endpoints"][endpoint_id]
        pose = PoseStamped()
        pose.header.frame_id = self.cfg["ros"]["map_frame"]
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(endpoint["x_m"]), float(endpoint["y_m"])
        yaw=getattr(self,'approach_headings',{}).get(endpoint_id,endpoint['yaw_rad'])
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        return pose

    async def _navigation_servers_active(self):
        clients=getattr(self,'nav2_states',{})
        if not clients:return True  # Legacy non-ROS adapters have no lifecycle services.
        previous=getattr(self,'nav2_state_sample',None);now=time.monotonic()
        if previous and now-previous[1]<(5. if previous[0] else .25):return previous[0]
        async def state(name,client):
            if not client.service_is_ready():return name,None
            future=None
            try:
                future=client.call_async(self.nav2_state_request())
                result=await self.future(future,timeout=1.)
                return name,result.current_state.id
            except (StepError,RuntimeError):return name,None
            finally:
                if future is not None and not future.done():future.cancel()
        states=dict(await asyncio.gather(*(state(n,c) for n,c in clients.items())))
        ready=all(v==3 for v in states.values())
        manager=getattr(self,'nav2_manager_active',None)
        if ready and manager is not None:
            future=None
            try:
                if not manager.service_is_ready():ready=False
                else:
                    future=manager.call_async(self.nav2_manager_request())
                    ready=(await self.future(future,timeout=1.)).success
            except (StepError,RuntimeError):ready=False
            finally:
                if future is not None and not future.done():future.cancel()
            states['manager_active']=bool(ready)
        self.nav2_state_sample=(ready,time.monotonic());self.last_nav2_states=states
        return ready

    async def _wait_navigation_server(self,client,code):
        deadline=time.monotonic()+15.
        while True:
            if client.server_is_ready() and await self._navigation_servers_active():return
            self.hold_navigation_velocity()
            if time.monotonic()>=deadline:
                if hasattr(self,'node'):self.node.get_logger().error('NAV2_LIFECYCLE_NOT_READY '+str(getattr(self,'last_nav2_states',{})))
                raise StepError(code)
            await asyncio.sleep(.1)

    async def _publish_plan(self,body):
        from .navigation_session import SessionClient
        client=getattr(self,'navigation_plan_client',None)
        if client is None:client=self.navigation_plan_client=SessionClient(self.worker)
        for attempt in range(4):
            # Keep the frozen map/session/revision, and wait for BE's MQTT view
            # to catch up. This never sends a NavigateToPose goal.
            self._navigation_context(allow_localization_pause=True)
            try:
                reply=await asyncio.to_thread(client.request,'/api/v1/pi/navigation-session/plan',body,4096)
                if not json.loads(reply).get('accepted'):raise StepError('NAVIGATION_PLAN_NOT_ACKNOWLEDGED')
                return
            except StepError as exc:
                if not exc.retryable or attempt==3:raise
                await asyncio.sleep(.5)

    def _report_plan(self,body):
        """Plan upload is observation; local Nav2/zone validation owns motion."""
        if body != getattr(self, 'navigation_guidance_path', None):
            self.navigation_guidance_path = body
        def signature(value):
            return (value['jobStepId'],value['endpointId'],value['initializationRevision'],
                    tuple((round(p['xM'],3),round(p['yM'],3)) for p in value['points']))
        if signature(body)==getattr(self,'navigation_plan_reported_signature',None):return
        self.navigation_plan_pending=body
        previous=getattr(self,'navigation_plan_upload',None)
        if previous and not previous.done():return
        async def report_latest():
            while self.navigation_plan_pending is not None:
                value=self.navigation_plan_pending;self.navigation_plan_pending=None
                if signature(value)==getattr(self,'navigation_plan_reported_signature',None):continue
                try:
                    await self._publish_plan(value)
                    self.navigation_plan_reported_signature=signature(value)
                except asyncio.CancelledError:raise
                except Exception as exc:
                    import logging
                    logging.warning('NAV_PLAN_DISPLAY_UPDATE_FAILED %s',getattr(exc,'code',type(exc).__name__))
        # One uploader, one replaceable pending path; a slow cloud response
        # cannot create a thread/request for every new Nav2 plan.
        self.navigation_plan_upload=asyncio.create_task(report_latest())

    def _plan_body(self,path,endpoint_id,receipt):
        if path.header.frame_id!=self.cfg['ros']['map_frame'] or len(path.poses)<2:
            raise StepError('NAVIGATION_PLAN_FRAME_MISMATCH')
        points=[]
        for v in path.poses:
            q=v.pose.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            p=(float(v.pose.position.x),float(v.pose.position.y),yaw)
            if not all(math.isfinite(x) for x in p):raise StepError('PATH_UNAVAILABLE')
            points.append(p)
        target=self.cfg['endpoints'][endpoint_id]
        if math.hypot(points[-1][0]-target['x_m'],points[-1][1]-target['y_m'])>.10:
            raise StepError('NAVIGATION_PLAN_ENDPOINT_MISMATCH')
        from .navigation_zones import compact_path
        preview=self.zones.preview_path(points) if getattr(self,'zones',None) is not None else compact_path(points)
        rounded=[(round(x,4),round(y,4),yaw) for x,y,yaw in preview]
        if getattr(self,'zones',None) is not None:self.zones.validate_path(rounded)
        return {**receipt,'points':[{'xM':x,'yM':y} for x,y,_ in rounded]}

    def _check_endpoint_footprint(self,endpoint_id,yaw=None):
        worker=getattr(self,'worker',{})
        path=worker.get('navigation_runtime',{}).get('map_yaml')
        extent=worker.get('mapping',{}).get('autonomy',{}).get('footprint')
        if not path or not extent:return  # Legacy adapters still rely on Nav2.
        from .map_tools import load_trinary_grid
        from .footprint import body_clear,NAVIGATION_PADDING_M
        from pathlib import Path
        key=(path,self.cfg.get('map_asset_sha256'),Path(path).stat().st_mtime_ns)
        cache=getattr(self,'endpoint_grid',None)
        if cache is None or cache[0]!=key:
            cache=(key,load_trinary_grid(path));self.endpoint_grid=cache
        target=dict(self.cfg['endpoints'][endpoint_id])
        if yaw is not None:target['yaw_rad']=yaw
        # Same padding as generated Nav2 costmaps. A white centre alone does not
        # prove that an oriented chassis fits in a doorway or at its destination.
        body=body_clear(cache[1],target,{k:v+NAVIGATION_PADDING_M for k,v in extent.items()})
        if not body['clear']:
            message=json.dumps(dict(endpoint_id=endpoint_id,pose=target,**body))
            self.node.get_logger().warning('ENDPOINT_FOOTPRINT_NOT_CLEAR '+message)
            raise StepError('ENDPOINT_FOOTPRINT_NOT_CLEAR',message)

    async def _plan(self, p, endpoint_id, meta=None,start_override=None,probe=False):
        from nav2_msgs.action import ComputePathToPose
        plan_started=time.monotonic()
        self.navigation_plan_receipt=None
        runtime=getattr(self,'worker',{}).get('navigation_runtime',{})
        position_only=runtime.get('arrival_mode')=='POSITION_ONLY'
        holonomic=runtime.get('controller')=='HOLONOMIC_DWB'
        # Position-only validates the terminal footprint against the actual
        # plan tangent below, rather than an unused saved endpoint heading.
        if not position_only:self._check_endpoint_footprint(endpoint_id)
        if not position_only and getattr(self,'zones',None) is not None:
            t=self.cfg['endpoints'][endpoint_id]
            try:self.zones.validate_path([(t['x_m'],t['y_m'],t['yaw_rad'])])
            except StepError as exc:
                if exc.code=='NAVIGATION_PATH_INTERSECTS_KEEPOUT':raise StepError('ENDPOINT_IN_RESTRICTED_ZONE') from exc
                raise
        budget=getattr(self,'path_search_budget',None)
        if budget is not None:
            budget.begin_plan(endpoint_id)
            budget.infrastructure_pending=True
        await self._wait_navigation_server(self.planner,'PLANNER_UNAVAILABLE')
        await self._prerequisites(p)
        self.approach_headings={}
        if getattr(self,'worker',{}).get('navigation_runtime',{}).get('arrival_mode') in ('POSITION_THEN_SPIN','POSITION_ONLY'):
            current=self.telemetry().get('map_pose',{})
            if not current.get('fresh'):raise StepError('LOCALIZATION_LOST')
            # Cargo still uses full SE2 collision search. Its translation goal
            # must not force a Dubins loop merely to match the saved final yaw;
            # the one separate arrival Spin owns that orientation.
            actual=start_override if start_override is not None else current['value'];target=self.cfg['endpoints'][endpoint_id]
            dx,dy=target['x_m']-actual['x_m'],target['y_m']-actual['y_m']
            self.approach_headings[endpoint_id]=(actual['yaw_rad'] if holonomic or math.hypot(dx,dy)<=.10
                                                 else math.atan2(dy,dx))
        goal = ComputePathToPose.Goal()
        goal.goal = self._pose(endpoint_id)
        goal.use_start, goal.planner_id = False, self.cfg["navigation"]["planner_id"]
        saved_yaw=self.cfg['endpoints'][endpoint_id]['yaw_rad']
        approach_yaw=self.approach_headings.get(endpoint_id,saved_yaw)
        alternative_heading=(runtime.get('full_footprint_search') and runtime.get('planner_respects_goal_heading',True)
                             and abs(math.atan2(math.sin(saved_yaw-approach_yaw),math.cos(saved_yaw-approach_yaw)))>.1)
        attempts=1 if probe else 2
        if alternative_heading:attempts+=1
        if start_override is not None:
            from geometry_msgs.msg import PoseStamped
            goal.start=PoseStamped();goal.start.header=goal.goal.header
            goal.start.pose.position.x=float(start_override['x_m']);goal.start.pose.position.y=float(start_override['y_m'])
            goal.start.pose.orientation.z=math.sin(start_override['yaw_rad']/2);goal.start.pose.orientation.w=math.cos(start_override['yaw_rad']/2)
            goal.use_start=True
        track_route_failure = budget is not None and not probe and start_override is None
        sent = self._send_plan(goal, track_route_failure)
        received = False
        try:
            for attempt in range(attempts):
                if budget is not None:budget.infrastructure_pending=True
                self.plan_goal = await self.future(sent)
                received = True
                if not self.plan_goal.accepted: raise StepError("PLAN_GOAL_REJECTED")
                try:result = await self.future(self.plan_goal.get_result_async(), 2.5 if probe else self.cfg["navigation"]["planning_timeout_sec"])
                except StepError as exc:
                    if probe and exc.code=='ROS_RESPONSE_TIMEOUT':raise StepError('PATH_UNAVAILABLE') from exc
                    raise
                self.plan_goal = None
                if budget is not None:budget.infrastructure_pending=False
                # Some Humble exports lack error_code. If a newer server does
                # provide it, explicit infrastructure errors never authorize
                # changing a room destination, even when LiDAR sees an obstacle.
                planner_error=getattr(result.result,'error_code',None)
                for name in ('UNKNOWN','INVALID_PLANNER','TF_ERROR','TIMEOUT',
                             'START_OUTSIDE_MAP','GOAL_OUTSIDE_MAP'):
                    constant=getattr(result.result,name,None)
                    if constant is not None and planner_error==constant:
                        code='LOCALIZATION_LOST' if name=='TF_ERROR' and getattr(self,'localization_required',False) else 'PLANNER_'+name
                        raise StepError(code,details={'code':code,'causeCode':'PLANNER_'+name})
                unavailable=result.status == 6 or (result.status == 4 and not result.result.path.poses)
                if not unavailable:break
                if getattr(self,'localization_required',False):
                    state=self.telemetry()
                    if (not self._navigation_context(allow_localization_pause=True,state=state)
                            or state.get('map_pose',{}).get('fresh') is not True):
                        raise StepError('LOCALIZATION_LOST')
                budget=getattr(self,'path_search_budget',None)
                confirmed_no_route = (
                    result.status == 6 and track_route_failure and await self._confirmed_planner_no_route()
                )
                if budget is not None and not probe:
                    budget.unavailable_result=True
                    code=getattr(result.result,'error_code',None)
                    path_errors={getattr(result.result,name,None) for name in
                                 ('NO_VALID_PATH','START_OCCUPIED','GOAL_OCCUPIED')}
                    path_errors.discard(None)
                    if confirmed_no_route or (result.status==4 and not result.result.path.poses) or code in path_errors:
                        budget.no_path=True
                self.node.get_logger().warning('PLAN_UNAVAILABLE endpoint='+endpoint_id+
                    ' status='+str(result.status)+' attempt='+str(attempt+1)+
                    ' error_code='+str(getattr(result.result,'error_code','not_provided'))+
                    ' elapsed_ms='+str(round((time.monotonic()-plan_started)*1000))+
                    ' confirmed_no_route='+str(confirmed_no_route))
                if confirmed_no_route:
                    raise StepError('PATH_UNAVAILABLE')
                if alternative_heading:
                    # A wall beside the endpoint may require a different final
                    # approach. Prefer the direct bearing, but retain the known
                    # saved approach as a bounded SE2 fallback in tight rooms.
                    alternative_heading=False
                    self.approach_headings[endpoint_id]=saved_yaw
                    goal.goal=self._pose(endpoint_id)
                    if not probe:self.node.get_logger().warning('PATH_REPLAN_ALTERNATE_APPROACH')
                    sent=self._send_plan(goal, track_route_failure);received=False
                    if budget is not None:budget.infrastructure_pending=True
                    continue
                # Wait for a new costmap update once. Never clear obstacles or
                # remove a keepout merely to manufacture a successful route.
                if attempt==attempts-1:raise StepError("PATH_UNAVAILABLE")
                self.node.get_logger().warning('PATH_REPLAN_WAITING_FOR_COSTMAP_UPDATE')
                await asyncio.sleep(1.)
                await self._prerequisites(p)
                goal.goal=self._pose(endpoint_id)
                sent=self._send_plan(goal, track_route_failure);received=False
                if budget is not None:budget.infrastructure_pending=True
            if result.status != 4: raise StepError("PLAN_CANCELLED")
            path=result.result.path
            if path.header.frame_id!=self.cfg['ros']['map_frame']:raise StepError('NAVIGATION_PLAN_FRAME_MISMATCH')
            def waypoint(v):
                q=v.pose.orientation
                yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                return (v.pose.position.x,v.pose.position.y,yaw)
            if holonomic and position_only:
                self._check_endpoint_footprint(endpoint_id,self.approach_headings[endpoint_id])
            elif not holonomic and (position_only or runtime.get('controller')=='REGULATED_PURSUIT'):
                terminal_yaw=waypoint(path.poses[-1])[2]
                self.approach_headings[endpoint_id]=terminal_yaw
                self._check_endpoint_footprint(endpoint_id,terminal_yaw)
            if getattr(self,'zones',None) is not None:
                self.zones.validate_path([waypoint(v) for v in path.poses])
            context=getattr(self,'worker',{}).get('navigation_session')
            if context and not probe:
                # Local Nav2 computes the path and the committed-path BT keeps
                # it on Pi. UI/DB latency is not a motor authorization gate.
                frozen=getattr(self,'active_navigation_context',None)
                if not meta or not isinstance(frozen,dict):raise StepError('NAVIGATION_PLAN_CONTEXT_MISSING')
                path=result.result.path
                if path.header.frame_id!=self.cfg['ros']['map_frame']:raise StepError('NAVIGATION_PLAN_FRAME_MISMATCH')
                poses=path.poses
                if len(poses)<2:raise StepError('PATH_UNAVAILABLE')
                from .navigation_zones import compact_path
                raw_points=[waypoint(v) for v in poses]
                preview=self.zones.preview_path(raw_points) if getattr(self,'zones',None) is not None else compact_path(raw_points)
                points=[]
                for x,y,yaw in preview:
                    points.append({'xM':round(x,4),'yM':round(y,4)})
                if getattr(self,'zones',None) is not None:
                    self.zones.validate_path([(v['xM'],v['yM'],p[2]) for v,p in zip(points,preview)])
                body={'sessionId':context['session_id'],'mapId':context['map_id'],
                      'mapAssetHash':context['map_asset_hash'],
                      'initializationRevision':frozen['initialization_revision'],
                      'jobId':meta['job_id'],'jobStepId':meta['job_step_id'],
                      'endpointId':endpoint_id,'points':points}
                self.navigation_plan_receipt={k:v for k,v in body.items() if k!='points'}
                self.navigation_obstacle_route=(endpoint_id,[(x,y) for x,y,_ in raw_points])
                self._report_plan(body)
                import logging
                logging.info('NAV_PLAN_TIMING endpoint=%s compute_ms=%d reporting=ASYNC',endpoint_id,
                             round((time.monotonic()-plan_started)*1000))
            budget=getattr(self,'path_search_budget',None)
            if budget is not None and not probe:
                budget.no_path=False
                budget.unavailable_result=False
        finally:
            if hasattr(self, 'planner_request'):
                with self.lock:
                    self.planner_request = None
                    self.planner_notice = None
            if not received:sent.add_done_callback(self._late_plan_cancel)
            if not await self.stop(): raise StepError("GOAL_STOP_UNCONFIRMED")

    async def _wait_stationary(self):
        deadline=time.monotonic()+2.;since=None
        while time.monotonic()<deadline:
            sample=self.telemetry().get('odom_speed',{})
            if sample.get('age_sec',99)<.5 and abs(sample.get('value',99))<=.02:
                if since is None:since=time.monotonic()
                if time.monotonic()-since>=.2:return
            else:since=None
            await asyncio.sleep(.05)
        raise StepError('ROBOT_NOT_CONFIRMED_STATIONARY')

    async def _wait_arrival_pose(self,endpoint_id):
        """Observe a stable live pose while stopped, without resetting AMCL."""
        # Keep wheels stopped while the already-established localization recovers.
        # A three-second arrival deadline could expire during re-verification.
        target=self.cfg['endpoints'][endpoint_id];deadline=self._localization_wait_deadline(time.monotonic()+10.)
        anchor=None;since=None
        pose_ready=False
        while time.monotonic()<deadline:
            self.lease_message(False)
            state=self.telemetry()
            self.require_navigation_reseed_if_jumped(state,'LOCALIZATION_LOST_AT_GOAL')
            ready=self._navigation_context(allow_localization_pause=True,state=state)
            sample=state.get('map_pose',{})
            pose_ready=(ready and sample.get('fresh') is True and
                        (not getattr(self,'localization_required',False)
                         or self._localization_recovery_ready(ready,state)))
            if pose_ready:
                p=sample['value']
                position_only=getattr(self,'worker',{}).get('navigation_runtime',{}).get('arrival_mode')=='POSITION_ONLY'
                if anchor is None or math.hypot(p['x_m']-anchor['x_m'],p['y_m']-anchor['y_m'])>.03 or (not position_only and abs(math.atan2(math.sin(p['yaw_rad']-anchor['yaw_rad']),math.cos(p['yaw_rad']-anchor['yaw_rad'])))>.08):
                    anchor=dict(p);since=time.monotonic()
                elif time.monotonic()-since>=.3:
                    # One stopped observation avoids rejecting the first TF
                    # correction immediately after Nav2 reports success.
                    error=math.hypot(p['x_m']-target['x_m'],p['y_m']-target['y_m'])
                    tolerance=.08 if position_only else .10
                    if error>tolerance+1e-9:
                        self.node.get_logger().warning('ARRIVAL_POSITION_OUTSIDE_TOLERANCE '+json.dumps(
                            dict(endpoint_id=endpoint_id,position_error_m=error,position_tolerance_m=tolerance,
                                 actual_pose=p,target_pose=target),separators=(',',':')))
                        raise StepError('ENDPOINT_POSITION_NOT_CONFIRMED')
                    return
            else:anchor=None;since=None
            await asyncio.sleep(.05)
        raise StepError('ARRIVAL_POSE_NOT_STABLE' if pose_ready else 'LOCALIZATION_LOST_AT_GOAL')

    def _verify_endpoint_arrival(self,endpoint_id,heading_completed=False):
        state=self.telemetry()
        current=state.get('map_pose',{})
        if not current.get('fresh'):raise StepError('LOCALIZATION_LOST_AT_GOAL')
        if getattr(self,'localization_required',False):
            ready=self._navigation_context(allow_localization_pause=True,state=state)
            if not self._localization_recovery_ready(ready,state):
                raise StepError('LOCALIZATION_LOST_AT_GOAL')
        actual=current['value'];target=self.cfg['endpoints'][endpoint_id]
        error=math.hypot(actual['x_m']-target['x_m'],actual['y_m']-target['y_m'])
        mode=getattr(self,'worker',{}).get('navigation_runtime',{}).get('arrival_mode')
        yaw=abs(math.atan2(math.sin(actual['yaw_rad']-target['yaw_rad']),math.cos(actual['yaw_rad']-target['yaw_rad'])))
        require_yaw=heading_completed or mode!='POSITION_ONLY'
        if not math.isfinite(error) or not math.isfinite(yaw):
            raise StepError('LOCALIZATION_LOST_AT_GOAL')
        position_tolerance=POST_ALIGNMENT_POSITION_TOLERANCE_M if heading_completed else .08
        diagnostic={'endpoint_id':endpoint_id,'position_error_m':error,
            'position_tolerance_m':position_tolerance,'measured_yaw_error_rad':yaw,
            'heading_completion':'ALIGNED_OR_SPIN_SUCCEEDED' if heading_completed else 'LIVE_POSE',
            'actual_pose':actual}
        if error>position_tolerance+1e-9 or (require_yaw and yaw>FINAL_YAW_TOLERANCE_RAD+1e-9):
            if getattr(self,'node',None) is not None:
                self.node.get_logger().warning('FINAL_ARRIVAL_REJECTED '+json.dumps(diagnostic,separators=(',',':')))
            raise StepError('ENDPOINT_FINAL_POSE_NOT_CONFIRMED')
        if getattr(self,'node',None) is not None:
            self.node.get_logger().info('FINAL_ARRIVAL '+json.dumps(diagnostic,separators=(',',':')))
        return actual,error,yaw if require_yaw else None

    async def _settle_final_pose(self,endpoint_id):
        # The common case needs no extra delay. Let late AMCL corrections
        # settle briefly at zero velocity before considering a fine adjustment.
        target=self.cfg['endpoints'][endpoint_id];deadline=time.monotonic()+.3
        while True:
            pose=self.telemetry().get('map_pose',{})
            if not pose.get('fresh'):return
            p=pose['value']
            yaw=p['yaw_rad']-target['yaw_rad']
            if (math.hypot(p['x_m']-target['x_m'],p['y_m']-target['y_m'])<=POST_ALIGNMENT_POSITION_TOLERANCE_M+1e-9
                    and abs(math.atan2(math.sin(yaw),math.cos(yaw)))<=FINAL_YAW_TOLERANCE_RAD) or time.monotonic()>=deadline:return
            self.lease_message(False);await asyncio.sleep(.05)

    async def _finish_heading(self,p,endpoint_id,*,fine=False):
        """Run one collision-checked Spin attempt after reaching the endpoint."""
        from nav2_msgs.action import Spin
        await self.wait_fall_motion_hold()
        target=self.cfg['endpoints'][endpoint_id]
        current=self.telemetry().get('map_pose',{})
        if not current.get('fresh'):raise StepError('LOCALIZATION_LOST_AT_GOAL')
        actual=current['value']
        if math.hypot(actual['x_m']-target['x_m'],actual['y_m']-target['y_m'])>.10+1e-9:
            raise StepError('ENDPOINT_POSITION_NOT_CONFIRMED')
        delta=math.atan2(math.sin(target['yaw_rad']-actual['yaw_rad']),math.cos(target['yaw_rad']-actual['yaw_rad']))
        if abs(delta)<=.10:return False
        if fine and abs(delta)>.35:raise StepError('ENDPOINT_FINAL_POSE_NOT_CONFIRMED')
        await self._wait_navigation_server(self.spin,'FINAL_ALIGNMENT_UNAVAILABLE')
        shortest = delta
        cargo=self._checked_alignment_profile()
        grid=None
        if cargo:
            from .cargo_recovery import turn_options
            candidates=(delta,) if fine else turn_options(actual['yaw_rad'],target['yaw_rad'])
            preferred=getattr(self,'cargo_final_turn_sign',None)
            if preferred is not None:
                candidates=sorted(candidates,key=lambda candidate:candidate*preferred<0)
            grid=self._local_alignment_grid()
            if fine and grid is None:raise StepError('FINAL_ALIGNMENT_BLOCKED')
            for candidate in candidates:
                if self._cargo_alignment_clear(actual,0.,target['yaw_rad'],0.,candidate,grid):
                    delta=candidate
                    break
            else:
                raise StepError('FINAL_ALIGNMENT_BLOCKED')
        if getattr(self,'zones',None) is not None:
            from .cargo_recovery import maneuver_points
            try:self.zones.validate_path(maneuver_points(actual,0.,target['yaw_rad'],turn_delta=delta))
            except StepError as exc:
                if exc.code=='NAVIGATION_PATH_INTERSECTS_KEEPOUT':raise StepError('FINAL_ALIGNMENT_BLOCKED_BY_ZONE') from exc
                raise
        goal=Spin.Goal();goal.target_yaw=float(delta)
        allowance=max(8.,abs(delta)/(.1 if cargo else .2)+4.);goal.time_allowance.sec=math.ceil(allowance)
        self.clear_navigation_velocity()
        sent=self.spin.send_goal_async(goal);received=False;started=time.monotonic()
        odom_origin=getattr(self,'odom_pose_sample',None)
        try:
            self.goal=await self.future(sent);received=True
            if not self.goal.accepted:raise StepError('FINAL_ALIGNMENT_REJECTED')
            self.node.get_logger().info(
                f'FINAL_ALIGNMENT_STARTED_ONCE endpoint={endpoint_id} yaw_delta={delta:.4f} '
                f'shortest_yaw_delta={shortest:.4f} current_yaw={actual["yaw_rad"]:.4f} '
                f'target_yaw={target["yaw_rad"]:.4f} checked_sign={getattr(self,"cargo_final_turn_sign",None)} '
                f'local_costmap_checked={grid is not None}')
            result=self.goal.get_result_async();pause=None;velocity_pause=None;localized_since=None
            while not result.done():
                if getattr(self,'fall_motion_hold',None) is not None:
                    await self.wait_fall_motion_hold()
                    if result.done():break
                if time.monotonic()-started>allowance+2:raise StepError('FINAL_ALIGNMENT_TIMEOUT')
                self._check_graph();state=self.telemetry()
                self.require_navigation_reseed_if_jumped(state,'LOCALIZATION_LOST_AT_GOAL')
                ready=self._navigation_context(allow_localization_pause=True,state=state)
                pose=state.get('map_pose',{})
                self.navigation_diagnostic(state,'FINAL_ALIGNING')
                now=time.monotonic()
                if pause is not None and self._localization_recovery_ready(ready,state):
                    if localized_since is None:localized_since=now
                else:localized_since=None
                if (not ready or not pose.get('fresh')
                        or pause is not None and (localized_since is None
                            or now-localized_since<self._localization_resume_stability())):
                    self.hold_navigation_velocity()
                    if pause is None:pause=self._localization_wait_deadline(now+5.)
                    if now>=pause:raise StepError('LOCALIZATION_LOST_AT_GOAL')
                    await asyncio.sleep(.05);continue
                pause=None
                if 'gate' not in state or state['gate']['age_sec']>.6:raise StepError('SAFETY_GATE_LOST')
                v=pose['value']
                map_error=math.hypot(v['x_m']-target['x_m'],v['y_m']-target['y_m'])
                odom=getattr(self,'odom_pose_sample',None)
                if odom_origin and odom and started-odom_origin[1]<.5 and time.monotonic()-odom[1]<.5:
                    # AMCL can correct map->odom while turning in place. Detect
                    # real translation in continuous odom instead of treating a
                    # small map correction as wheel movement. Final XY still has
                    # to satisfy the unchanged arrival contract after stopping.
                    translation=math.hypot(odom[0][0]-odom_origin[0][0],odom[0][1]-odom_origin[0][1])
                    if translation>.03 or map_error>.25:raise StepError('ENDPOINT_DRIFT_DURING_ALIGNMENT')
                elif map_error>.12:raise StepError('ENDPOINT_DRIFT_DURING_ALIGNMENT')
                if not self.publish_navigation_velocity(p['max_speed_mps'],rotation_only=True,state=state):
                    self.lease_message(False)
                    if velocity_pause is None:velocity_pause=time.monotonic()
                    if time.monotonic()-velocity_pause>3.:raise StepError('NAV2_COMMAND_STALE')
                    await asyncio.sleep(.05);continue
                velocity_pause=None
                self.lease_message(True,p['max_speed_mps'])
                await asyncio.sleep(.05)
            status=result.result().status;self.goal=None
            if status==6 and pause is not None:raise StepError('LOCALIZATION_LOST_AT_GOAL')
            if status!=4:raise StepError('FINAL_ALIGNMENT_CANCELLED' if status==5 else 'FINAL_ALIGNMENT_BLOCKED')
        finally:
            if not received:self._defer_motion_cancel(sent)
            if not await self.stop():raise StepError('GOAL_STOP_UNCONFIRMED')
        return True

    async def _move_one(self, p, endpoint_id):
        from nav2_msgs.action import NavigateToPose
        await self.wait_fall_motion_hold()
        await self._wait_navigation_server(self.nav,'NAV2_UNAVAILABLE')
        await self._prerequisites(p)
        goal = NavigateToPose.Goal()
        goal.pose = self._pose(endpoint_id)
        from pathlib import Path
        tree_name='navigate_committed_path.xml' if getattr(self,'worker',{}).get('navigation_runtime',{}).get('preserve_path_on_replan') else 'navigate_no_recovery.xml'
        goal.behavior_tree = str((Path(__file__).resolve().parents[1] / 'config' / tree_name).resolve(strict=True))
        self.goal_feedback = None
        self.clear_navigation_velocity()
        self.navigation_speed_limit(p['max_speed_mps'])
        path_after=time.monotonic()
        motion_started=path_after
        path_reported_at=0.
        sent = self.nav.send_goal_async(goal, feedback_callback=lambda m: setattr(self, "goal_feedback", m.feedback))
        received = False
        try:
            self.goal = await self.future(sent)
            received = True
            if not self.goal.accepted: raise StepError("NAV_GOAL_REJECTED")
            self.navigation_guidance_tracking = True
            result_future = self.goal.get_result_async()
            accepted_at=time.monotonic()
            localization_pause=None;localized_since=None;velocity_pause=None;gate_blocked_at=None
            budget=getattr(self,'path_search_budget',None)
            budget_gate=False
            while not result_future.done():
                if getattr(self, 'fall_motion_hold', None) is not None:
                    if budget_gate:budget.leave();budget_gate=False
                    gate_blocked_at=None;self.navigation_obstacle_wait=None
                    await self.wait_fall_motion_hold()
                    if result_future.done():break
                self._check_graph()
                receipt=getattr(self,'navigation_plan_receipt',None)
                if receipt and receipt.get('endpointId')==endpoint_id and time.monotonic()-path_reported_at>=.5:
                    with self.lock:
                        sample=self.latest_navigation_path
                    if sample and sample[1]>path_after:
                        path_after=sample[1]
                        try:
                            self._report_plan(self._plan_body(sample[0],endpoint_id,receipt))
                            self.navigation_obstacle_route=(endpoint_id,[
                                (point.pose.position.x,point.pose.position.y) for point in sample[0].poses])
                        except StepError as exc:
                            self.navigation_guidance_path = None
                            self.node.get_logger().warning('NAV_PLAN_DISPLAY_REJECTED '+exc.code)
                    path_reported_at=time.monotonic()
                state = self.telemetry()
                self.require_navigation_reseed_if_jumped(state,'LOCALIZATION_LOST')
                context_ready=self._navigation_context(allow_localization_pause=True,state=state)
                self._localization_progress(state,time.monotonic())
                self.navigation_diagnostic(state,'TRACKING' if context_ready and state['map_pose']['fresh'] else 'HOLD_LOCALIZATION')
                now=time.monotonic()
                if localization_pause is not None and self._localization_recovery_ready(context_ready,state):
                    if localized_since is None:localized_since=now
                else:localized_since=None
                if getattr(self,'localization_required',False) and (
                        not context_ready or not state['map_pose']['fresh'] or localization_pause is not None
                        and (localized_since is None or now-localized_since<self._localization_resume_stability())):
                    if budget_gate:
                        budget.leave();budget_gate=False;gate_blocked_at=None
                    self.hold_navigation_velocity()
                    if localization_pause is None:
                        import logging
                        logging.warning('NAV_HOLD_LOCALIZATION endpoint=%s reason=%s raw_tf_fresh=%s',
                                        endpoint_id,state.get('localization',{}).get('reason'),
                                        getattr(self,'raw_map_tf_fresh',None))
                        localization_pause=self._localization_wait_deadline(now+5.)
                    if now>=localization_pause:raise StepError('LOCALIZATION_LOST')
                    await asyncio.sleep(.05);continue
                if localization_pause is not None:
                    import logging
                    logging.info('Navigation resumed: fresh localization verified on unchanged session')
                localization_pause=None
                if "gate" not in state or state["gate"]["age_sec"] > 0.6: raise StepError("SAFETY_GATE_LOST")
                from .cargo_recovery import blocked_motion_reason
                blocked=blocked_motion_reason(state)
                if blocked:
                    if gate_blocked_at is None:
                        gate_blocked_at=time.monotonic()
                        self.navigation_obstacle_wait=dict(since=gate_blocked_at,reason=blocked)
                        if budget is not None:budget.enter();budget_gate=True
                    if time.monotonic()-gate_blocked_at>=3. or budget is not None and budget.remaining<=0:
                        self.node.get_logger().warning('NAV_GATE_BLOCKED reason='+blocked+'; stop and choose another maneuver')
                        raise StepError('NAV_GATE_BLOCKED', details={'obstacleReason':blocked})
                else:
                    if budget_gate:budget.leave();budget_gate=False
                    if gate_blocked_at is not None:self.navigation_obstacle_wait=None
                    gate_blocked_at=None
                if getattr(self,'worker',{}).get('navigation_runtime') and not self.publish_navigation_velocity(p['max_speed_mps'],state=state):
                    self.lease_message(False)
                    if velocity_pause is None:velocity_pause=time.monotonic()
                    if not blocked and time.monotonic()-velocity_pause>3. and time.monotonic()-accepted_at>5.:raise StepError('NAV2_COMMAND_STALE')
                    await asyncio.sleep(.05);continue
                velocity_pause=None
                self.lease_message(True, p["max_speed_mps"])
                await asyncio.sleep(0.05)
            status = result_future.result().status
            self.navigation_guidance_tracking = False
            self.goal = None
            if status == 6 and localization_pause is not None:raise StepError('LOCALIZATION_LOST')
            if status == 6:
                state=self.telemetry()
                report=self.navigation_stop_diagnostic(state,motion_started)
                self.node.get_logger().warning('NAV_STOP_DIAGNOSTIC '+json.dumps(
                    {'endpointId':endpoint_id,**report},separators=(',',':')))
                code='NAV_ABORTED'
                if getattr(self,'localization_required',False) and (
                        not self._navigation_context(allow_localization_pause=True,state=state)
                        or state.get('map_pose',{}).get('fresh') is not True):
                    code='LOCALIZATION_LOST'
                raise StepError(code,details={'code':code,'navigationDiagnostic':report})
            if status != 4: raise StepError("NAV_CANCELLED" if status == 5 else "NAV_ABORTED")
            await self.wait_fall_motion_hold()
            mode=getattr(self,'worker',{}).get('navigation_runtime',{}).get('arrival_mode')
            separated=mode in ('POSITION_THEN_SPIN','POSITION_ONLY')
            heading_completed=False
            if separated:
                if not await self.stop():raise StepError('GOAL_STOP_UNCONFIRMED')
                await self._wait_stationary()
                await self._wait_arrival_pose(endpoint_id)
                if mode=='POSITION_THEN_SPIN' or p.get('mode')=='PATROL':
                    await self._align_arrival_heading(p,endpoint_id)
                    heading_completed=True
                    await self._wait_stationary()
                    await self._settle_final_pose(endpoint_id)
                    await self._refine_endpoint_pose(p,endpoint_id)
            actual,position_error,yaw_error=self._verify_endpoint_arrival(endpoint_id,heading_completed=heading_completed)
            feedback, pose = self.goal_feedback, None
            if feedback is not None:
                pos, q = feedback.current_pose.pose.position, feedback.current_pose.pose.orientation
                pose = {"x_m": pos.x, "y_m": pos.y, "yaw_rad": math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))}
            output={"reached": True, "endpoint_id": endpoint_id, "action_status": status, "last_feedback_pose": pose,
                    "distance_remaining_m": float(feedback.distance_remaining) if feedback else None,
                    "verified_pose":actual,"position_error_m":position_error}
            # yaw_error_rad is an optional bounded measurement in MAR-STEP.2.
            # Keep actual yaw in verified_pose; never fake alignment with a target.
            if yaw_error is not None:output['yaw_error_rad']=yaw_error
            return output
        finally:
            if locals().get('budget_gate',False):budget.leave()
            self.lease_message(False)
            self.navigation_guidance_tracking = False
            self.navigation_guidance_path = None
            self.navigation_plan_receipt=None
            self.navigation_plan_pending=None
            self.navigation_obstacle_wait=None
            upload=getattr(self,'navigation_plan_upload',None)
            if upload and not upload.done():
                upload.cancel()
                await asyncio.gather(upload,return_exceptions=True)
            if not received:self._defer_motion_cancel(sent)
            if not await self.stop(): raise StepError("GOAL_STOP_UNCONFIRMED")

    async def _move(self, p, meta):
        from .navigation import select_and_move
        self.navigation_guidance_path = None
        self.navigation_obstacle_route = None
        self.navigation_guidance_tracking = False
        self.cargo_escape_attempts=0
        self.cargo_arrival_reposition_used=False
        self.endpoint_fine_turn_used=False
        self.localization_recovery_attempts=0
        self.localization_progress_anchor=None
        self.navigation_localization_wait=None
        self.navigation_obstacle_wait=None
        self.navigation_plan_reported_signature=None
        self.cargo_final_turn_sign=None
        # A workflow's requested ceiling must not raise the local MOVE limit.
        # Mapping and manual control use their independent speed profiles.
        p={**p,'max_speed_mps':min(p['max_speed_mps'],self.cfg['navigation'].get('max_speed_mps',p['max_speed_mps']))}
        def report(data):
            if self.event_sink:
                self.event_sink(meta["job_id"], "ENDPOINT_ATTEMPT", {**meta, **data})
        from .path_search import PathSearchBudget, policy
        search=policy(p.get('path_search'))
        self.path_search_budget=PathSearchBudget(search,getattr(self,'path_budget_store',None)) if search else None
        self.move_angular_cap=min(p.get('max_angular_speed_rps',.8),
                                  self.cfg['navigation'].get('max_angular_speed_rps',.8))
        try:
            return await select_and_move(p, self.cfg,
                lambda eid: self._plan_with_cargo_recovery(p, eid, meta), lambda eid: self._move_with_path_recovery(p, eid, meta), report)
        finally:
            self.path_search_budget=None
            self.move_angular_cap=math.inf

    def health(self, data=None):
        if data is None: data = self.telemetry()
        age = self.cfg["motion"]["sensor_max_age_sec"]
        def fresh(key): return key in data and data[key]["age_sec"] <= age
        def range_ok(key):
            v = data.get(key, {}).get("value")
            return fresh(key) and type(v) in (int, float) and 0.02 <= v <= 4.0
        us100_ready = (not self.cfg["motion"].get("us100_required", True)
                       or (range_ok("left") and range_ok("right")))
        battery = data.get('battery', {})
        return {"sensors_ready": us100_ready and fresh("scan") and data["scan"]["value"] is True,
                "left_m": data.get("left", {}).get("value"), "right_m": data.get("right", {}).get("value"),
                "left_fresh": range_ok("left"), "right_fresh": range_ok("right"),
                "left_age_sec": data.get("left", {}).get("age_sec"), "right_age_sec": data.get("right", {}).get("age_sec"),
                "battery_age_sec": battery.get('age_sec'),
                "battery_raw": battery.get('value'), "battery_percent": battery.get('percent'),
                "battery_unit": battery.get('unit', 'UNVERIFIED_UINT16'),
                **({'battery_' + key: battery.get(key) for key in
                   ('voltage_v', 'estimate_method', 'estimate_status', 'profile_id', 'curve_calibrated',
                    'series_cells', 'parallel_cells', 'nominal_capacity_mah', 'nominal_voltage_v')}
                   if battery.get('unit') == 'MILLIVOLT' else {})}

    async def execute(self, kind, p, meta):
        if kind == "MOVE": return await self._move(p, meta)
        if kind == "CONTROL_HARDWARE":
            from ros_robot_controller_msgs.msg import PWMServoState, SetPWMServoState
            if not self.cfg["servo"]["commissioned"]: raise StepError("SERVO_NOT_COMMISSIONED")
            odom = self.telemetry().get("odom_speed")
            if not odom or odom["age_sec"] > 0.5 or odom["value"] > 0.01: raise StepError("ROBOT_NOT_CONFIRMED_STATIONARY")
            if self.pwm.get_subscription_count() < 1: raise StepError("PWM_DRIVER_UNAVAILABLE")
            servo = self.cfg["servo"]
            if p["action"] not in ("LOCK", "UNLOCK"): raise StepError("INVALID_SERVO_ACTION")
            value = servo["lock_position_raw" if p["action"] == "LOCK" else "unlock_position_raw"]
            expected = 1500 if p["action"] == "LOCK" else 2400
            if type(value) is not int or value != expected or servo["ros_id"] != 4: raise StepError("INVALID_SERVO_PROFILE")
            msg = SetPWMServoState()
            item = PWMServoState()
            item.id, item.position, item.offset = [4], [value], []
            msg.state, msg.duration = [item], float(servo["duration_sec"])
            if meta.get('unlock_valid_until') and parse_timestamp(meta['unlock_valid_until']) <= datetime.now(timezone.utc):
                raise StepError('STAFF_VERIFICATION_EXPIRED')
            self.pwm.publish(msg)
            await asyncio.sleep(msg.duration)
            return {"published": True, "controller_ack": False, "verified": False, "commanded_state": p["action"], "position_raw": value, "ros_servo_id": 4}
        if kind == "EXECUTE_SENSING" and p["task_type"] in ("ROBOT_HEALTH", "SIDE_CLEARANCE"):
            return {"task_type": p["task_type"], "metrics": self.health(), "captured_at": utcnow(), "evidence_ref": None}
        data = await self.remote.call(kind, p, meta)
        return validate_remote_result(kind, p, meta, data)

    def close(self):
        if getattr(self, "closed", False):
            return
        self.closed = True
        self.navigation_plan_pending=None
        upload=getattr(self,'navigation_plan_upload',None)
        if upload and not upload.done():upload.cancel()
        if self.rclpy.ok(context=self.node.context):
            self.rclpy.shutdown(context=self.node.context)
        self.thread.join(timeout=3)
        if not self.thread.is_alive():
            self.node.destroy_node()
