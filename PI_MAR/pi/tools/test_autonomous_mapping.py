"""Deterministic autonomy/transport tests; no ROS, GPIO, network or motor access."""
import copy, math, sys, unittest
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from mediassist.autonomous_mapping import AutoMapper, configuration, scan_view
from mediassist.contracts import StepError
from mediassist.mapping_control import VALIDATOR

POSE=dict(x_m=0.,y_m=0.,yaw_rad=0.)
CLEAR=dict(valid=True,front_m=3.,left_m=3.,right_m=3.,rotation_clear=True)
RUN='11111111-1111-4111-8111-111111111111'


def settings():
    return configuration({'autonomy':dict(enabled=True,footprint=dict(front=.20,rear=.20,left=.15,right=.15))})


class AutonomyTests(unittest.TestCase):
    def test_turn_veto_does_not_finish_nav2_mapping_with_clear_front(self):
        for reason in ('TURN_ENVELOPE_BLOCKED','TURN_SWEEP_SLOWDOWN','LIDAR_BRAKING_STOP'):
            self.setUp();self.start()
            self.assertEqual(self.current(.1,view={**CLEAR,'rotation_clear':False},gate={'reason':reason},hold=True),(0.,0.))
            self.assertEqual(self.auto.phase,'RUNNING')
        from mediassist.autonomous_mapping import nav2_assist
        command=nav2_assist((.1,0.,.3),{**CLEAR,'rotation_clear':False},self.auto.cfg,.01)
        # A legacy sector-only view cannot prove the requested partial arc.
        # Holding it is safe; stripping yaw would drive a different trajectory.
        self.assertEqual(command,(0.,0.,0.))

    def test_nav2_limits_preserve_translation_direction_and_curvature(self):
        from mediassist.autonomous_mapping import nav2_assist
        cfg=settings();cfg.update(speed_mps=.3,angular_rps=.3,stop_margin_m=.02,
                                  reverse_enabled=True,max_reverse_mps=.05)
        sector={**CLEAR,'front_m':.04,'back_m':3.,'lateral_left_m':3.,'lateral_right_m':3.}
        raw={**sector,'front_m':3.,'nearest_lidar_m':3.,'obstacle_points':[]}
        cases=[((.12,.12,.2),sector),((.1,.1,.8),raw),((-.2,.1,.4),raw)]
        for desired,view in cases:
            with self.subTest(desired=desired,raw='obstacle_points' in view):
                actual=nav2_assist(desired,view,cfg,.05)
                ratios=[a/b for a,b in zip(actual,desired) if b]
                self.assertGreater(min(ratios),0.)
                self.assertLessEqual(max(ratios),1.)
                for ratio in ratios:self.assertAlmostEqual(ratio,ratios[0])
                self.assertLessEqual(math.hypot(*actual[:2]),cfg['speed_mps'])
                self.assertLessEqual(abs(actual[2]),cfg['angular_rps'])
                if desired[0]<0:self.assertLessEqual(abs(actual[0]),cfg['max_reverse_mps'])

    def test_nav2_diagonal_escape_uses_actual_swept_body_and_hard_stops(self):
        from mediassist.autonomous_mapping import nav2_assist
        cfg=settings();cfg.update(speed_mps=.18,angular_rps=1.2,stop_margin_m=.02,
            reverse_enabled=True,max_reverse_mps=.05,include_points=True,
            footprint=dict(front=.109,rear=.104,left=.086,right=.086))
        desired=(-.012,-.04,0.)
        # The point is just beyond the front face. This diagonal moves away;
        # the old along/cross bounding rectangle falsely treated it as contact.
        view={**CLEAR,'nearest_lidar_m':.14,'obstacle_points':[(.13,-.05)]}
        self.assertEqual(nav2_assist(desired,view,cfg,.05),desired)
        for changed,age in (({**view,'valid':False},.05),(view,.41),
                            ({**view,'nearest_lidar_m':.04},.05),
                            ({**view,'obstacle_points':[(.1,0.)]},.05)):
            with self.subTest(view=changed,age=age):
                self.assertEqual(nav2_assist(desired,changed,cfg,age),(0.,0.,0.))

    def test_near_rear_still_allows_forward_at_the_independent_gate(self):
        from mediassist.motion_braking import limit_velocity
        cfg=settings();cfg.update(include_points=True,stop_margin_m=.02)
        view=dict(valid=True,nearest_lidar_m=.27,rotation_clear=False,obstacle_points=[(-.27,0.),(1.,0.)])
        forward,_=limit_velocity((.1,0.,.3),view,.01,cfg)
        reverse,_=limit_velocity((-.2,0.,0.),view,.01,cfg)
        self.assertGreater(forward[0],0.);self.assertGreater(forward[2],0.)
        self.assertLess(reverse[0],0.);self.assertLess(abs(reverse[0]),.2)
    def setUp(self):
        self.auto=AutoMapper(settings())
        self.message=dict(action='START',runId=RUN,maxDurationSec=180,stopOnReturn=False)

    def start(self):self.auto.accept(self.message,0.,POSE,.9)
    def current(self,t,**kwargs):
        return self.auto.current(t,kwargs.pop('view',CLEAR),kwargs.pop('age',.01),kwargs.pop('pose',POSE),kwargs.pop('allowed',True),**kwargs)

    def test_configuration_requires_measured_geometry_and_finite_bounds(self):
        self.assertFalse(configuration({})['enabled'])
        for value in ({'enabled':True},{'enabled':True,'footprint':dict(front=float('nan'),rear=.2,left=.2,right=.2)}, {'speed_mps':float('inf')}):
            with self.assertRaises(StepError):configuration({'autonomy':value})

    def test_start_renew_and_stop_do_not_restart_finished_run(self):
        self.start();self.assertGreater(self.current(.1)[0],0)
        self.auto.accept({**self.message,'action':'RENEW'},.5,POSE,.9)
        self.assertGreater(self.current(1.)[0],0)
        self.assertEqual(self.current(1.41),(0.,0.))
        self.assertEqual(self.auto.reason,'CONTROL_LEASE_EXPIRED')
        for action in ('RENEW','START'):
            with self.assertRaises(StepError):self.auto.accept({**self.message,'action':action},1.5,POSE,.9)

    def test_duplicate_start_does_not_reset_total_timer_and_options_cannot_change(self):
        self.start();self.auto.accept(self.message,.4,POSE,.9)
        self.assertEqual(self.auto.start_at,0.)
        with self.assertRaises(StepError):self.auto.accept({**self.message,'action':'RENEW','stopOnReturn':True},.5,POSE,.9)

    def test_stop_works_after_sensor_failure_without_sensors(self):
        self.start();self.current(.1,view={'valid':False,'reason':'LIDAR_INVALID'})
        self.assertEqual(self.auto.reason,'LIDAR_INVALID')
        self.auto.accept({**self.message,'action':'STOP'},.2,None,0.)
        self.assertEqual(self.auto.reason,'LIDAR_INVALID')
        self.assertFalse(self.auto.status(.3)['coverage_complete'])

    def test_time_limit_sensor_gate_pose_and_connection_failures_stop(self):
        for args,reason in [({'age':1.},'LIDAR_STALE'),
                            ({'allowed':False},'NOT_READY'),({'gate':{'reason':'SIDE_OBSTACLE'}},'GATE_SIDE_OBSTACLE'),
                            ({'gate':[]},'GATE_INVALID_STATUS'),({'pose':{**POSE,'x_m':2}},'MAP_POSE_JUMP')]:
            self.setUp();self.start();self.assertEqual(self.current(.1,**args),(0.,0.));self.assertEqual(self.auto.reason,reason)

    def test_frontier_coverage_dip_waits_for_three_distinct_good_scans_and_clear_gate(self):
        self.auto.cfg.update(exploration_mode='frontier',frontier_controller='nav2')
        self.start()
        incomplete={'valid':False,'reason':'LIDAR_COVERAGE_NOT_READY','scan_stamp_ns':10}
        gate={'reason':'BRAKING_SCAN_NOT_READY'}
        self.assertEqual(self.current(.1,view=incomplete,gate=gate),(0.,0.))
        self.assertEqual(self.auto.reason,'WAITING_FOR_LIDAR_COVERAGE')
        for now,stamp in ((.2,11),(.25,11),(.3,12),(.4,13)):
            self.assertEqual(self.current(now,view={**CLEAR,'scan_stamp_ns':stamp},gate=gate),(0.,0.))
        self.assertGreater(self.current(.45,view={**CLEAR,'scan_stamp_ns':13},gate={'reason':'NO_LEASE'})[0],0.)
        self.assertIsNone(self.auto.scan_hold_at)

    def test_frontier_stale_scan_holds_wheels_and_requires_fresh_frames(self):
        self.auto.cfg.update(exploration_mode='frontier',frontier_controller='nav2')
        self.start()
        self.assertEqual(self.current(.1,view={**CLEAR,'scan_stamp_ns':10},age=.41),(0.,0.))
        self.assertEqual(self.auto.reason,'WAITING_FOR_LIDAR_REFRESH')
        self.assertEqual(self.auto.phase,'RUNNING')
        for now,stamp in ((.2,11),(.25,11),(.3,12)):
            self.assertEqual(self.current(now,view={**CLEAR,'scan_stamp_ns':stamp}),(0.,0.))
        self.assertGreater(self.current(.4,view={**CLEAR,'scan_stamp_ns':13})[0],0.)
        self.assertIsNone(self.auto.scan_hold_at)
        self.assertEqual(self.current(.5,view={**CLEAR,'scan_stamp_ns':13},age=1.01),(0.,0.))
        self.assertEqual(self.auto.reason,'LIDAR_STALE')

    def test_frontier_coverage_hold_does_not_relax_hard_stop_conditions(self):
        incomplete={'valid':False,'reason':'LIDAR_COVERAGE_NOT_READY','scan_stamp_ns':10}
        for changes,time_after,reason in (({'view':incomplete},.72,'LIDAR_COVERAGE_NOT_READY'),
                ({'age':.41},.3,'LIDAR_STALE'),({'gate':{'reason':'SOS_MEDIA_HOLD'}},.3,'GATE_SOS_MEDIA_HOLD'),
                ({'view':{**CLEAR,'nearest_lidar_m':.03}},.3,'LIDAR_OBSTACLE_WITHIN_10CM'),
                ({},.95,'CONTROL_LEASE_EXPIRED')):
            with self.subTest(reason=reason):
                self.setUp();self.auto.cfg.update(exploration_mode='frontier',frontier_controller='nav2')
                self.start();self.current(.1,view=incomplete)
                self.assertEqual(self.current(time_after,**changes),(0.,0.))
                self.assertEqual(self.auto.reason,reason)
        self.setUp();self.message['maxDurationSec']=10;self.start()
        for i in range(1,21):self.auto.accept({**self.message,'action':'RENEW'},i*.5,POSE,.9)
        self.current(10.1);self.assertEqual(self.auto.reason,'TIME_LIMIT')

    def test_brief_pose_loss_holds_the_current_run_until_tf_is_stable(self):
        self.start()
        self.assertGreater(self.current(.10)[0], 0.)
        self.assertEqual(self.current(.20, pose=None), (0., 0.))
        self.assertEqual(self.auto.reason, 'WAITING_FOR_MAPPING_POSE')
        self.assertEqual(self.auto.phase, 'RUNNING')
        self.auto.accept({**self.message, 'action': 'RENEW'}, .30, None, .9)
        self.assertEqual(self.current(.35), (0., 0.))
        self.assertEqual(self.current(.45), (0., 0.))
        self.assertGreater(self.current(.55)[0], 0.)
        self.assertEqual(self.auto.start_at, 0.)

    def test_persistent_pose_loss_and_lease_loss_end_the_run(self):
        self.start()
        self.current(.10, pose=None)
        self.auto.accept({**self.message, 'action': 'RENEW'}, .70, None, .9)
        self.assertEqual(self.current(1.12, pose=None), (0., 0.))
        self.assertEqual(self.auto.reason, 'MAPPING_POSE_NOT_READY')
        self.setUp()
        self.start()
        self.current(.10, pose=None)
        self.assertEqual(self.current(.91), (0., 0.))
        self.assertEqual(self.auto.reason, 'CONTROL_LEASE_EXPIRED')

    def test_clear_corridor_turn_choice_and_rotation_envelope(self):
        self.start()
        x,z=self.current(.1,view={**CLEAR,'front_m':.35,'left_m':2.,'right_m':1.})
        self.assertEqual(x,0);self.assertGreater(z,0)
        self.assertEqual(self.current(.2,view={**CLEAR,'front_m':.35,'rotation_clear':False}),(0.,0.))
        self.assertEqual(self.auto.reason,'ROTATION_ENVELOPE_BLOCKED')

    def test_return_requires_departure_time_travel_and_heading(self):
        self.auto.cfg['stop_on_return']=True
        self.start();self.current(.1)
        self.assertTrue(self.auto.stop_on_return)
        self.assertEqual(self.auto.phase,'RUNNING')
        self.auto.cfg['min_return_sec']=.1;self.auto.cfg['min_return_travel_m']=1.
        for i in range(1,17):
            t=i*.2;self.auto.accept({**self.message,'action':'RENEW'},t,POSE,.9)
            x=i*.1 if i<=8 else (16-i)*.1
            self.current(t,pose={**POSE,'x_m':x})
            if self.auto.phase=='STOPPED':break
        self.assertEqual(self.auto.reason,'RETURNED_TO_START')
        self.assertFalse(self.auto.status(100)['coverage_complete'])

    def test_frontier_crossing_start_does_not_finish_before_coverage(self):
        for controller in ('nav2','reactive'):
            with self.subTest(controller=controller):
                self.setUp()
                self.auto.cfg.update(exploration_mode='frontier',frontier_controller=controller,
                                     stop_on_return=True,min_return_sec=.1,min_return_travel_m=1.)
                self.start()
                for i in range(1,17):
                    now=i*.2
                    self.auto.accept({**self.message,'action':'RENEW'},now,POSE,.9)
                    x=i*.1 if i<=8 else (16-i)*.1
                    self.current(now,pose={**POSE,'x_m':x},hold=True)
                self.assertGreater(self.auto.travel,1.)
                self.assertTrue(self.auto.departed)
                self.assertEqual(self.auto.phase,'RUNNING')
                self.assertFalse(self.auto.status(3.2)['coverage_complete'])

    def test_nav2_returns_after_coverage_without_requiring_final_yaw(self):
        self.auto.cfg.update(exploration_mode='frontier',frontier_controller='nav2',
                             stop_on_return=True)
        self.start()
        far={**POSE,'x_m':.8}
        self.auto.departed=True
        self.assertEqual(self.auto.complete_frontier_coverage(far,True),(0.,0.))
        self.assertTrue(self.auto.returning)
        self.assertEqual(self.auto.reason,'RETURNING_TO_START')
        self.assertFalse(self.auto.status(.1)['coverage_complete'])
        self.assertEqual(self.current(.2,pose={**POSE,'yaw_rad':math.pi},hold=True),(0.,0.))
        self.assertEqual(self.auto.reason,'COVERAGE_COMPLETE')
        self.assertTrue(self.auto.status(.2)['coverage_complete'])

    def test_returning_still_stops_if_the_scan_or_control_lease_is_stale(self):
        for kwargs,now,reason in (({'age':.8},.2,'LIDAR_STALE'),({},1.,'CONTROL_LEASE_EXPIRED')):
            self.setUp()
            self.auto.cfg.update(exploration_mode='frontier',frontier_controller='nav2',stop_on_return=True)
            self.start()
            self.auto.departed=True
            self.auto.complete_frontier_coverage({**POSE,'x_m':.8},True)
            self.current(now,**kwargs)
            self.assertEqual(self.auto.reason,reason)
            self.assertFalse(self.auto.status(now)['coverage_complete'])

    def test_scan_geometry_coverage_inf_and_obstacles(self):
        scan=SimpleNamespace(angle_min=-math.pi,angle_increment=math.tau/360,range_min=.05,range_max=8.,ranges=[float('inf')]*360)
        self.assertTrue(scan_view(scan,(.05,0,0),settings())['valid'])
        scan.ranges[180]=.55
        view=scan_view(scan,(0.,0.,0.),settings())
        self.assertAlmostEqual(view['front_m'],.35);self.assertTrue(view['rotation_clear'])
        scan.ranges[180]=.25
        self.assertFalse(scan_view(scan,(0,0,0),settings())['rotation_clear'])
        scan.ranges=[float('nan')]*360
        self.assertFalse(scan_view(scan,(0,0,0),settings())['valid'])
        scan.ranges=[float('inf')]*180
        self.assertFalse(scan_view(scan,(0,0,0),settings())['valid'])

    def test_rear_hit_is_not_a_front_obstacle_but_still_blocks_rotation(self):
        scan=SimpleNamespace(angle_min=-math.pi,angle_increment=math.tau/360,range_min=.05,range_max=8.,ranges=[float('inf')]*360)
        scan.ranges[0]=.15
        view=scan_view(scan,(0,0,0),settings())
        self.assertGreater(view['front_m'],1.)
        self.assertFalse(view['rotation_clear'])
        self.assertAlmostEqual(view['nearest_lidar_m'],.15)
        scan.ranges[0]=float('inf');scan.ranges[180]=.25
        self.assertAlmostEqual(scan_view(scan,(0,0,0),settings())['front_m'],.05)

    def test_ten_centimetres_stops_from_any_direction_even_during_plan_hold(self):
        for index in (0,90,180,270):
            self.setUp();self.start()
            scan=SimpleNamespace(angle_min=-math.pi,angle_increment=math.tau/360,range_min=.05,range_max=8.,ranges=[float('inf')]*360)
            scan.ranges[index]=.10
            view=scan_view(scan,(.03,-.01,.8),settings())
            self.assertEqual(self.current(.1,view=view,hold=True),(0.,0.))
            self.assertEqual(self.auto.reason,'LIDAR_OBSTACLE_WITHIN_10CM')
            self.assertFalse(self.auto.status(.1)['coverage_complete'])
        self.setUp();self.start()
        self.assertGreater(self.current(.1,view={**CLEAR,'nearest_lidar_m':.101})[0],0.)

    def test_invalid_returns_are_not_counted_as_valid_nearby_obstacles(self):
        scan=SimpleNamespace(angle_min=-math.pi,angle_increment=math.tau/360,range_min=.05,range_max=8.,ranges=[float('inf')]*360)
        scan.ranges[:5]=[.01,-1.,float('nan'),float('-inf'),9.]
        view=scan_view(scan,(0,0,0),settings())
        self.assertTrue(view['valid']);self.assertEqual(view['nearest_lidar_m'],8.)
        scan.ranges=[float('nan')]*360
        self.assertFalse(scan_view(scan,(0,0,0),settings())['valid'])

    def test_articulated_trailer_uses_only_forward_arc_and_stops_if_no_clear_arc(self):
        self.auto.cfg['vehicle']='articulated';self.start()
        x,z=self.current(.1,view={**CLEAR,'front_m':.35,'arc_left_clear':True,'arc_right_clear':False})
        self.assertGreater(x,0);self.assertGreater(z,0)
        self.assertGreaterEqual(x/abs(z),self.auto.cfg['min_turn_radius_m'])
        self.assertEqual(self.current(.2,view={**CLEAR,'front_m':.35,'arc_left_clear':False,'arc_right_clear':False}),(0.,0.))
        self.assertEqual(self.auto.reason,'TRAILER_FORWARD_ARC_BLOCKED')

    def test_schema_bounds_new_lane_and_keeps_old_manual(self):
        from datetime import datetime,timezone,timedelta
        now=datetime.now(timezone.utc)
        m=dict(messageType='MAPPING_CONTROL',robotId=RUN,transportSessionId=RUN,jobId=RUN,mappingSessionId=RUN,
               commandId=RUN,sequenceNo=1,issuedAt=now.isoformat(),expiresAt=(now+timedelta(seconds=1)).isoformat(),
               linearX=.05,angularZ=0.,durationMs=900)
        self.assertTrue(VALIDATOR.is_valid(m))
        m.update(linearX=0.,autonomy=self.message)
        self.assertTrue(VALIDATOR.is_valid(m))
        m['autonomy']={**self.message,'maxDurationSec':601}
        self.assertFalse(VALIDATOR.is_valid(m))


class MappingIntegrationTests(unittest.IsolatedAsyncioTestCase):
    def manager(self):
        import test_gamepad as fixtures
        from unittest.mock import Mock
        fixture=fixtures.MappingTests()
        item=fixture.manager()
        item.auto=AutoMapper(settings());item.auto_selected=False
        item.cfg['max_map_age_sec']=10
        item.persist=Mock();item.grid=({},10.);item.revision=1
        item.auto_scan=(CLEAR,10.)
        item.adapter.telemetry=lambda:{'odom_speed':{'age_sec':.01},
            'map_pose':{'fresh':True,'value':{**POSE,'map_id':None,'mapping_session_id':item.state['session_id']}},
            'gate':{'value':'{"reason":"CLEAR"}'}}
        return item,fixture

    async def test_partial_scan_can_start_and_renew_but_only_three_good_scans_release_wheels(self):
        from unittest.mock import AsyncMock, Mock, patch
        from mediassist.autonomous_mapping import track_coverage_recovery
        from mediassist.frontier_mapping import FrontierWorker
        from mediassist.mapping_navigator import MappingNavigator
        item,fixture=self.manager()
        item.auto.cfg.update(exploration_mode='frontier',frontier_controller='nav2')
        item.exploration=FrontierWorker(item.auto.cfg)
        item.exploration.poll=Mock(return_value=(None,None))
        item.navigator=MappingNavigator(item.adapter,item.exploration)
        item.navigator.target={'x_m':1.}
        item.navigator.stop=AsyncMock()
        item.navigator.tick=AsyncMock(return_value=((.10,0.,0.),'FOLLOW_FRONTIER_NAV2'))
        item.adapter.node.get_logger=Mock()
        options=dict(action='START',runId=RUN,maxDurationSec=180,stopOnReturn=False)
        def frame(index,valid):
            now=10+index*.1
            view=({**CLEAR,'obstacle_points':[],'nearest_lidar_m':2.} if valid>=80 else
                  dict(valid=False,reason='LIDAR_COVERAGE_NOT_READY',samples=100,valid_samples=valid))
            view['scan_stamp_ns']=round(now*1e9)
            track_coverage_recovery(view,item.auto_scan[0],.4)
            item.auto_scan=view,now
            return now
        def twist():
            return SimpleNamespace(linear=SimpleNamespace(x=0.,y=0.,z=0.),angular=SimpleNamespace(z=0.))
        ratios=[60,79,80,81,78,80,80,60,79,80,80,79,80,80,80]
        item.adapter.clear_navigation_velocity=Mock()
        with patch('mediassist.mapping.time.monotonic') as clock, patch.dict(sys.modules,{
                'geometry_msgs.msg': SimpleNamespace(Twist=twist)}):
            for i,ratio in enumerate(ratios):
                clock.return_value=frame(i,ratio)
                if i%4==0:
                    options['action']='START' if i==0 else 'RENEW'
                    packet=fixture.stop_packet(sequenceNo=i+1,durationMs=900,autonomy=dict(options))
                    item.receive_control(packet,packet['transportSessionId'],True,True)
                await item.tick(True,True)
                self.assertEqual((item.auto.phase,item.auto.run_id),('RUNNING',RUN))
                moving=item.adapter.lease_message.call_args.args[0]
                self.assertEqual(moving,i==len(ratios)-1)
                if not moving:self.assertEqual(item.velocity.publish.call_args.args[0].linear.x,0.)
            item.navigator.stop.assert_not_awaited()
            item.navigator.tick.assert_awaited_once()

    async def test_pose_hold_revokes_motion_and_accepts_renewal(self):
        import sys
        from types import SimpleNamespace as NS
        from unittest.mock import Mock, patch
        item, fixture = self.manager()
        packet = fixture.stop_packet(durationMs=900, autonomy=dict(
            action='START', runId=RUN, maxDurationSec=180, stopOnReturn=False))
        telemetry = item.adapter.telemetry()
        item.adapter.node.get_logger = Mock()
        def twist():
            return NS(linear=NS(x=0., y=0., z=0.), angular=NS(x=0., y=0., z=0.))
        with patch('mediassist.mapping.time.monotonic', return_value=10.), patch.dict(sys.modules, {
                'geometry_msgs.msg': NS(Twist=twist)}):
            item.receive_control(packet, packet['transportSessionId'], True, True)
            await item.tick(True, True)
            self.assertTrue(item.adapter.lease_message.call_args.args[0])
            item.adapter.telemetry = lambda: {**telemetry, 'map_pose': {'fresh': False}}
            await item.tick(True, True)
            self.assertEqual(item.auto.reason, 'WAITING_FOR_MAPPING_POSE')
            self.assertEqual(item.velocity.publish.call_args.args[0].linear.x, 0.)
            self.assertFalse(item.adapter.lease_message.call_args.args[0])
            renewal = fixture.stop_packet(sequenceNo=2, durationMs=900,
                                          autonomy={**packet['autonomy'], 'action': 'RENEW'})
            item.receive_control(renewal, packet['transportSessionId'], True, True)
            self.assertEqual(item.auto.phase, 'RUNNING')

    async def test_active_nav2_goal_keeps_moving_while_next_frontier_is_pending(self):
        from types import SimpleNamespace as NS
        from unittest.mock import AsyncMock, Mock, patch
        from mediassist.mapping_navigator import MappingNavigator
        from mediassist.frontier_mapping import FrontierWorker
        item,_=self.manager()
        item.auto.cfg.update(exploration_mode='frontier',frontier_controller='nav2')
        options=dict(action='START',runId=RUN,maxDurationSec=180,stopOnReturn=False)
        item.auto.accept(options,10.,POSE,.9);item.auto_selected=True
        item.auto_scan=({**CLEAR,'nearest_lidar_m':3.,'obstacle_points':[]},10.)
        item.exploration=FrontierWorker(item.auto.cfg)
        item.exploration.poll=Mock(return_value=(None,None))
        item.navigator=MappingNavigator(item.adapter,item.exploration)
        item.navigator.target={'x_m':1.}
        item.navigator.stop=AsyncMock()
        item.navigator.tick=AsyncMock(return_value=((.10,0.,0.),'FOLLOW_FRONTIER_NAV2'))
        item.adapter.node.get_logger=Mock()
        def twist():return NS(linear=NS(x=0.,y=0.,z=0.),angular=NS(x=0.,y=0.,z=0.))
        with patch('mediassist.mapping.time.monotonic',return_value=10.),patch.dict(sys.modules,{'geometry_msgs.msg':NS(Twist=twist)}):
            await item.tick(True,True)
        item.navigator.tick.assert_awaited_once_with({},POSE | {'map_id':None,'mapping_session_id':item.state['session_id']},10.)
        item.navigator.stop.assert_not_awaited()
        self.assertGreater(item.velocity.publish.call_args.args[0].linear.x,0.)

    async def test_mapping_escape_lease_carries_only_the_checked_published_velocity(self):
        from types import SimpleNamespace as NS
        from unittest.mock import Mock, patch
        from mediassist.mapping_control import HolonomicRamp
        from mediassist.mapping_navigator import MappingNavigator
        from mediassist.frontier_mapping import FrontierWorker
        item,_=self.manager()
        item.auto.cfg.update(exploration_mode='frontier',frontier_controller='nav2',stop_margin_m=.01)
        options=dict(action='START',runId=RUN,maxDurationSec=180,stopOnReturn=False)
        item.auto.accept(options,10.,POSE,.9);item.auto_selected=True
        item.grid=(dict(width=100,height=100,resolution=.02,origin=[-1.,-1.,0.],data=bytes(10000)),10.)
        item.auto_scan=({**CLEAR,'nearest_lidar_m':.208,'obstacle_points':[(.208,0.)]},10.)
        item.exploration=FrontierWorker(item.auto.cfg)
        item.exploration.poll=Mock(return_value=(None,None))
        item.navigator=MappingNavigator(item.adapter,item.exploration)
        item.navigator.side=object()
        item.navigator.sideways_velocity=Mock(return_value=(-.10,0.,0.))
        item.holonomic_ramp=HolonomicRamp()
        item.holonomic_ramp.value=(-.10,0.,0.);item.holonomic_ramp.at=9.95
        item.adapter.node.get_logger=Mock()
        def twist():return NS(linear=NS(x=0.,y=0.,z=0.),angular=NS(x=0.,y=0.,z=0.))
        with patch('mediassist.mapping.time.monotonic',return_value=10.),patch.dict(sys.modules,{'geometry_msgs.msg':NS(Twist=twist)}):
            await item.tick(True,True)
            sent=item.velocity.publish.call_args.args[0]
            self.assertEqual((sent.linear.x,sent.linear.y,sent.angular.z),(-.10,0.,0.))
            self.assertEqual(item.adapter.lease_message.call_args.kwargs,
                             {'mapping_escape_velocity':(-.10,0.,0.)})
            # A physical contact cannot retain the lease for the previous command.
            item.auto_scan=({**CLEAR,'nearest_lidar_m':.20,'obstacle_points':[(.20,0.)]},10.)
            await item.tick(True,True)
            self.assertFalse(item.adapter.lease_message.call_args.args[0])
            self.assertFalse(item.adapter.lease_message.call_args.kwargs)

    async def test_coverage_hold_revokes_the_motion_lease_with_a_latched_nav2_goal(self):
        from types import SimpleNamespace as NS
        from unittest.mock import AsyncMock, Mock, patch
        from mediassist.frontier_mapping import FrontierWorker
        from mediassist.mapping_navigator import MappingNavigator
        item,fixture=self.manager()
        item.auto.cfg.update(exploration_mode='frontier',frontier_controller='nav2')
        item.exploration=FrontierWorker(item.auto.cfg)
        item.exploration.poll=Mock(return_value=(None,None))
        item.navigator=MappingNavigator(item.adapter,item.exploration)
        item.navigator.target={'x_m':1.}
        item.navigator.stop=AsyncMock()
        item.navigator.tick=AsyncMock()
        item.adapter.node.get_logger=Mock()
        packet=fixture.stop_packet(durationMs=900,autonomy=dict(action='START',runId=RUN,maxDurationSec=180,stopOnReturn=False))
        def twist():return NS(linear=NS(x=0.,y=0.,z=0.),angular=NS(x=0.,y=0.,z=0.))
        with patch('mediassist.mapping.time.monotonic',return_value=10.),patch.dict(sys.modules,{'geometry_msgs.msg':NS(Twist=twist)}):
            item.receive_control(packet,packet['transportSessionId'],True,True)
            item.auto_scan=({'valid':False,'reason':'LIDAR_COVERAGE_NOT_READY','scan_stamp_ns':10},10.)
            await item.tick(True,True)
            self.assertEqual(item.auto.reason,'WAITING_FOR_LIDAR_COVERAGE')
            self.assertEqual(item.velocity.publish.call_args.args[0].linear.x,0.)
            self.assertFalse(item.adapter.lease_message.call_args.args[0])
            item.navigator.tick.assert_not_awaited()
            item.navigator.stop.assert_not_awaited()
            renewal=fixture.stop_packet(sequenceNo=2,durationMs=900,autonomy={**packet['autonomy'],'action':'RENEW'})
            item.receive_control(renewal,packet['transportSessionId'],True,True)
            other=fixture.stop_packet(sequenceNo=3,durationMs=900,autonomy={**packet['autonomy'],
                                                                            'runId':'22222222-2222-4222-8222-222222222222'})
            with self.assertRaisesRegex(StepError,'AUTONOMY_LIDAR_NOT_READY'):
                item.receive_control(other,packet['transportSessionId'],True,True)

    async def test_start_tick_stop_and_terminal_latch_share_one_motion_publisher(self):
        import sys
        from unittest.mock import patch
        from types import SimpleNamespace as NS
        item,fixture=self.manager()
        packet=fixture.stop_packet(durationMs=900,autonomy=dict(action='START',runId=RUN,maxDurationSec=180,stopOnReturn=False))
        def twist():return NS(linear=NS(x=0.,y=0.,z=0.),angular=NS(x=0.,y=0.,z=0.))
        with patch('mediassist.mapping.time.monotonic',return_value=10.),patch.dict(sys.modules,{
                'geometry_msgs.msg':NS(Twist=twist),'std_msgs.msg':NS(String=lambda **kw:NS(**kw))}):
            item.receive_control(packet,packet['transportSessionId'],True,True)
            self.assertEqual(set(item.auto.start_pose),{'x_m','y_m','yaw_rad'})
            await item.tick(True,True)
            self.assertTrue(item.auto_selected)
            self.assertGreater(item.velocity.publish.call_args.args[0].linear.x,0.)
            self.assertTrue(item.adapter.lease_message.call_args.args[0])
            item.auto.stop('TIME_LIMIT')
            await item.tick(True,True)
            self.assertEqual(item.velocity.publish.call_args.args[0].linear.x,0.)
            self.assertFalse(item.adapter.lease_message.call_args.args[0])
            self.assertTrue(item.auto_selected,'A terminal run cannot fall back to held joystick input')
            item.receive_control(fixture.stop_packet(sequenceNo=2),packet['transportSessionId'],False,False)
            self.assertFalse(item.auto_selected)
            self.assertEqual(item.auto.reason,'TIME_LIMIT')

    async def test_stale_map_or_joystick_override_stops_auto_without_auto_resume(self):
        import sys
        from unittest.mock import patch
        from types import SimpleNamespace as NS
        for cause in ('map','joystick'):
            item,fixture=self.manager()
            item.auto.accept(dict(action='START',runId=RUN,maxDurationSec=180,stopOnReturn=False),10.,POSE,.9)
            item.auto_selected=True
            if cause=='map':item.grid=({},1.)
            else:item.gamepad.axes=(1.,0.)
            with patch('mediassist.mapping.time.monotonic',return_value=10.1),patch.dict(sys.modules,{
                'geometry_msgs.msg':NS(Twist=lambda:NS(linear=NS(x=0.,y=0.,z=0.),angular=NS(x=0.,y=0.,z=0.))),
                'std_msgs.msg':NS(String=lambda **kw:NS(**kw))}):
                await item.tick(True,True)
            self.assertEqual(item.auto.reason,'MAPPING_MAP_STALE' if cause=='map' else 'GAMEPAD_OVERRIDE')
            self.assertEqual(item.velocity.publish.call_args.args[0].linear.x,0.)

    async def test_blocked_frontier_plan_holds_and_reports_map_cause_before_reactive_front_check(self):
        from unittest.mock import Mock,patch
        item,_=self.manager()
        item.auto.cfg['exploration_mode']='frontier'
        item.auto.accept(dict(action='START',runId=RUN,maxDurationSec=180,stopOnReturn=False),10.,POSE,.9)
        item.auto_selected=True
        item.auto_scan=({**CLEAR,'front_m':-.1,'nearest_lidar_m':.2},10.)
        item.exploration=Mock()
        item.exploration.poll.return_value=({'state':'BLOCKED','reason':'ROBOT_FOOTPRINT_NOT_CLEAR_IN_MAP'},None)
        item.auto_status=Mock(return_value={})
        def twist():return SimpleNamespace(linear=SimpleNamespace(x=0.,y=0.,z=0.),angular=SimpleNamespace(x=0.,y=0.,z=0.))
        with patch('mediassist.mapping.time.monotonic',return_value=10.1),patch.dict(sys.modules,{
                'geometry_msgs.msg':SimpleNamespace(Twist=twist)}):
            await item.tick(True,True)
        self.assertEqual(item.auto.reason,'ROBOT_FOOTPRINT_NOT_CLEAR_IN_MAP')
        self.assertEqual(item.velocity.publish.call_args.args[0].linear.x,0.)
        self.assertFalse(item.adapter.lease_message.call_args.args[0])

    async def test_unknown_under_body_waits_for_new_map_mid_run_but_has_a_bounded_stop(self):
        from unittest.mock import Mock,patch
        from mediassist.frontier_mapping import FrontierWorker
        item,_=self.manager()
        item.auto.cfg['exploration_mode']='frontier'
        options=dict(action='START',runId=RUN,maxDurationSec=180,stopOnReturn=False)
        item.auto.accept(options,10.,POSE,.9);item.auto_selected=True
        item.exploration=FrontierWorker(item.auto.cfg)
        item.exploration.poll=Mock(return_value=({'state':'BLOCKED',
            'reason':'ROBOT_FOOTPRINT_NOT_CLEAR_IN_MAP','seed_block_kind':'unknown'},None))
        item.auto_status=Mock(return_value={})
        def twist():return SimpleNamespace(linear=SimpleNamespace(x=0.,y=0.,z=0.),angular=SimpleNamespace(x=0.,y=0.,z=0.))
        renew_at=10.
        for now,expected in ((70.,'WAITING_FOR_MAP_AROUND_BODY'),(77.9,'WAITING_FOR_MAP_AROUND_BODY'),
                             (78.1,'ROBOT_FOOTPRINT_NOT_CLEAR_IN_MAP')):
            while renew_at<now:
                renew_at=min(now,renew_at+.5)
                item.auto.accept({**options,'action':'RENEW'},renew_at,POSE,.9)
            item.grid=({},now);item.auto_scan=(CLEAR,now)
            with patch('mediassist.mapping.time.monotonic',return_value=now),patch.dict(sys.modules,{
                    'geometry_msgs.msg':SimpleNamespace(Twist=twist)}):
                await item.tick(True,True)
            self.assertEqual(item.auto.reason,expected)
            sent=item.velocity.publish.call_args.args[0]
            self.assertEqual((sent.linear.x,sent.linear.y,sent.angular.z),(0.,0.,0.))
        self.assertEqual(item.auto.phase,'STOPPED')


if __name__=='__main__':unittest.main()
