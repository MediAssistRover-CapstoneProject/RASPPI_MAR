"""Cargo escape and directional swept braking. No ROS nodes, network or motors."""
import asyncio
import math
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, AsyncMock, patch
from types import SimpleNamespace as N
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'pi')]
from mediassist.contracts import StepError
from mediassist.cargo_recovery import CargoRecovery, maneuver_points, maneuver_clear, turn_options, padding_escape_clear, blocked_motion_reason, cached_body_clear
from mediassist.motion_braking import limit_velocity, swept_turn_clear

BODY=dict(front=.109,rear=.204,left=.086,right=.086)
PROFILE=dict(vehicle='rigid',footprint=BODY,stop_margin_m=.02,scan_max_age_sec=.4,
             lidar_stop_distance_m=.05,speed_mps=.6)


class SweepTests(unittest.TestCase):
    def test_final_gate_allows_only_slow_straight_escape_from_existing_padding(self):
        body=dict(front=.109,rear=.104,left=.086,right=.086)
        profile={**PROFILE,'footprint':body,'stop_margin_m':.01}
        view=dict(valid=True,nearest_lidar_m=.114,obstacle_points=[(.114,0.)])
        escaped,reason=limit_velocity((-.04,0.,0.),view,.05,profile)
        self.assertEqual(escaped,(-.04,0.,0.));self.assertEqual(reason,'LIDAR_PADDING_ESCAPE')
        for velocity in ((.04,0.,0.),(0.,.04,0.),(-.1,0.,0.),(-.04,0.,.2)):
            with self.subTest(velocity=velocity):self.assertEqual(limit_velocity(velocity,view,.05,profile)[0],(0.,0.,0.))
        for change,age in (({'obstacle_points':[(.109,0.)]},.05),({'obstacle_points':[(.114,0.),(-.11,0.)]},.05),
                           ({'obstacle_points':[(.114,0.),(-.135,0.)]},.4),({},.41)):
            actual,_=limit_velocity((-.04,0.,0.),{**view,**change},age,profile)
            if change.get('obstacle_points')==[(.114,0.),(-.135,0.)]:
                self.assertGreater(abs(actual[0]),0.);self.assertLess(abs(actual[0]),.04)
            else:self.assertEqual(actual,(0.,0.,0.))

    def test_diagonal_escape_uses_actual_swept_rectangle_and_still_blocks_an_intersection(self):
        body=dict(front=.109,rear=.104,left=.086,right=.086)
        profile={**PROFILE,'footprint':body}
        for point,allowed in (((.13,-.05),True),((.10,-.10),False)):
            view=dict(valid=True,nearest_lidar_m=math.hypot(*point),rotation_clear=False,obstacle_points=[point])
            limited,_=limit_velocity((-.012,-.04,0.),view,.05,profile)
            self.assertEqual(any(limited),allowed)

    def test_free_space_cache_matches_exact_geometry_and_never_hides_changed_or_unknown_cells(self):
        from mediassist.footprint import body_clear
        grid=dict(width=120,height=120,resolution=.025,origin=[0.,0.,.1],data=bytes(14400))
        for value in (0,100,255):
            raw=bytearray(14400);raw[60*120+64]=value;grid['data']=bytes(raw)
            for x,y,yaw in ((1.5,1.5,0.),(1.5,1.5,.7),(.01,.01,0.)):
                pose=dict(x_m=x,y_m=y,yaw_rad=yaw)
                self.assertEqual(cached_body_clear(grid,pose,BODY),body_clear(grid,pose,BODY))

    def test_long_opposite_turn_is_not_wrapped_back_to_the_blocked_short_arc(self):
        origin=dict(x_m=1.,y_m=1.,yaw_rad=0.)
        short,long=turn_options(0.,1.)
        self.assertAlmostEqual(short,1.);self.assertAlmostEqual(long,1.-2*math.pi)
        points=maneuver_points(origin,0.,1.,turn_delta=long)
        self.assertLess(points[-1][2],-math.pi)
        self.assertTrue(all(b[2]<=a[2] for a,b in zip(points,points[1:])))

    def test_padding_escape_moves_away_without_crossing_a_physical_or_new_obstacle(self):
        grid=dict(width=100,height=100,resolution=.02,origin=[0.,0.,0.],data=bytes(10000))
        origin=dict(x_m=1.,y_m=1.,yaw_rad=0.)
        points=maneuver_points(origin,.06,0.)
        obstacle=[(1.12,1.)]
        self.assertFalse(maneuver_clear(grid,points,BODY,obstacle))
        self.assertTrue(padding_escape_clear(grid,points,BODY,obstacle))
        self.assertFalse(padding_escape_clear(grid,maneuver_points(origin,-.06,0.),BODY,obstacle))
        self.assertFalse(padding_escape_clear(grid,points,BODY,obstacle+[(.77,1.)]))
        self.assertFalse(padding_escape_clear(grid,maneuver_points(origin,0.,1.),BODY,obstacle))
        zones=Mock();zones.validate_path.side_effect=StepError('NAVIGATION_PATH_INTERSECTS_KEEPOUT')
        self.assertFalse(padding_escape_clear(grid,points,BODY,obstacle,zones))

    def test_padding_escape_cannot_clip_a_thin_corner_between_samples(self):
        from mediassist.mapping_navigator import translation_sweep_clear
        from mediassist.footprint import body_clear
        w=1000;raw=bytearray(w*w);raw[422*w+602]=100
        grid=dict(width=w,height=w,resolution=.001,origin=[-.5008,-.5,0.],data=bytes(raw))
        body=dict(front=.1,rear=.1,left=.08,right=.08)
        origin=dict(x_m=0.,y_m=0.,yaw_rad=0.)
        view=dict(valid=True,nearest_lidar_m=1.,obstacle_points=[])
        self.assertTrue(body_clear(grid,origin,body)['clear'])
        self.assertFalse(body_clear(grid,dict(x_m=.0015,y_m=.0015,yaw_rad=0.),body)['clear'])
        self.assertTrue(body_clear(grid,dict(x_m=.0070666,y_m=.0070666,yaw_rad=0.),body)['clear'])
        self.assertFalse(translation_sweep_clear(grid,origin,view,body,.01,(.106,.106)))

    def test_side_step_preserves_heading_and_detects_cargo_side_collision(self):
        grid=dict(width=100,height=100,resolution=.02,origin=[0.,0.,0.],data=bytes(10000))
        origin=dict(x_m=1.,y_m=1.,yaw_rad=0.)
        points=maneuver_points(origin,0.,0.,lateral=.06)
        self.assertAlmostEqual(points[-1][1],1.06)
        self.assertTrue(maneuver_clear(grid,points,BODY,[]))
        self.assertFalse(maneuver_clear(grid,points,BODY,[(.82,1.14)]))

    def test_diagonal_can_clear_two_close_obstacles_before_turning(self):
        grid=dict(width=100,height=100,resolution=.02,origin=[0.,0.,0.],data=bytes(10000))
        origin=dict(x_m=1.,y_m=1.,yaw_rad=0.)
        obstacles=[(1.119,1.),(1.,.904)]
        for distance,lateral in ((.06,0.),(-.06,0.),(0.,.06),(0.,-.06)):
            points=maneuver_points(origin,distance,.35,lateral)
            self.assertFalse(maneuver_clear(grid,points,BODY,obstacles))
            self.assertFalse(padding_escape_clear(grid,points,BODY,obstacles))
        diagonal=.06/math.sqrt(2)
        points=maneuver_points(origin,diagonal,.35,diagonal)
        self.assertTrue(padding_escape_clear(grid,points,BODY,obstacles))
        self.assertFalse(padding_escape_clear(grid,points,BODY,obstacles+[(.75,1.05)]))

    def test_gate_only_triggers_escape_for_a_confirmed_collision_stop(self):
        gate=dict(reason='TURN_ENVELOPE_BLOCKED',applied_velocity=[0.,0.,0.])
        self.assertEqual(blocked_motion_reason({'gate':{'value':gate}}),'TURN_ENVELOPE_BLOCKED')
        self.assertIsNone(blocked_motion_reason({'gate':{'value':{**gate,'applied_velocity':[.05,0.,0.]}}}))
        self.assertIsNone(blocked_motion_reason({'gate':{'value':{**gate,'reason':'NO_LEASE'}}}))

    def test_front_obstacle_in_360_circle_does_not_block_a_small_safe_turn(self):
        view=dict(valid=True,nearest_lidar_m=.18,rotation_clear=False,obstacle_points=[(.18,0.)])
        command,reason=limit_velocity((0.,0.,.2),view,.1,PROFILE)
        self.assertEqual(command,(0.,0.,.2));self.assertIsNone(reason)

    def test_tail_sweep_checks_turn_direction_and_reduces_unsafe_speed(self):
        points=[(-.18,-.13)]
        self.assertFalse(swept_turn_clear((0.,0.,.8),points,BODY,.02,.1))
        self.assertTrue(swept_turn_clear((0.,0.,-.2),points,BODY,.02,.1))
        view=dict(valid=True,nearest_lidar_m=.22,rotation_clear=False,obstacle_points=points)
        command,_=limit_velocity((0.,0.,.8),view,.1,PROFILE)
        self.assertLess(command[2],.8)
        self.assertTrue(command[2]==0. or command[2]>=.1)

    def test_blocking_a_curve_never_discards_yaw_and_keeps_translation(self):
        view=dict(valid=True,nearest_lidar_m=.2,rotation_clear=False,obstacle_points=[(.15,.15)])
        command,_=limit_velocity((.2,0.,.8),view,.1,PROFILE)
        if command[0]:self.assertAlmostEqual(command[2]/command[0],4.)
        else:self.assertEqual(command,(0.,0.,0.))
        missing={k:v for k,v in view.items() if k!='obstacle_points'}
        self.assertEqual(limit_velocity((.2,0.,.8),missing,.1,PROFILE)[0],(0.,0.,0.))

    def test_stale_scan_and_obstacle_inside_body_still_stop(self):
        view=dict(valid=True,nearest_lidar_m=.2,rotation_clear=False,obstacle_points=[(-.15,0.)])
        self.assertEqual(limit_velocity((0.,0.,.2),view,.1,PROFILE)[0],(0.,0.,0.))
        self.assertEqual(limit_velocity((0.,0.,.2),view,1.,PROFILE)[0],(0.,0.,0.))

    def test_reverse_turn_sweep_includes_cargo_and_keepout(self):
        origin=dict(x_m=1.,y_m=1.,yaw_rad=0.)
        points=maneuver_points(origin,.10,math.pi/2)
        self.assertAlmostEqual(points[-1][0],.9);self.assertAlmostEqual(points[-1][2],math.pi/2)
        grid=dict(width=100,height=100,resolution=.02,origin=[0.,0.,0.],data=bytes(10000))
        self.assertTrue(maneuver_clear(grid,points,BODY,[]))
        self.assertFalse(maneuver_clear(grid,points,BODY,[(.69,1.)]))
        zones=Mock();zones.validate_path.side_effect=StepError('NAVIGATION_PATH_INTERSECTS_KEEPOUT')
        self.assertFalse(maneuver_clear(grid,points,BODY,[],zones))
        with self.assertRaises(StepError):maneuver_points(origin,.11,0.)


class RecoveryTests(unittest.IsolatedAsyncioTestCase):
    def test_correction_requires_verified_localization_at_every_sample(self):
        a=CargoRecovery();a.localization_required=True;a._check_graph=Mock()
        a._navigation_context=Mock(return_value=True);a.health=Mock(return_value={'sensors_ready':True})
        data=dict(map_pose={'fresh':True,'value':{}},gate={'age_sec':.1},localization={'reason':'LOCALIZED'})
        a.telemetry=Mock(return_value=data)
        self.assertEqual(a._cargo_pose(),(data,{}))
        data['localization']['reason']='TRACKING_SCAN_GRACE'
        with self.assertRaisesRegex(StepError,'LOCALIZATION_NOT_READY'):a._cargo_pose()

    async def test_retry_budget_resets_only_after_continuous_verified_translation(self):
        a=CargoRecovery();a.node=Mock();a.localization_recovery_attempts=2
        ready={'localization':{'ready':True,'reason':'LOCALIZED'},'map_pose':{'fresh':True}}
        for at,x in ((10.,0.),(11.,.20)):
            a.odom_pose_sample=((x,0.,0.),at);a._localization_progress(ready,at)
        self.assertEqual(a.localization_recovery_attempts,2)
        a._localization_progress({**ready,'localization':{'ready':False}},11.1)
        for at,x in ((12.,.20),(14.,.21)):
            a.odom_pose_sample=((x,0.,0.),at);a._localization_progress(ready,at)
        self.assertEqual(a.localization_recovery_attempts,2)
        a.odom_pose_sample=((.38,0.,0.),14.1);a._localization_progress(ready,14.1)
        self.assertEqual(a.localization_recovery_attempts,0)

    async def test_translation_accelerates_in_clear_space_and_brakes_at_its_measured_endpoint(self):
        a=CargoRecovery();clock=[0.];position=[0.];commands=[]
        a.worker={'navigation_runtime':{}}
        a.cfg={'motion':{'allow_reverse':True,'max_reverse_speed_mps':.15}}
        a.clear_navigation_velocity=Mock();a.lease_message=Mock();a.stop=AsyncMock(return_value=True)
        a._cargo_pose=lambda:({},dict(x_m=position[0],y_m=0.,yaw_rad=0.))
        a._cargo_clear=lambda *args,**kw:(True,[])
        view=dict(valid=True,nearest_lidar_m=10.,obstacle_points=[],rotation_clear=True)
        a._cargo_scan_view=lambda:(None,None,view,.05,PROFILE)
        a.navigation_velocity_output=N(publish=lambda msg:commands.append(msg.linear.x))
        a.odom_pose_sample=((0.,0.,0.),0.)
        async def advance(delay):
            position[0]+=commands[-1]*delay;clock[0]+=delay
            a.odom_pose_sample=((position[0],0.,0.),clock[0])
        twist=lambda:N(linear=N(x=0.,y=0.),angular=N(z=0.))
        with patch('mediassist.cargo_recovery.time.monotonic',side_effect=lambda:clock[0]), \
                patch('mediassist.cargo_recovery.asyncio.sleep',side_effect=advance), \
                patch.dict(sys.modules,{'geometry_msgs.msg':N(Twist=twist)}):
            await a._cargo_translate(-.10,0.,{'max_speed_mps':.35})
        self.assertGreater(max(commands),.10);self.assertLessEqual(max(commands),.35)
        self.assertTrue(.095<=position[0]<.105)
        self.assertTrue(all(b-a<=.0125001 for a,b in zip(commands,commands[1:])))
        a.stop.assert_awaited_once()

    def adapter(self):
        a=CargoRecovery()
        a.worker={'navigation_runtime':{'map_yaml':'saved-map.yaml','geometry':{'profile':'cargo'}}}
        a.cfg={'motion':{'allow_reverse':True,'allow_strafe':True,'chassis_model':'MENTORPI_M1_MECANUM'},'endpoints':{'A':dict(x_m=0.,y_m=1.,yaw_rad=0.)}}
        a._wait_stationary=AsyncMock();a._cargo_pose=Mock(return_value=({},dict(x_m=0.,y_m=0.,yaw_rad=0.)))
        a._cargo_reverse=AsyncMock();a._cargo_translate=AsyncMock();a._cargo_rotate=AsyncMock();a.node=Mock()
        a._cargo_clear=lambda p,d,y,**kw:(True,maneuver_points(p,d,y,**kw))
        # These cases exercise route/maneuver decisions, not a 15 s obstacle timer.
        async def plan_without_wait(p,eid,meta,**kw):return await a._plan(p,eid,meta)
        a._wait_obstacle_path=plan_without_wait
        return a

    async def test_controller_abort_repositions_once_inside_same_step_even_with_a_clear_gate(self):
        a=self.adapter();a._move_one=AsyncMock(side_effect=[StepError('NAV_ABORTED'),{'reached':True}])
        a.telemetry=Mock(return_value={});a._navigation_context=Mock(return_value=True)
        a._prerequisites=AsyncMock();a._plan_with_cargo_recovery=AsyncMock()
        params={'max_speed_mps':.4};meta={'job_id':'same','job_step_id':'same-step'}
        self.assertTrue((await a._move_with_path_recovery(params,'A',meta))['reached'])
        a._plan_with_cargo_recovery.assert_awaited_once_with(params,'A',meta,force_escape=True)
        self.assertEqual(a._move_one.await_count,2)

    async def test_escape_turn_waits_for_stopped_wheels_and_checks_the_new_pose(self):
        for preferred in (None,1.-2*math.pi):
            with self.subTest(preferred=preferred):
                a=self.adapter();events=[]
                initial=dict(x_m=0.,y_m=0.,yaw_rad=0.)
                actual=dict(x_m=.01,y_m=0.,yaw_rad=.2)
                def pose():
                    events.append('pose')
                    return {},actual if 'stopped' in events else initial
                async def stopped():events.append('stopped')
                def sweep(*args,**kw):events.append('sweep');return False,[]
                a._cargo_pose=Mock(side_effect=pose);a._wait_stationary=AsyncMock(side_effect=stopped)
                a._cargo_clear=Mock(side_effect=sweep);a.spin=Mock()
                with patch.dict(sys.modules,{'nav2_msgs.action':N(Spin=N())}):
                    with self.assertRaisesRegex(StepError,'CARGO_ESCAPE_TURN_BLOCKED'):
                        await CargoRecovery._cargo_rotate(a,1.,{},turn_delta=preferred)
                expected=.8 if preferred is None else .8-2*math.pi
                a._cargo_clear.assert_called_once_with(actual,0.,1.,turn_delta=expected)
                self.assertEqual(events,['pose','stopped','pose','sweep'])
                a.spin.send_goal_async.assert_not_called()

    async def test_escape_turn_does_not_spin_if_settling_already_reached_the_heading(self):
        a=self.adapter();a._cargo_pose.side_effect=[({},dict(yaw_rad=0.)),({},dict(yaw_rad=.95))]
        a._cargo_clear=Mock();a.spin=Mock()
        with patch.dict(sys.modules,{'nav2_msgs.action':N(Spin=N())}):
            await CargoRecovery._cargo_rotate(a,1.,{},turn_delta=1.-2*math.pi)
        a._wait_stationary.assert_awaited_once();a._cargo_clear.assert_not_called()
        a.spin.send_goal_async.assert_not_called()

    async def test_escape_turn_noop_skips_wait_but_a_failed_stop_blocks_a_real_turn(self):
        a=self.adapter();a._cargo_clear=Mock();a.spin=Mock()
        with patch.dict(sys.modules,{'nav2_msgs.action':N(Spin=N())}):
            await CargoRecovery._cargo_rotate(a,.05,{})
            a._wait_stationary.assert_not_awaited()
            a._wait_stationary.side_effect=StepError('ROBOT_NOT_STATIONARY')
            with self.assertRaisesRegex(StepError,'ROBOT_NOT_STATIONARY'):
                await CargoRecovery._cargo_rotate(a,1.,{})
        a._cargo_clear.assert_not_called();a.spin.send_goal_async.assert_not_called()

    async def test_bare_chassis_can_reposition_after_controller_abort(self):
        a=self.adapter();a.worker['navigation_runtime']['geometry']['profile']='bare'
        a._move_one=AsyncMock(side_effect=[StepError('NAV_ABORTED'),{'reached':True}])
        a.telemetry=Mock(return_value={});a._navigation_context=Mock(return_value=True)
        a._prerequisites=AsyncMock();a._plan=AsyncMock(side_effect=['virtual','actual'])
        self.assertTrue((await a._move_with_path_recovery({},'A',{}))['reached'])
        a._cargo_translate.assert_awaited_once_with(0.,.06,{})
        a._cargo_reverse.assert_not_awaited()
        self.assertTrue(a._plan.await_args_list[0].kwargs['probe'])
        self.assertEqual(a._plan.await_args_list[-1].kwargs,{})

    async def test_controller_abort_without_clear_escape_can_only_retry_a_normal_route(self):
        a=self.adapter();a._move_one=AsyncMock(side_effect=[StepError('NAV_ABORTED'),{'reached':True}])
        a.telemetry=Mock(return_value={});a._navigation_context=Mock(return_value=True)
        a._prerequisites=AsyncMock();a._plan=AsyncMock()
        a._cargo_clear=lambda *args,**kw:(False,[])
        self.assertTrue((await a._move_with_path_recovery({},'A',{}))['reached'])
        a._cargo_translate.assert_not_awaited();a._cargo_reverse.assert_not_awaited()
        a._plan.assert_awaited_once_with({},'A',{})

    async def test_scan_loss_during_escape_search_never_restarts_navigation(self):
        a=self.adapter();a._move_one=AsyncMock(side_effect=StepError('NAV_ABORTED'))
        a.telemetry=Mock(return_value={});a._navigation_context=Mock(return_value=True)
        a._prerequisites=AsyncMock();a._plan=AsyncMock()
        a._cargo_clear=Mock(side_effect=StepError('CARGO_ESCAPE_SCAN_NOT_READY'))
        with self.assertRaisesRegex(StepError,'CARGO_ESCAPE_SCAN_NOT_READY'):
            await a._move_with_path_recovery({},'A',{})
        self.assertEqual(a._move_one.await_count,1)
        a._plan.assert_not_awaited();a._cargo_translate.assert_not_awaited()

    async def test_small_arrival_error_replans_once_without_faking_success(self):
        a=self.adapter();a._move_one=AsyncMock(side_effect=[StepError('ENDPOINT_POSITION_NOT_CONFIRMED'),{'reached':True}])
        a.telemetry=Mock(return_value={'map_pose':{'fresh':True,'value':dict(x_m=0.,y_m=.84)}})
        a._navigation_context=Mock(return_value=True);a._prerequisites=AsyncMock();a._plan_with_cargo_recovery=AsyncMock()
        params={'max_speed_mps':.4};meta={'job_id':'same','job_step_id':'same-step'}
        self.assertTrue((await a._move_with_path_recovery(params,'A',meta))['reached'])
        a._plan_with_cargo_recovery.assert_awaited_once_with(params,'A',meta)
        self.assertEqual(a._move_one.await_count,2)

    async def test_large_or_stale_arrival_error_never_starts_correction(self):
        for fresh,y,error in ((True,.7,'ENDPOINT_POSITION_NOT_CONFIRMED'),(False,.84,'LOCALIZATION_RECOVERY_TIMEOUT')):
            a=self.adapter();a._move_one=AsyncMock(side_effect=StepError('ENDPOINT_POSITION_NOT_CONFIRMED'))
            a.telemetry=Mock(return_value={'map_pose':{'fresh':fresh,'value':dict(x_m=0.,y_m=y)}})
            a._navigation_context=Mock(return_value=True);a._plan_with_cargo_recovery=AsyncMock()
            a._wait_localization_recovery=AsyncMock(side_effect=StepError('LOCALIZATION_RECOVERY_TIMEOUT'))
            with self.assertRaisesRegex(StepError,error):await a._move_with_path_recovery({},'A',{})
            a._plan_with_cargo_recovery.assert_not_awaited()

    async def test_arrival_correction_failure_is_terminal(self):
        a=self.adapter();a._move_one=AsyncMock(side_effect=StepError('ENDPOINT_POSITION_NOT_CONFIRMED'))
        a.telemetry=Mock(return_value={'map_pose':{'fresh':True,'value':dict(x_m=0.,y_m=.84)}})
        a._navigation_context=Mock(return_value=True);a._prerequisites=AsyncMock();a._plan_with_cargo_recovery=AsyncMock()
        with self.assertRaisesRegex(StepError,'ENDPOINT_POSITION_NOT_CONFIRMED'):await a._move_with_path_recovery({},'A',{})
        self.assertEqual(a._move_one.await_count,2)

    async def test_stopped_pose_can_settle_before_arrival_is_rejected(self):
        from mediassist.ros_adapter import RosAdapter
        a=RosAdapter.__new__(RosAdapter);a.cfg={'endpoints':{'A':dict(x_m=0.,y_m=0.)}}
        a.lease_message=Mock();a.node=Mock();a._navigation_context=Mock(return_value=True)
        poses=iter([.16,.07,.07,.07,.07])
        a.telemetry=lambda:{'map_pose':{'fresh':True,'value':dict(x_m=next(poses,.07),y_m=0.,yaw_rad=0.)}}
        clock=iter([0.,0.,0.,.1,.1,.2,.5,.6])
        with patch('mediassist.ros_adapter.time.monotonic',side_effect=lambda:next(clock,1.)),patch('mediassist.ros_adapter.asyncio.sleep',new=AsyncMock()):
            await a._wait_arrival_pose('A')
        a.node.get_logger().warning.assert_not_called()

    async def test_repeated_obstacles_are_bounded_not_an_infinite_retry(self):
        a=self.adapter();a._move_one=AsyncMock(side_effect=StepError('NAV_ABORTED'))
        a.telemetry=Mock(return_value={});a._navigation_context=Mock(return_value=True)
        a._prerequisites=AsyncMock();a._plan_with_cargo_recovery=AsyncMock()
        with self.assertRaisesRegex(StepError,'NAV_ABORTED'):await a._move_with_path_recovery({},'A',{})
        self.assertEqual(a._move_one.await_count,3);self.assertEqual(a._plan_with_cargo_recovery.await_count,2)

    async def test_two_dynamic_blockages_can_replan_inside_one_step(self):
        a=self.adapter();a._move_one=AsyncMock(side_effect=[StepError('NAV_ABORTED'),StepError('NAV_ABORTED'),{'reached':True}])
        a.telemetry=Mock(return_value={});a._navigation_context=Mock(return_value=True)
        a._prerequisites=AsyncMock();a._plan_with_cargo_recovery=AsyncMock()
        self.assertTrue((await a._move_with_path_recovery({},'A',{}))['reached'])
        self.assertEqual(a._move_one.await_count,3);self.assertEqual(a._plan_with_cargo_recovery.await_count,2)

    async def test_two_controller_aborts_never_repeat_the_physical_reposition(self):
        a=self.adapter();a._move_one=AsyncMock(side_effect=[StepError('NAV_ABORTED'),StepError('NAV_ABORTED'),{'reached':True}])
        a.telemetry=Mock(return_value={});a._navigation_context=Mock(return_value=True)
        a._prerequisites=AsyncMock();a._plan=AsyncMock(side_effect=['virtual','actual','updated'])
        self.assertTrue((await a._move_with_path_recovery({},'A',{}))['reached'])
        a._cargo_translate.assert_awaited_once_with(0.,.06,{})
        self.assertEqual(a._plan.await_count,3)

    async def test_second_blocked_pivot_can_reposition_again_at_the_new_pose(self):
        a=self.adapter()
        pivot=StepError('NAV_ABORTED',details={'navigationDiagnostic':{'phase':'PIVOT_SWEEP'}})
        a._move_one=AsyncMock(side_effect=[pivot,pivot,{'reached':True}])
        a.telemetry=Mock(return_value={});a._navigation_context=Mock(return_value=True)
        a._prerequisites=AsyncMock();a._plan=AsyncMock(side_effect=['probe1','route1','probe2','route2'])
        pose=dict(x_m=0.,y_m=0.,yaw_rad=0.)
        a._cargo_pose.side_effect=lambda:({},pose.copy())
        async def translate(distance,lateral,params):pose['y_m']+=lateral
        a._cargo_translate.side_effect=translate
        self.assertTrue((await a._move_with_path_recovery({},'A',{}))['reached'])
        self.assertEqual(a.cargo_escape_attempts,2)
        self.assertEqual(a._plan.await_args_list[0].kwargs['start_override']['y_m'],.06)
        self.assertEqual(a._plan.await_args_list[2].kwargs['start_override']['y_m'],.12)

    async def test_pivot_blocked_after_translation_replans_from_the_stopped_pose(self):
        a=self.adapter();a.worker['navigation_runtime']['geometry']['profile']='bare'
        a._move_one=AsyncMock(side_effect=[StepError('NAV_ABORTED'),{'reached':True}])
        a.telemetry=Mock(return_value={});a._navigation_context=Mock(return_value=True)
        a._prerequisites=AsyncMock();a._plan=AsyncMock(side_effect=['probe','new-route'])
        a._cargo_rotate.side_effect=StepError('CARGO_ESCAPE_TURN_BLOCKED')
        self.assertTrue((await a._move_with_path_recovery({},'A',{}))['reached'])
        a._cargo_translate.assert_awaited_once()
        self.assertEqual(a._plan.await_args_list[-1].kwargs,{})

    async def test_repeated_gate_blockage_never_repeats_physical_cargo_escape(self):
        a=self.adapter();a._move_one=AsyncMock(side_effect=[StepError('NAV_GATE_BLOCKED'),StepError('NAV_GATE_BLOCKED'),{'reached':True}])
        a.telemetry=Mock(return_value={});a._navigation_context=Mock(return_value=True);a._prerequisites=AsyncMock()
        async def replan(*args,**kw):
            if kw.get('force_escape'):a.cargo_escape_attempts=1
        a._plan_with_cargo_recovery=AsyncMock(side_effect=replan)
        a._wait_obstacle_path=AsyncMock()
        self.assertTrue((await a._move_with_path_recovery({},'A',{}))['reached'])
        self.assertEqual(a._plan_with_cargo_recovery.await_args_list[0].kwargs,{'force_escape':True})
        a._plan_with_cargo_recovery.assert_awaited_once_with({},'A',{},force_escape=True)
        a._wait_obstacle_path.assert_awaited_once_with({},'A',{},blocked=True)

    async def test_cancel_sensor_loss_and_unconfirmed_stop_never_retry_motion(self):
        for code in ('NAV_CANCELLED','SAFETY_GATE_LOST','GOAL_STOP_UNCONFIRMED'):
            a=self.adapter();a._move_one=AsyncMock(side_effect=StepError(code));a._plan_with_cargo_recovery=AsyncMock()
            with self.assertRaisesRegex(StepError,code):await a._move_with_path_recovery({},'A',{})
            a._plan_with_cargo_recovery.assert_not_awaited()

    async def test_lost_pose_after_abort_waits_without_a_blind_escape(self):
        a=self.adapter();a._move_one=AsyncMock(side_effect=StepError('NAV_ABORTED'))
        a.telemetry=Mock(return_value={});a._navigation_context=Mock(return_value=False)
        a._plan_with_cargo_recovery=AsyncMock()
        a._wait_localization_recovery=AsyncMock(side_effect=StepError('LOCALIZATION_RECOVERY_TIMEOUT'))
        with self.assertRaisesRegex(StepError,'LOCALIZATION_RECOVERY_TIMEOUT'):await a._move_with_path_recovery({},'A',{})
        a._plan_with_cargo_recovery.assert_not_awaited()

    async def test_transient_input_loss_replans_inside_the_same_move_then_resumes(self):
        for code in ('LOCALIZATION_LOST','SENSORS_NOT_READY'):
            with self.subTest(code=code):
                a=self.adapter();a._move_one=AsyncMock(side_effect=[StepError(code),{'reached':True}])
                a._wait_localization_recovery=AsyncMock();a._plan_with_cargo_recovery_once=AsyncMock()
                params={'max_speed_mps':.2};meta={'job_id':'same-job','job_step_id':'same-step'}
                self.assertTrue((await a._move_with_path_recovery(params,'A',meta))['reached'])
                a._wait_localization_recovery.assert_awaited_once_with('A',code,30.,1)
                a._plan_with_cargo_recovery_once.assert_awaited_once_with(params,'A',meta)
                self.assertEqual(a._move_one.await_count,2)

    async def test_missing_sensor_at_initial_plan_waits_before_planning_again(self):
        a=self.adapter()
        a._plan=AsyncMock(side_effect=[StepError('SENSORS_NOT_READY'),'new-path'])
        a._wait_localization_recovery=AsyncMock()
        self.assertEqual(await a._plan_with_cargo_recovery({},'A',{}),'new-path')
        a._wait_localization_recovery.assert_awaited_once_with('A','SENSORS_NOT_READY',30.,1)
        a._cargo_translate.assert_not_awaited()

    async def test_pose_reseed_returns_stopped_attempt_to_be_without_local_motion_retry(self):
        a=self.adapter()
        a.telemetry=Mock(return_value={'localization':{'reason':'POSE_RESEED_REQUIRED'},'map_pose':{'fresh':False}})
        a.stop=AsyncMock(return_value=True)
        a._move_one=AsyncMock(side_effect=StepError('LOCALIZATION_LOST'))
        a._wait_localization_recovery=AsyncMock()
        with self.assertRaisesRegex(StepError,'LOCALIZATION_LOST') as raised:
            await a._move_with_path_recovery({},'A',{})
        self.assertEqual(raised.exception.details['causeCode'],'POSE_RESEED_REQUIRED')
        a.stop.assert_awaited_once()
        a._wait_localization_recovery.assert_not_awaited()
        a._move_one.assert_awaited_once()

    async def test_blocked_cargo_adjustment_uses_a_normal_replan(self):
        a=self.adapter()
        a.cargo_escape_attempts=1
        a._move_one=AsyncMock(side_effect=[StepError('CARGO_REVERSE_BLOCKED'),{'reached':True}])
        a.telemetry=Mock(return_value={});a._navigation_context=Mock(return_value=True)
        a._prerequisites=AsyncMock();a._wait_obstacle_path=AsyncMock()
        self.assertTrue((await a._move_with_path_recovery({},'A',{}))['reached'])
        a._wait_stationary.assert_awaited_once()
        a._wait_obstacle_path.assert_awaited_once_with({},'A',{},blocked=True)
        a._cargo_translate.assert_not_awaited()

    async def test_localization_retry_budget_is_bounded_across_a_move(self):
        a=self.adapter();a._move_one=AsyncMock(side_effect=StepError('LOCALIZATION_LOST'))
        a._wait_localization_recovery=AsyncMock();a._plan_with_cargo_recovery_once=AsyncMock()
        with self.assertRaisesRegex(StepError,'LOCALIZATION_RECOVERY_EXHAUSTED'):
            await a._move_with_path_recovery({},'A',{})
        self.assertEqual(a._wait_localization_recovery.await_count,2)
        self.assertEqual(a._move_one.await_count,3)

    async def test_recovery_wait_stops_and_requires_live_pose_and_sensors(self):
        a=self.adapter();a.stop=AsyncMock(return_value=True);a.hold_navigation_velocity=Mock()
        a._check_graph=Mock();a._navigation_context=Mock(return_value=True);a.navigation_diagnostic=Mock()
        a.telemetry=Mock(side_effect=[{'map_pose':{'fresh':False}},{'map_pose':{'fresh':True}},
                                      {'map_pose':{'fresh':True}}])
        a.health=Mock(side_effect=[{'sensors_ready':False},{'sensors_ready':True}])
        with patch('mediassist.cargo_recovery.asyncio.sleep',new=AsyncMock()):
            await a._wait_localization_recovery('A','LOCALIZATION_LOST',30.,1)
        a.stop.assert_awaited_once();self.assertEqual(a.hold_navigation_velocity.call_count,3)
        self.assertIsNone(a.navigation_localization_wait)

    async def test_recovery_wait_timeout_cancels_no_other_step_and_clears_state(self):
        a=self.adapter();a.stop=AsyncMock(return_value=True);a.hold_navigation_velocity=Mock()
        a._check_graph=Mock();a._navigation_context=Mock(return_value=False);a.navigation_diagnostic=Mock()
        a.telemetry=Mock(return_value={'map_pose':{'fresh':False}})
        with patch('mediassist.cargo_recovery.time.monotonic',side_effect=[0.,1.]):
            with self.assertRaisesRegex(StepError,'LOCALIZATION_RECOVERY_TIMEOUT'):
                await a._wait_localization_recovery('A','LOCALIZATION_LOST',.5,1)
        self.assertIsNone(a.navigation_localization_wait)

    async def test_recovery_never_ignores_a_changed_session_or_unconfirmed_stop(self):
        a=self.adapter();a.stop=AsyncMock(return_value=False)
        with self.assertRaisesRegex(StepError,'GOAL_STOP_UNCONFIRMED'):
            await a._wait_localization_recovery('A','LOCALIZATION_LOST',30.,1)
        a.stop=AsyncMock(return_value=True);a.hold_navigation_velocity=Mock();a._check_graph=Mock()
        a.telemetry=Mock(return_value={'map_pose':{'fresh':True}})
        a._navigation_context=Mock(side_effect=StepError('NAVIGATION_SESSION_MISMATCH'))
        with self.assertRaisesRegex(StepError,'NAVIGATION_SESSION_MISMATCH'):
            await a._wait_localization_recovery('A','LOCALIZATION_LOST',30.,1)
        self.assertIsNone(a.navigation_localization_wait)

    async def test_cancelling_during_localization_wait_does_not_resume_move(self):
        a=self.adapter();a.stop=AsyncMock(return_value=True);a.hold_navigation_velocity=Mock()
        a._check_graph=Mock();a._navigation_context=Mock(return_value=False);a.navigation_diagnostic=Mock()
        a.telemetry=Mock(return_value={'map_pose':{'fresh':False}})
        with patch('mediassist.cargo_recovery.asyncio.sleep',new=AsyncMock(side_effect=asyncio.CancelledError)):
            with self.assertRaises(asyncio.CancelledError):
                await a._wait_localization_recovery('A','LOCALIZATION_LOST',30.,1)
        self.assertIsNone(a.navigation_localization_wait)

    async def test_cargo_translation_uses_direct_bearing_without_overwriting_final_heading(self):
        from mediassist.ros_adapter import RosAdapter
        a=RosAdapter.__new__(RosAdapter)
        target=dict(x_m=1.,y_m=0.,yaw_rad=math.pi/2)
        a.cfg={'endpoints':{'A':target},'ros':{'map_frame':'map'},
               'navigation':{'planner_id':'GridBased','planning_timeout_sec':8.}}
        a.worker={'navigation_runtime':{'arrival_mode':'POSITION_THEN_SPIN','full_footprint_search':True,
                                      'controller':'REGULATED_PURSUIT'}}
        a.telemetry=lambda:{'map_pose':{'fresh':True,'value':dict(x_m=0.,y_m=0.,yaw_rad=0.)}}
        a._check_endpoint_footprint=Mock();a._wait_navigation_server=AsyncMock();a._prerequisites=AsyncMock()
        a.stop=AsyncMock(return_value=True);a.node=Mock();a.zones=None
        def pose():return N(header=N(frame_id='map',stamp=None),pose=N(position=N(x=0.,y=0.),orientation=N(x=0.,y=0.,z=0.,w=1.)))
        path=N(header=N(frame_id='map'),poses=[pose(),pose()]);path.poses[-1].pose.position.x=1.
        handle=N(accepted=True,get_result_async=lambda:'result')
        result=N(status=4,result=N(path=path))
        a.planner=Mock();a.future=AsyncMock(side_effect=[handle,result])
        with patch.dict(sys.modules,{'nav2_msgs.action':N(ComputePathToPose=N(Goal=lambda:N())),
                                    'geometry_msgs.msg':N(PoseStamped=pose)}):
            await a._plan({'max_speed_mps':.4},'A')
        goal=a.planner.send_goal_async.call_args.args[0].goal
        self.assertAlmostEqual(goal.pose.orientation.z,0.)
        self.assertEqual(target['yaw_rad'],math.pi/2)

    async def test_successful_direct_plan_never_runs_escape(self):
        a=self.adapter();a._plan=AsyncMock(return_value='path')
        self.assertEqual(await a._plan_with_cargo_recovery({},'A',{}),'path')
        a._cargo_reverse.assert_not_awaited();a._cargo_rotate.assert_not_awaited()

    async def test_no_movement_until_a_virtual_start_route_is_found(self):
        a=self.adapter();a._plan=AsyncMock(side_effect=StepError('PATH_UNAVAILABLE'))
        with self.assertRaises(StepError):await a._plan_with_cargo_recovery({},'A',{})
        a._cargo_reverse.assert_not_awaited();a._cargo_rotate.assert_not_awaited()
        self.assertLessEqual(a._plan.await_count,1+8+4)

    async def test_all_short_escape_directions_get_a_probe(self):
        a=self.adapter()
        async def planner(p,endpoint_id,meta,start_override=None,probe=False):
            if not probe:return 'actual'
            if start_override['x_m']<0 and start_override['y_m']<0:return 'virtual'
            raise StepError('PATH_UNAVAILABLE')
        a._plan=AsyncMock(side_effect=planner)
        result=await a._plan_with_cargo_recovery({},'A',{},force_escape=True)
        self.assertEqual(result,'actual')
        self.assertEqual(a._plan.await_count,9)
        distance,lateral,_=a._cargo_translate.await_args.args
        self.assertAlmostEqual(distance,.06/math.sqrt(2))
        self.assertAlmostEqual(lateral,-.06/math.sqrt(2))

    async def test_spin_collision_repositions_once_then_retries_arrival(self):
        a=self.adapter()
        a.cargo_escape_attempts=1
        a.cfg['endpoints']['A']=dict(x_m=0.,y_m=0.,yaw_rad=.35)
        a._wait_arrival_pose=AsyncMock()
        a._finish_heading=AsyncMock(side_effect=[StepError('FINAL_ALIGNMENT_BLOCKED'),True])
        a._cargo_clear=lambda p,d,y,**kw:(
            (d==0. and kw['lateral']==0.) or (d>0. and kw['lateral']>0.),
            maneuver_points(p,d,y,**kw))
        self.assertTrue(await a._align_arrival_heading({},'A'))
        self.assertEqual(a._finish_heading.await_count,2)
        a._cargo_translate.assert_awaited_once()
        a._wait_arrival_pose.assert_awaited_once_with('A')
        self.assertTrue(a.cargo_arrival_reposition_used)

    async def test_reverse_and_rotate_once_then_replan_actual_pose(self):
        a=self.adapter();a._plan=AsyncMock(side_effect=[StepError('PATH_UNAVAILABLE'),'virtual','actual'])
        a._cargo_clear=lambda p,d,y,**kw:(d>0.,maneuver_points(p,d,y,**kw))
        self.assertEqual(await a._plan_with_cargo_recovery({},'A',{}),'actual')
        a._cargo_reverse.assert_awaited_once_with(.06,{})
        a._cargo_rotate.assert_awaited_once()
        self.assertTrue(a._plan.await_args_list[1].kwargs['probe'])
        self.assertEqual(a._plan.await_args_list[-1].kwargs,{})

    async def test_bare_probes_before_moving_and_endpoint_group_never_runs_physical_recovery(self):
        for bare,params in ((True,{}),(False,{'endpoint_group_id':'group'})):
            a=self.adapter();a._plan=AsyncMock(side_effect=StepError('PATH_UNAVAILABLE'))
            if bare:a.worker['navigation_runtime']['geometry']['profile']='bare'
            with self.assertRaises(StepError):await a._plan_with_cargo_recovery(params,'A',{})
            a._cargo_reverse.assert_not_awaited();a._cargo_rotate.assert_not_awaited()
            self.assertEqual(a._plan.await_count>1,bare)

    async def test_final_heading_checks_and_retreats_before_issuing_spin(self):
        a=self.adapter();a.cfg['endpoints']['A']=dict(x_m=0.,y_m=0.,yaw_rad=1.)
        origin=a._cargo_pose.return_value
        a._cargo_pose.side_effect=[origin,({},dict(x_m=-.06,y_m=0.,yaw_rad=0.))]
        a._cargo_clear=lambda p,d,y,**kw:(d>0. or (p['x_m']<0. and kw['turn_delta']<0.),maneuver_points(p,d,y,**kw))
        await a._cargo_prepare_final_heading({},'A')
        a._cargo_reverse.assert_awaited_once_with(.06,{'max_speed_mps':.08})
        a._cargo_rotate.assert_not_awaited()
        self.assertTrue(a.cargo_arrival_reposition_used)
        self.assertEqual(a.cargo_final_turn_sign,-1.)

    async def test_final_heading_does_not_spin_when_actual_turn_sweep_is_blocked(self):
        a=self.adapter();a.cfg['endpoints']['A']=dict(x_m=0.,y_m=0.,yaw_rad=1.)
        a._finish_heading=AsyncMock()
        a._cargo_clear=lambda p,d,y,**kw:(d>0.,maneuver_points(p,d,y,**kw))
        with self.assertRaisesRegex(StepError,'FINAL_ALIGNMENT_BLOCKED'):
            await a._align_arrival_heading({},'A')
        a._cargo_reverse.assert_awaited_once_with(.06,{'max_speed_mps':.08})
        a._finish_heading.assert_not_awaited()

    async def test_final_retreat_must_not_leave_arrival_tolerance_or_repeat(self):
        for repeated in (False,True):
            a=self.adapter();a.cfg['endpoints']['A']=dict(x_m=.08,y_m=0.,yaw_rad=1.)
            a._cargo_clear=lambda p,d,y,**kw:(d>0.,maneuver_points(p,d,y,**kw))
            a.cargo_arrival_reposition_used=repeated
            with self.assertRaises(StepError):await a._cargo_prepare_final_heading({},'A')
            a._cargo_reverse.assert_not_awaited()

    async def test_gate_stall_uses_a_side_step_then_replans_from_the_real_pose(self):
        a=self.adapter();a._plan=AsyncMock(side_effect=['virtual','actual'])
        a._cargo_clear=lambda p,d,y,**kw:(kw.get('lateral',0)>0,maneuver_points(p,d,y,**kw))
        self.assertEqual(await a._plan_with_cargo_recovery({},'A',{},force_escape=True),'actual')
        a._cargo_translate.assert_awaited_once_with(0.,.06,{})
        self.assertEqual(a._plan.await_args_list[-1].kwargs,{})

    async def test_live_rejection_before_motion_tries_a_different_direction(self):
        a=self.adapter();a._plan=AsyncMock(side_effect=['left','right','actual'])
        a._cargo_translate.side_effect=[StepError('CARGO_REVERSE_BLOCKED',details={'motion_issued':False}),None]
        self.assertEqual(await a._plan_with_cargo_recovery({},'A',{},force_escape=True),'actual')
        self.assertEqual([call.args[:2] for call in a._cargo_translate.await_args_list],[(0.,.06),(0.,-.06)])
        self.assertEqual(a.cargo_escape_attempts,1)

    async def test_escape_started_or_stop_unconfirmed_never_switches_direction(self):
        for code in ('CARGO_REVERSE_BLOCKED','GOAL_STOP_UNCONFIRMED'):
            with self.subTest(code=code):
                a=self.adapter();a._plan=AsyncMock(return_value='virtual')
                a._cargo_translate.side_effect=StepError(code,details={'motion_issued':True})
                with self.assertRaisesRegex(StepError,code):
                    await a._plan_with_cargo_recovery({},'A',{},force_escape=True)
                self.assertEqual(a.cargo_escape_attempts,1)
                a._cargo_translate.assert_awaited_once()

    async def test_recovery_chooses_right_when_left_is_blocked_and_preserves_heading(self):
        a=self.adapter();a._plan=AsyncMock(side_effect=['virtual','actual'])
        a._cargo_clear=lambda p,d,y,**kw:(kw.get('lateral',0)<0,maneuver_points(p,d,y,**kw))
        await a._plan_with_cargo_recovery({},'A',{},force_escape=True)
        a._cargo_translate.assert_awaited_once_with(0.,-.06,{})
        self.assertEqual(a._cargo_rotate.await_args.args[0],0.)

    async def test_recovery_search_does_not_choose_a_stationary_or_spin_only_pose(self):
        a=self.adapter();a._plan=AsyncMock()
        a._cargo_clear=lambda p,d,y,**kw:(not(d or kw.get('lateral',0)),maneuver_points(p,d,y,**kw))
        with self.assertRaisesRegex(StepError,'NAV_RECOVERY_NO_CLEAR_MANEUVER'):
            await a._plan_with_cargo_recovery({},'A',{},force_escape=True)
        a._plan.assert_not_awaited();a._cargo_rotate.assert_not_awaited()

    async def test_final_alignment_selects_the_other_direction_before_moving_the_body(self):
        a=self.adapter();a.cfg['endpoints']['A']=dict(x_m=0.,y_m=0.,yaw_rad=1.)
        a._cargo_clear=lambda p,d,y,**kw:(kw.get('turn_delta',0)<-math.pi,maneuver_points(p,d,y,**kw))
        await a._cargo_prepare_final_heading({},'A')
        self.assertLess(a.cargo_final_turn_sign,0.)
        a._cargo_translate.assert_not_awaited();a._cargo_reverse.assert_not_awaited()


if __name__=='__main__':unittest.main()
