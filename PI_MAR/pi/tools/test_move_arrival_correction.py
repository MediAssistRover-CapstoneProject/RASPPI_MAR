"""Verify the measured endpoint after Nav2 and a bounded final correction."""
import math
import sys,unittest
from pathlib import Path
from types import SimpleNamespace as N
from unittest.mock import patch,Mock,AsyncMock
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'pi'),str(ROOT/'pi/tools')]
import test_move_position_only as fixtures
from mediassist.contracts import StepError

class ArrivalCorrectionTests(unittest.IsolatedAsyncioTestCase):
    def setup_adapter(self):
        self.fixture=fixtures.ArrivalTests();a=self.fixture.adapter()
        a.worker['navigation_runtime']['arrival_mode']='POSITION_THEN_SPIN'
        return a

    def test_recorded_xy_drift_is_not_success_merely_because_spin_completed(self):
        for error,yaw in ((.10899452248142039,.0862909496858868),(.10246155963140482,.027650847621327083)):
            a=self.setup_adapter();self.fixture.pose.update(x_m=1.-error,y_m=0.,yaw_rad=yaw)
            with self.assertRaisesRegex(StepError,'ENDPOINT_FINAL_POSE_NOT_CONFIRMED'):
                a._verify_endpoint_arrival('A',heading_completed=True)
            a.node.get_logger().warning.assert_called_once()

    def fine_adapter(self,profile='cargo'):
        a=self.setup_adapter()
        a.worker['navigation_runtime'].update(controller='HOLONOMIC_DWB',geometry={'profile':profile},
                                              map_yaml='map.yaml',forward_only=False)
        a.cfg['motion']['chassis_model']='MENTORPI_M1_MECANUM'
        a._cargo_pose=lambda: (a.telemetry(),self.fixture.pose)
        a._localization_recovery_ready=Mock(return_value=True)
        a._local_alignment_grid=Mock(return_value={'fresh':True})
        a._cargo_alignment_clear=Mock(return_value=True)
        async def adjust(distance,lateral,p):
            yaw=self.fixture.pose['yaw_rad']
            self.fixture.pose['x_m']+=-math.cos(yaw)*distance-math.sin(yaw)*lateral
            self.fixture.pose['y_m']+=-math.sin(yaw)*distance+math.cos(yaw)*lateral
        a._cargo_reposition=AsyncMock(side_effect=adjust)
        return a

    async def test_body_frame_correction_both_profiles_is_bounded_and_only_once(self):
        for profile in ('bare','cargo'):
            for x,y,yaw in ((1.09,0.,0.),(1.,-.08,0.),(1.1,.07,0.),(1.08,0.,math.pi/2),(1.,.12,math.pi/2)):
                with self.subTest(profile=profile,x=x,y=y,yaw=yaw):
                    a=self.fine_adapter(profile)
                    a.cfg['endpoints']['A']['yaw_rad']=yaw
                    self.fixture.pose.update(x_m=x,y_m=y,yaw_rad=yaw)
                    await a._refine_endpoint_pose({'max_speed_mps':.6},'A')
                    d,l,p=a._cargo_reposition.await_args.args
                    self.assertLessEqual(math.hypot(d,l),.10+1e-9)
                    self.assertLessEqual(p['max_speed_mps'],.08)
                    if x>1. and not y and yaw==0.:self.assertGreater(d,0.)
                    if not x-1. and y<0.:self.assertGreater(l,0.)
                    _,measured,angle=a._verify_endpoint_arrival('A',True)
                    self.assertLess(measured,.04);self.assertEqual(angle,0.)
                    self.fixture.pose.update(x_m=x,y_m=y)
                    await a._refine_endpoint_pose({'max_speed_mps':.6},'A')
                    a._cargo_reposition.assert_awaited_once()

    async def test_blocked_or_unverified_offsets_cannot_trigger_a_blind_motion(self):
        for case in ('blocked','no_grid','lost','no_reverse','no_strafe','too_far','forward_only'):
            with self.subTest(case=case):
                a=self.fine_adapter();self.fixture.pose.update(x_m=1.09,y_m=-.07,yaw_rad=0.)
                if case=='blocked':a._cargo_alignment_clear.return_value=False
                if case=='no_grid':a._local_alignment_grid.return_value=None
                if case=='lost':a._localization_recovery_ready.return_value=False
                if case=='too_far':self.fixture.pose['x_m']=1.35
                if case=='no_reverse':a.cfg['motion']['allow_reverse']=False
                if case=='no_strafe':a.cfg['motion']['allow_strafe']=False
                if case=='forward_only':a.worker['navigation_runtime']['forward_only']=True
                if case=='lost':
                    with self.assertRaisesRegex(StepError,'LOCALIZATION_LOST_AT_GOAL'):
                        await a._refine_endpoint_pose({'max_speed_mps':.6},'A')
                else:await a._refine_endpoint_pose({'max_speed_mps':.6},'A')
                a._cargo_reposition.assert_not_awaited()
                with self.assertRaisesRegex(StepError,'ENDPOINT_FINAL_POSE_NOT_CONFIRMED'):
                    a._verify_endpoint_arrival('A',True)

    async def test_only_one_small_heading_retry_and_verify_after_spin_even_on_patrol(self):
        a=self.fine_adapter();self.fixture.pose.update(x_m=.96,yaw_rad=.18)
        a.worker['navigation_runtime']['arrival_mode']='POSITION_ONLY'
        a._settle_final_pose=AsyncMock()
        for _ in range(2):await a._refine_endpoint_pose({'max_speed_mps':.6},'A')
        a._finish_heading.assert_awaited_once_with({'max_speed_mps':.6},'A',fine=True)
        with self.assertRaisesRegex(StepError,'ENDPOINT_FINAL_POSE_NOT_CONFIRMED'):
            a._verify_endpoint_arrival('A',True)
        self.fixture.pose.update(x_m=1.10,yaw_rad=2*math.pi-.10)
        self.assertAlmostEqual(a._verify_endpoint_arrival('A',True)[2],.10)

    def test_tracking_grace_cannot_finish_move(self):
        a=self.setup_adapter();a.localization_required=True
        self.fixture.pose.update(x_m=.96,yaw_rad=0.)
        a.telemetry=lambda:{'map_pose':{'value':self.fixture.pose,'fresh':True},
                            'localization':{'reason':'TRACKING_SCAN_GRACE'},'gate':{'age_sec':.1}}
        with self.assertRaisesRegex(StepError,'LOCALIZATION_LOST_AT_GOAL'):
            a._verify_endpoint_arrival('A',True)

    def test_stale_pose_far_goal_and_uncompleted_turn_still_fail(self):
        a=self.setup_adapter();self.fixture.pose.update(x_m=.87,yaw_rad=0.)
        with self.assertRaisesRegex(StepError,'ENDPOINT_FINAL_POSE_NOT_CONFIRMED'):
            a._verify_endpoint_arrival('A',heading_completed=True)
        a.node.get_logger().info.assert_not_called()
        a.telemetry=lambda:{'map_pose':{'fresh':False}}
        with self.assertRaisesRegex(StepError,'LOCALIZATION_LOST_AT_GOAL'):
            a._verify_endpoint_arrival('A',heading_completed=True)
        a=self.setup_adapter();self.fixture.pose.update(x_m=.96,yaw_rad=.3)
        with self.assertRaisesRegex(StepError,'ENDPOINT_FINAL_POSE_NOT_CONFIRMED'):a._verify_endpoint_arrival('A')

    async def test_two_move_steps_continue_after_recorded_post_turn_correction_without_extra_goals(self):
        a=self.fine_adapter();a.cfg['endpoints']['B']=dict(x_m=2.,y_m=0.,yaw_rad=0.)
        a.worker['navigation_session']={'session_id':'session'}
        a._relay_navigation_plans=AsyncMock(side_effect=AssertionError('No realtime path upload during MOVE'))
        async def align(p,eid):self.fixture.pose.update(x_m=a.cfg['endpoints'][eid]['x_m']-.109,yaw_rad=.086)
        a._finish_heading.side_effect=align
        a._cargo_prepare_final_heading=AsyncMock()
        with patch.dict(sys.modules,{'nav2_msgs.action':N(NavigateToPose=N(Goal=lambda:N()))}):
            first=await a._move_one({'max_speed_mps':.4},'A')
            a.cargo_arrival_reposition_used=False
            second=await a._move_one({'max_speed_mps':.4},'B')
        self.assertTrue(first['reached']);self.assertTrue(second['reached'])
        self.assertEqual(a.nav.send_goal_async.call_count,2)
        self.assertEqual(a._finish_heading.await_count,2)
        a._relay_navigation_plans.assert_not_awaited()
        self.assertEqual(a._cargo_reposition.await_count,2)
        self.assertAlmostEqual(first['position_error_m'],.02)
        self.assertAlmostEqual(second['position_error_m'],.02)

    async def test_acceptable_correction_does_not_wait_or_send_an_extra_motion(self):
        a=self.setup_adapter();self.fixture.pose.update(x_m=.91,yaw_rad=.086)
        with patch('mediassist.ros_adapter.asyncio.sleep',new=AsyncMock()) as sleep:
            await a._settle_final_pose('A');sleep.assert_not_awaited()
        a.nav.send_goal_async.assert_not_called();a._finish_heading.assert_not_awaited()

if __name__=='__main__':unittest.main()
