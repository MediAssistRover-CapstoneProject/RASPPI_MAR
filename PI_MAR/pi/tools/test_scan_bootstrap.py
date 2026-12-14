"""Stationary bootstrap tests, including an ambiguous map and explicit manual override."""
import math
import sys
import tempfile
import unittest
from types import SimpleNamespace as N
from pathlib import Path
from unittest.mock import Mock,patch
import numpy as np
from mediassist.localization import GridMatcher,QualityGate
from mediassist.scan_bootstrap import ScanSearch,BootstrapSearch,prior_pose,save_prior,close_pose
from mediassist.step_worker import StepWorker
from mediassist.ros_adapter import RosAdapter
import test_localization as loc


def room(symmetric=False):
    cells=np.zeros((80,112),dtype=int)
    cells[[0,-1],:]=100
    cells[:,[0,-1]]=100
    if not symmetric:
        cells[0:41,68]=100;cells[56,12:68]=100;cells[46:64,89]=100
    m=GridMatcher(112,80,.025,(1.1,-2.,.25),cells.ravel().tolist())
    search=ScanSearch(m,dict(front=.13,rear=.12,left=.1,right=.10))
    pos=np.array([40,34])
    a=np.arange(144)*math.tau/144
    rays=np.column_stack([np.cos(a),np.sin(a)])
    coords=np.rint(pos+rays[:,None,:]*np.arange(150)[None,:,None]).astype(int)
    wall=cells[coords[...,1].clip(0,79),coords[...,0].clip(0,111)]>=65
    return search,rays*wall.argmax(1)[:,None]*.025,dict(x_m=1.1+(.025*40.5*math.cos(.25)-.025*34.5*math.sin(.25)),
            y_m=-2+(.025*40.5*math.sin(.25)+.025*34.5*math.cos(.25)),yaw_rad=.25)


class SearchTests(unittest.TestCase):
    def test_refinement_matches_exhaustive_rotations_edges_and_ties(self):
        search,pts,_=room()
        starts=np.array([[0,0,-2.], [110,79,math.pi], [40,34,0.], [61,52,.3]])
        for radius,step,points in ((2,1.,pts[:112]),(1,.25,pts[::3]),
                                   (4,1.,np.full((41,2),10.))):
            with self.subTest(radius=radius):
                grid=np.arange(-radius,radius+1)
                dx,dy,da=np.meshgrid(grid,grid,np.arange(-3,4)*math.radians(step))
                options=starts[:,None,:]+np.column_stack([dx.ravel(),dy.ravel(),da.ravel()])
                flat=options.reshape(-1,3)
                x,y=search._offsets(points,flat[:,2])
                scores=search._score(x+flat[:,0,None].astype(int),y+flat[:,1,None].astype(int))
                best=scores.reshape(len(starts),-1).argmax(axis=1)
                with patch.object(search,'_offsets',wraps=search._offsets) as rotations:
                    result=search._refine(starts,points,radius,step)
                np.testing.assert_array_equal(result,options[np.arange(len(starts)),best])
                self.assertEqual(rotations.call_count,1)
                self.assertEqual(len(rotations.call_args.args[1]),7*len(starts))

    def test_linear_lookup_matches_reference_even_beyond_map_edges(self):
        search,pts,_=room()
        x,y=search._offsets(pts[:46],np.arange(9)*math.pi/4)
        x[:,:4]=[-search.w,search.w,-900,900]
        y[:,4:8]=[-search.h,search.h,950,-950]
        u,v=search.centres.T
        expected=[search._score(a+u[:,None],b+v[:,None]) for a,b in zip(x,y)]
        np.testing.assert_array_equal(search._coarse(x,y),expected)

    def test_map_distance_field_is_built_only_once(self):
        cells=[0]*400
        cells[:20]=[100]*20
        matcher=GridMatcher(20,20,.025,(0,0,0),cells)
        with patch('mediassist.frontier_mapping.squared_distances',side_effect=AssertionError('rebuilt')):
            search=ScanSearch(matcher,dict(front=.1,rear=.1,left=.1,right=.1))
        self.assertAlmostEqual(search.dist[9,2],.225,places=6)

    def test_ambiguous_retry_and_alternating_poses_have_bounded_budget(self):
        with tempfile.TemporaryDirectory() as home:
            search=BootstrapSearch(Path(home)/'seed.json',['id'])
            self.addCleanup(search.close)
            search._search=Mock(side_effect=lambda *args:dict(reason='SCAN_AMBIGUOUS'))
            def update(t,s):return search.update(t,s,None,None,None,None)
            update(0,1);search.future.result();update(.2,2)
            self.assertEqual(search.reason,'SCAN_AMBIGUOUS')
            update(.5,3);self.assertIsNone(search.future)
            update(.7,4);self.assertIsNotNone(search.future)
            search.future.result();search.reset()
            search._search=Mock(side_effect=[dict(pose=dict(x_m=i%2,y_m=0.,yaw_rad=0.)) for i in range(5)])
            update(0,1)
            for i in range(5):
                search.future.result()
                self.assertIsNone(update((i+1)*.2,i+2))
            self.assertEqual(search.reason,'SCAN_AMBIGUOUS')
            self.assertIsNone(update(40.,90));self.assertIsNone(search.future)

    def test_quick_lifecycle_poll_only_for_missing_services(self):
        g=loc.BootstrapTests().fake_guard('global')
        g.last_poll=1.;g.search=Mock();g.active={'map_server':(True,1.)}
        g.states={'map_server':Mock(),'amcl':Mock()};g.map_file_ok=True;g.parameters=Mock()
        modules={'lifecycle_msgs.srv':N(GetState=N(Request=Mock())),
                 'rcl_interfaces.srv':N(GetParameters=N(Request=Mock()))}
        with patch.dict(sys.modules,modules):
            g.poll_services(1.2)
            self.assertEqual([x.args[0] for x in g.call.call_args_list],['amcl'])
            g.active['amcl']=(True,1.25)
            g.poll_services(1.4)
            self.assertEqual(g.call.call_count,1)
            g.poll_services(2.)
            self.assertEqual(g.call.call_count,4)

    def test_rotated_asymmetric_and_bad_prior(self):
        search,pts,want=room()
        r=search.propose(pts,prior=dict(want,x_m=1.5))
        self.assertEqual(r['reason'],'SCAN_UNIQUE',r)
        self.assertTrue(close_pose(want,r['pose'],.04,.05))
        self.assertFalse(r['prior_matched'])
        self.assertTrue(search.propose(pts,prior=want)['prior_matched'])

    def test_symmetric_room_and_incomplete_scan_cannot_authorize(self):
        search,pts,want=room(True)
        self.assertEqual(search.propose(pts,prior=want)['reason'],'SCAN_AMBIGUOUS')
        self.assertEqual(search.propose(pts[:65])['reason'],'SCAN_INSUFFICIENT')
        self.assertEqual(search.propose([[float('nan'),0.]]*60)['reason'],'SCAN_INSUFFICIENT')

    def test_previous_pose_is_bound_to_identity_and_cannot_win_alone(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'seed.json'
            pose=dict(x_m=1.,y_m=2.,yaw_rad=.2)
            self.assertTrue(save_prior(path,['a'],pose))
            self.assertEqual(prior_pose(path,['a']),pose)
            self.assertIsNone(prior_pose(path,['b']))
            with patch('mediassist.scan_bootstrap.time.time',return_value=0):self.assertIsNone(prior_pose(path,['a']))
            search=BootstrapSearch(path,['a']);self.addCleanup(search.close)
            search._search=Mock(return_value={'pose':pose})
            submit=lambda t,s:search.update(t,s,None,None,None,None)
            self.assertIsNone(submit(0,1))
            search.future.result()
            self.assertIsNone(submit(.2,1))
            self.assertIsNone(search.future)
            self.assertIsNone(submit(.4,2))
            search.future.result()
            self.assertEqual(submit(.6,3),pose)
            search.reset()
            self.assertIsNone(search.first)

    def test_accelerated_gate_requires_all_eight_precise_scans(self):
        g=QualityGate(dict(loc.cfg(),scan_bootstrap=True))
        sample=dict(loc.evidence(),unique_seed=True,stationary=True,amcl_tf_ready=True)
        for i in (0,7,35):sample['covariance'][i]=.04**2
        for i in range(8):
            self.assertFalse(g.update(i*.2,dict(sample,scan_sequence=i))['ready'])
        self.assertTrue(g.update(1.6,dict(sample,scan_sequence=8))['ready'])
        g.reset()
        for i in range(9):
            self.assertFalse(g.update(i*.2,dict(sample,scan_sequence=i,unique_seed=False))['ready'])

    def test_seed_override_bypasses_background_search_and_moving_seed_is_blocked(self):
        fixture=loc.BootstrapTests()
        guard=fixture.fake_guard('seed');guard.search=Mock()
        with patch.dict(sys.modules,fixture.modules()):guard.bootstrap(100.)
        guard.initial.publish.assert_called_once()
        guard.search.update.assert_not_called()
        guard=fixture.fake_guard('global');guard.search=Mock()
        guard.odom.twist.twist.linear.x=.05
        with patch.dict(sys.modules,fixture.modules()):guard.bootstrap(100.)
        guard.initial.publish.assert_not_called()
        guard.search.reset.assert_called_once()

    def test_notice_on_ready_loss_and_revision_only(self):
        w=StepWorker.__new__(StepWorker);w.request_heartbeat=Mock()
        def report(now,ready=True,revision=1):
            w.report_localization_change(dict(ready=ready,age_sec=.1,initialization_revision=revision),
                dict(fresh=ready,value=dict(initialization_revision=revision)),now)
        report(0);report(.2);report(.35,False);report(.37,False);report(1.1);report(1.2,False,2)
        self.assertEqual(w.request_heartbeat.call_count,4)

    def test_reverse_angular_cap_and_forward_override(self):
        a=RosAdapter.__new__(RosAdapter)
        a.cfg={'max_speed_mps':.8,'motion':dict(allow_reverse=True,max_reverse_speed_mps=.8,allow_strafe=True,max_angular_speed_rps=1.)}
        a.worker={'navigation_runtime':dict(controller='HOLONOMIC_DWB',forward_only=False)}
        a.navigation_velocity=lambda:((-.8,.0,1.),True)
        a.navigation_velocity_output=Mock();a.telemetry=lambda:{}
        a.move_angular_cap=.4
        with patch.dict(sys.modules,{'geometry_msgs.msg':N(Twist=lambda:N(linear=N(x=0.,y=0.),angular=N(z=0.)))}):
            a.publish_navigation_velocity(.6)
            self.assertAlmostEqual(a.last_navigation_output[0],-.10)
            a.cfg['motion']['lidar_braking']={'max_reverse_mps':.35}
            a.publish_navigation_velocity(.6)
            self.assertAlmostEqual(a.last_navigation_output[0],-.32)
            self.assertAlmostEqual(a.last_navigation_output[2],.4)
            a.worker['navigation_runtime']['forward_only']=True
            a.publish_navigation_velocity(.6)
            self.assertEqual(a.last_navigation_output[0],0.)
