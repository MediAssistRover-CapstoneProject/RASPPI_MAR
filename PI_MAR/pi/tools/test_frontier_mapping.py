"""Synthetic rooms, planner lifecycle and real mapping-loop stop publication; no hardware."""
import asyncio
import copy
import json
import math
from pathlib import Path
import sys
import unittest
import tempfile
from types import SimpleNamespace as NS
from unittest.mock import patch,Mock,AsyncMock

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'pi'),str(ROOT/'pi/tools')]
from mediassist.frontier_mapping import plan,Tracker,FrontierWorker,guidance,source_signature,squared_distances,visible
from mediassist.autonomous_mapping import AutoMapper,manual_assist
from jsonschema import Draft202012Validator
import test_autonomous_mapping as fixtures


def room(open_side=False):
    w=h=50;data=bytearray([255]*(w*h))
    for y in range(3,47):
        for x in range(3,47):data[y*w+x]=100 if x in (3,46) or y in (3,46) else 0
    if open_side:
        for y in range(18,32):
            for x in range(35,47):data[y*w+x]=255
    return dict(width=w,height=h,resolution=.1,origin=[0.,0.,0.],frame_id='map',data=bytes(data))


def profile():
    c=fixtures.settings();c['exploration_mode']='frontier';c['frontier_controller']='reactive';return c


POSE=dict(x_m=2.05,y_m=2.55,yaw_rad=0.)


class FrontierTests(unittest.TestCase):
    def test_distance_fields_match_exhaustive_search_with_and_without_border(self):
        import random
        rng=random.Random(103)
        for w,h in ((1,8),(5,1),(2,3),(13,10),(22,24)):
            for p in (0.,.02,.23,1.):
                cells=bytes(rng.random()<p for _ in range(w*h))
                for border in (False,True):
                    obstacles=[(i%w,i//w) for i,c in enumerate(cells)
                               if c or (border and (i%w in (0,w-1) or i//w in (0,h-1)))]
                    expected=[min(((i%w-x)**2+(i//w-y)**2 for x,y in obstacles),default=(w+h+1)**2)
                              for i in range(w*h)]
                    self.assertEqual(squared_distances(cells,w,h,border),expected)

    def test_frontier_gain_excludes_hidden_contacts(self):
        from mediassist.frontier_mapping import _visible_gain
        cells=bytearray(100)
        cells[5*10+8]=1
        def gain():
            sight=dict(width=10,height=10,cell=1.,origin=(0.,0.,0.),safe=bytes(v==0 for v in cells))
            return _visible_gain(sight,cells,51,[57,57])
        self.assertEqual(gain(),1)
        cells[54]=2
        self.assertEqual(gain(),0)

    def test_deferred_frontier_skips_whole_edge_until_another_cluster_is_available(self):
        cfg = profile()
        cfg.update(frontier_controller='nav2', visit_known_space=False)
        snapshot = room(True)
        goal = plan(snapshot, POSE, cfg)['goal']
        point = goal['x_m'], goal['y_m']
        cfg.update(_deferred_clusters=[(goal['frontier_anchor'], point)], _excluded_goals=[point])
        paused = plan(snapshot, POSE, cfg)
        self.assertEqual((paused['state'], paused['reason']), ('BLOCKED', 'FRONTIER_CLUSTER_DEFERRED'))
        self.assertTrue(paused['seed_body_clear'])
        self.assertEqual(paused['frontier_count'], 1)
        self.assertIsNone(paused['goal'])

        raw = bytearray(snapshot['data'])
        for row in range(18, 32):
            raw[row*50+4] = 255
        alternative = plan({**snapshot, 'data': bytes(raw)}, POSE, cfg)
        self.assertEqual(2, alternative['frontier_count'])
        self.assertLess(alternative['goal']['x_m'], POSE['x_m'])

    def test_deferred_unanchored_visit_suppresses_nearby_goals_and_false_completion(self):
        cfg = profile()
        cfg.update(frontier_controller='nav2', visit_known_space=True)
        snapshot = room()
        first = plan(snapshot, POSE, cfg)['goal']
        point = first['x_m'], first['y_m']
        cfg['_deferred_clusters'] = [(point, point)]
        alternative = plan(snapshot, POSE, cfg)
        new_goal = alternative['goal']
        self.assertGreaterEqual(math.dist(point, (new_goal['x_m'], new_goal['y_m'])), 2*alternative['body_radius_m'])
        cfg['_visited_poses'] = [(x/10, y/10) for x in range(5, 46, 4) for y in range(5, 46, 4)]
        self.assertEqual(plan(snapshot, POSE, cfg)['reason'], 'FRONTIER_CLUSTER_DEFERRED')
        cfg['_deferred_clusters'] = []
        self.assertEqual(plan(snapshot, POSE, cfg)['state'], 'NO_FRONTIERS')

    def test_refinement_uses_only_safe_unvisited_views_of_visible_short_edges(self):
        cfg = profile()
        cfg.update(frontier_controller='nav2', visit_known_space=True, visit_radius_m=.4, stop_margin_m=.01,
                   footprint=dict(front=.109, rear=.184, left=.086, right=.086))
        pose = dict(x_m=.55, y_m=1.05, yaw_rad=0.)
        width, height = 100, 84
        raw = bytearray(width * height)
        for i in range(len(raw)):
            if i % width in (0, width-1) or i // width in (0, height-1):
                raw[i] = 100
        snapshot = dict(width=width, height=height, resolution=.025, origin=[0.,0.,0.], frame_id='map')
        for size, expected in ((1, 'VISIT_UNTRAVERSED_FREE_SPACE'), (3, 'REOBSERVE_SMALL_EDGE'), (8, 'APPROACH_FRONTIER')):
            for y in range(40, 40+size):
                raw[y*width+98] = 255
            snapshot['data'] = bytes(raw)
            result = plan(snapshot, pose, cfg)
            self.assertEqual(result['reason'], expected)
            if size == 3:
                view = result['goal']
                self.assertGreater(view['x_m'], 1.8)
                index = int(view['y_m']/.025)*width + int(view['x_m']/.025)
                self.assertEqual(result['planning_grid']['safe'][index], 1)
                self.assertEqual(result['frontier_count'], 0)
                self.assertEqual(plan(snapshot, pose, {**cfg, 'visit_known_space':False})['state'], 'NO_FRONTIERS')
                deferred = [((2.44, 1.04), (view['x_m'], view['y_m']))]
                alternative = plan(snapshot, pose, {**cfg, '_deferred_clusters':deferred})
                self.assertEqual(alternative['reason'], 'VISIT_UNTRAVERSED_FREE_SPACE')
                # A thin pocket connected through a distant opening is close
                # in map coordinates, but the wall blocks the local scan.
                partition = bytearray(raw)
                for row in range(1, 76):
                    partition[row*width+80] = 100
                hidden = plan({**snapshot, 'data':bytes(partition)}, pose, cfg)
                self.assertEqual(hidden['reason'], 'VISIT_UNTRAVERSED_FREE_SPACE')
                visited = [(x/10, y/10) for x in range(1, 25, 2) for y in range(1, 21, 2)]
                self.assertEqual(plan(snapshot, pose, {**cfg, '_visited_poses':visited})['state'], 'NO_FRONTIERS')
            self.assertEqual(snapshot['data'], bytes(raw))

    def test_nav2_frontier_uses_oriented_body_in_a_narrow_observed_corridor(self):
        from mediassist.footprint import body_clear
        w,h=100,30;raw=bytearray([255]*(w*h))
        for y in range(8,22):
            for x in range(4,84):raw[y*w+x]=100 if x==4 or y in (8,21) else 0
        snapshot=dict(width=w,height=h,resolution=.025,origin=[0.,0.,0.],frame_id='map',data=bytes(raw))
        pose=dict(x_m=.5125,y_m=.375,yaw_rad=0.)
        cfg=profile();cfg.update(frontier_controller='nav2',stop_margin_m=.02,
            footprint=dict(front=.109,rear=.104,left=.086,right=.086))
        result=plan(snapshot,pose,cfg)
        self.assertEqual(result['reason'],'APPROACH_FRONTIER')
        goal=result['goal'];self.assertGreater(goal['x_m'],1.8)
        extent={k:v+.02 for k,v in cfg['footprint'].items()}
        self.assertTrue(body_clear(snapshot,goal,extent)['clear'])
        self.assertEqual(result['planning_grid']['safe'][int(goal['y_m']/.025)*w+int(goal['x_m']/.025)],0)
        for x,y in result['path']:self.assertEqual(raw[int(y/.025)*w+int(x/.025)],0)
        # A real wall closing the corridor must not be crossed to reach unknown.
        for y in range(9,21):raw[y*w+55]=100
        closed=plan({**snapshot,'data':bytes(raw)},pose,cfg)
        self.assertEqual(closed['state'],'NO_FRONTIERS')
        # The legacy reactive controller retains its full-turn safe corridor.
        self.assertEqual(plan(snapshot,pose,{**cfg,'frontier_controller':'reactive'})['state'],'BLOCKED')

    def test_excluded_frontiers_choose_a_different_known_free_viewpoint(self):
        cfg=profile();cfg.update(frontier_controller='nav2',visit_known_space=False,
            # Include the extra edge viewpoint now accepted by exact oriented
            # geometry, so this case still exercises relocation after all
            # candidate approaches to this frontier have been excluded.
            _excluded_goals=[(3.6,2.5,2.0)])
        snapshot=room(True);result=plan(snapshot,POSE,cfg)
        self.assertEqual(result['reason'],'REOBSERVE_FROM_NEW_VIEWPOINT')
        self.assertGreater(result['frontier_count'],0)
        goal=result['goal'];self.assertGreaterEqual(math.hypot(goal['x_m']-POSE['x_m'],goal['y_m']-POSE['y_m']),.3)
        x,y=int(goal['x_m']/.1),int(goal['y_m']/.1)
        self.assertEqual(snapshot['data'][y*snapshot['width']+x],0)

    def test_euclidean_field_matches_brute_force_distances_including_boundaries(self):
        import random
        generator=random.Random(42)
        for w,h in ((1,1),(3,7),(11,9)):
            cells=bytearray(1 if generator.random()<.15 else 0 for _ in range(w*h))
            actual=squared_distances(cells,w,h)
            obstacles=[(i%w,i//w) for i in range(w*h) if cells[i] or i%w in (0,w-1) or i//w in (0,h-1)]
            for i,value in enumerate(actual):
                self.assertEqual(value,min((i%w-x)**2+(i//w-y)**2 for x,y in obstacles))

    def fine_corridor(self):
        w,h=160,60;raw=bytearray([255]*(w*h))
        for y in range(10,39):
            for x in range(4,101):raw[y*w+x]=100 if x==4 or y in (10,38) else 0
        # Open the right end into unknown space; side walls and black cells remain real obstacles.
        for y in range(11,38):raw[y*w+100]=255
        return dict(width=w,height=h,resolution=.025,origin=[0.,0.,0.],frame_id='map',data=bytes(raw))

    def test_native_resolution_keeps_a_clear_seventy_centimetre_corridor_traversable(self):
        cfg=profile();cfg['footprint']=dict(front=.12,rear=.12,left=.10,right=.10)
        snapshot=self.fine_corridor();before=snapshot['data']
        result=plan(snapshot,dict(x_m=1.0125,y_m=.6125,yaw_rad=0.),cfg)
        self.assertEqual(result['state'],'FRONTIERS_PRESENT')
        self.assertEqual(result['planner_cell_m'],.025)
        self.assertGreater(result['seed_clearance_m'],result['clearance_radius_m'])
        self.assertEqual(snapshot['data'],before)

    def test_obstacle_buffer_and_unknown_body_overlap_still_block(self):
        cfg=profile();cfg['footprint']=dict(front=.12,rear=.12,left=.10,right=.10)
        for obstacle in (100,255):
            snapshot=self.fine_corridor();raw=bytearray(snapshot['data']);raw[24*160+47]=obstacle;snapshot['data']=bytes(raw)
            result=plan(snapshot,dict(x_m=1.0125,y_m=.6125,yaw_rad=0.),cfg)
            self.assertEqual(result['state'],'BLOCKED')
            self.assertEqual(result['reason'],'ROBOT_FOOTPRINT_NOT_CLEAR_IN_MAP')

    def test_unknown_outside_the_full_body_does_not_receive_an_obstacle_buffer(self):
        cfg=profile();cfg['footprint']=dict(front=.12,rear=.12,left=.10,right=.10)
        for value in (255,100):
            snapshot=self.fine_corridor();raw=bytearray(snapshot['data']);raw[24*160+49]=value;snapshot['data']=bytes(raw)
            result=plan(snapshot,dict(x_m=1.0125,y_m=.6125,yaw_rad=0.),cfg)
            if value==255:
                self.assertGreater(result['seed_unknown_clearance_m'],result['body_radius_m'])
                self.assertNotEqual(result['reason'],'ROBOT_FOOTPRINT_NOT_CLEAR_IN_MAP')
                # The unknown cell can still cut the narrow route to the distant frontier.
                self.assertEqual(result['state'],'BLOCKED')
            else:self.assertEqual(result['reason'],'ROBOT_FOOTPRINT_NOT_CLEAR_IN_MAP')

    def test_nearby_goal_does_not_hold_before_robot_has_reached_it(self):
        result=dict(state='FRONTIERS_PRESENT',goal=dict(x_m=.08,y_m=0.,yaw_rad=0.),
                    path=[(0.,0.),(.08,0.)],planner_cell_m=.025)
        self.assertFalse(guidance(result,dict(x_m=0.,y_m=0.,yaw_rad=0.))['hold'])
        self.assertTrue(guidance(result,dict(x_m=.07,y_m=0.,yaw_rad=0.))['hold'])

    def test_lookahead_cannot_cut_across_a_blocked_corner(self):
        safe=bytearray([1]*100);safe[5*10+3]=0
        grid=dict(width=10,height=10,cell=.1,origin=[0.,0.,0.],safe=bytes(safe))
        self.assertFalse(visible(grid,(.25,.45),(.45,.65)))
        self.assertTrue(visible(grid,(.25,.45),(.25,.65)))
        result=dict(state='FRONTIERS_PRESENT',goal=dict(x_m=.55,y_m=.65,yaw_rad=0.),planner_cell_m=.1,
            planning_grid=grid,path=[(.25,.45),(.25,.55),(.25,.65),(.35,.65),(.45,.65),(.55,.65)])
        heading=guidance(result,dict(x_m=.25,y_m=.45,yaw_rad=0.))
        self.assertAlmostEqual(heading['yaw'],math.pi/2)

    def test_visibility_handles_rotated_map_origins(self):
        safe=bytearray([1]*100);safe[5*10+3]=0
        grid=dict(width=10,height=10,cell=.1,origin=[10.,20.,math.pi/2],safe=bytes(safe))
        self.assertFalse(visible(grid,(10.-.45,20.+.25),(10.-.65,20.+.45)))
        self.assertTrue(visible(grid,(10.-.45,20.+.25),(10.-.65,20.+.25)))

    def test_profile_plan_keeps_motion_flags_and_allows_bounded_slow_trailer_turn(self):
        sys.path.insert(0,str(ROOT/'tools'))
        import configure_autonomous_mapping as tool
        import test_camera_config as config_fixtures
        with tempfile.TemporaryDirectory() as folder:
            config,_,hardware=config_fixtures.CameraConfigTests().fixture(folder)
            hw=json.loads(hardware.read_bytes());hw['max_speed_mps']=.15;hw['motion']['max_angular_speed_rps']=.5
            hardware.write_text(json.dumps(hw));before=config.read_bytes()
            from unittest.mock import patch
            with patch('builtins.print'):
                cfg=tool.configure(config,True,dict(front=.2,rear=.4,left=.3,right=.3),speed=.06,angular=.15,
                                   duration=300,vehicle='articulated',turn_radius=.6,exploration='frontier',manual_assist=True)
            self.assertEqual(config.read_bytes(),before)
            self.assertEqual(cfg['mapping']['autonomy']['blocked_timeout_sec'],20.)
            self.assertTrue(cfg['mapping']['autonomy']['manual_lidar_assist'])
            self.assertEqual(json.loads(hardware.read_bytes())['motion'],hw['motion'])

    def test_closed_room_with_black_walls_and_gray_exterior_has_no_frontier(self):
        r=plan(room(),POSE,profile())
        self.assertEqual(r['state'],'NO_FRONTIERS');self.assertEqual(r['frontier_count'],0)
        self.assertGreater(r['reachable_free_area_m2'],10.)

    def test_no_frontiers_cannot_complete_when_occupied_map_overlaps_body(self):
        snapshot=room();raw=bytearray(snapshot['data']);raw[25*50+21]=100
        snapshot['data']=bytes(raw)
        result=plan(snapshot,POSE,profile())
        self.assertEqual(result['frontier_count'],0)
        self.assertEqual(result['state'],'BLOCKED')
        self.assertEqual(result['reason'],'ROBOT_FOOTPRINT_NOT_CLEAR_IN_MAP')
        tracker=Tracker(profile())
        for now,revision in ((40.,1),(50.,2),(60.,3)):tracker.observe(result,now,revision,now,5.)
        self.assertFalse(tracker.complete)

    def test_unknown_inside_room_is_a_real_frontier_not_completion(self):
        r=plan(room(True),POSE,profile())
        self.assertEqual(r['state'],'FRONTIERS_PRESENT');self.assertGreater(r['frontier_count'],0)
        self.assertTrue(r['path']);self.assertGreater(r['goal']['x_m'],POSE['x_m'])
        self.assertIsNotNone(guidance(r,POSE))

    def test_uncertain_probability_band_cannot_fake_an_enclosing_wall(self):
        s=room();data=bytearray(s['data'])
        for y in range(4,46):data[y*50+46]=50
        s['data']=bytes(data)
        self.assertNotEqual(plan(s,POSE,profile())['state'],'NO_FRONTIERS')

    def test_free_cells_at_map_edge_are_not_a_closed_room(self):
        s=room();s['data']=bytes([0]*2500)
        self.assertNotEqual(plan(s,POSE,profile())['state'],'NO_FRONTIERS')

    def test_unknown_behind_a_closed_wall_is_excluded(self):
        s=room();data=bytearray(s['data'])
        for y in range(4,46):data[y*50+25]=100
        for y in range(4,46):
            for x in range(26,46):data[y*50+x]=255
        s['data']=bytes(data)
        self.assertEqual(plan(s,POSE,profile())['state'],'NO_FRONTIERS')

    def test_narrow_passage_or_insufficient_body_clearance_is_blocked_not_complete(self):
        cfg=profile();cfg['footprint']=dict(front=1.,rear=1.,left=1.,right=1.)
        r=plan(room(True),dict(x_m=.55,y_m=.55,yaw_rad=0.),cfg)
        self.assertEqual(r['state'],'BLOCKED');self.assertGreater(r['frontier_count'],0)

    def test_target_path_stays_on_known_free_cells_and_never_crosses_wall(self):
        s=room(True);data=bytearray(s['data'])
        for y in range(4,36):data[y*50+27]=100
        s['data']=bytes(data);r=plan(s,POSE,profile())
        self.assertEqual(r['state'],'FRONTIERS_PRESENT')
        for x,y in r['path']:self.assertEqual(data[int(y/.1)*50+int(x/.1)],0)
        self.assertTrue(any(y>3.6 for x,y in r['path']))

    def test_rotated_origin_and_outside_pose(self):
        s=room(True);s['origin']=[10.,20.,math.pi/2]
        p=dict(x_m=10.-POSE['y_m'],y_m=20.+POSE['x_m'],yaw_rad=math.pi/2)
        r=plan(s,p,profile());self.assertEqual(r['state'],'FRONTIERS_PRESENT')
        self.assertAlmostEqual(r['goal']['yaw_rad'],math.pi/2,delta=.3)
        self.assertEqual(plan(s,POSE,profile())['state'],'BLOCKED')

    def test_complete_needs_stable_content_distinct_maps_time_and_travel(self):
        cfg=profile();cfg['coverage_min_travel_m']=.5;t=Tracker(cfg);r=plan(room(),POSE,cfg)
        for now,rev in [(0.,1),(8.,2),(16.,3)]:t.observe(r,now,rev,40.,1.)
        self.assertTrue(t.complete);self.assertEqual(t.status()['state'],'COMPLETE')
        for condition in ['revision','travel','duration']:
            t=Tracker(cfg)
            for now,rev in [(0.,1),(8.,2),(16.,3)]:
                t.observe(r,now,1 if condition=='revision' else rev,5. if condition=='duration' else 40.,0. if condition=='travel' else 1.)
            self.assertFalse(t.complete)

    def test_new_frontier_or_map_change_resets_confirmation(self):
        cfg=profile();t=Tracker(cfg);closed=plan(room(),POSE,cfg)
        t.observe(closed,0.,1,40.,1.);t.observe(closed,10.,2,50.,1.)
        t.observe(plan(room(True),POSE,cfg),16.,3,56.,1.)
        self.assertFalse(t.complete)
        t.observe(closed,17.,4,57.,1.);self.assertFalse(t.complete)

    def test_manual_assist_slows_stops_and_never_steers_without_input(self):
        c=profile();clear=fixtures.CLEAR
        # At .1 m/s, 30 cm is outside the stopping-distance braking region.
        (x,z),_=manual_assist((.1,0.),{**clear,'front_m':.12},.01,c)
        self.assertGreater(x,0);self.assertLess(x,.1);self.assertEqual(z,0)
        self.assertEqual(manual_assist((.1,0.),{**clear,'front_m':.05},.01,c)[0],(0.,0.))
        self.assertEqual(manual_assist((.1,0.),clear,2.,c)[0],(0.,0.))
        c['vehicle']='articulated'
        self.assertEqual(manual_assist((0.,.3),clear,.01,c)[0],(0.,0.))

    def test_guidance_keeps_speed_and_curvature_limits_and_stale_sensor_stop(self):
        auto=AutoMapper(profile());message=dict(action='START',runId=fixtures.RUN,maxDurationSec=180,stopOnReturn=False)
        auto.accept(message,0.,POSE,.9)
        x,z=auto.current(.1,fixtures.CLEAR,.01,POSE,True,guidance={'yaw':.1,'hold':False})
        self.assertGreater(x,0);self.assertLessEqual(x,auto.cfg['speed_mps']);self.assertGreater(z,0)
        self.assertEqual(auto.current(.2,fixtures.CLEAR,1.,POSE,True,guidance={'yaw':0.,'hold':False}),(0.,0.))
        self.assertEqual(auto.reason,'LIDAR_STALE')

    def test_trailer_turns_forward_with_bounded_radius_and_observes_without_pivot(self):
        cfg=profile();cfg['vehicle']='articulated';auto=AutoMapper(cfg)
        auto.accept(dict(action='START',runId=fixtures.RUN,maxDurationSec=180,stopOnReturn=False),0.,POSE,.9)
        view={**fixtures.CLEAR,'arc_left_clear':True,'arc_right_clear':True}
        x,z=auto.current(.1,view,.01,POSE,True,guidance={'yaw':math.pi/2,'hold':False})
        self.assertGreater(x,0);self.assertGreater(z,0);self.assertGreaterEqual(x/z,cfg['min_turn_radius_m'])
        self.assertEqual(auto.current(.2,view,.01,POSE,True,guidance={'yaw':math.pi/2,'hold':True}),(0.,0.))
        self.assertEqual(auto.phase,'RUNNING')

    def test_new_obstacle_stops_motion_even_with_a_previous_clear_frontier_path(self):
        auto=AutoMapper(profile())
        auto.accept(dict(action='START',runId=fixtures.RUN,maxDurationSec=180,stopOnReturn=False),0.,POSE,.9)
        velocity=auto.current(.1,{**fixtures.CLEAR,'front_m':.05},.01,POSE,True,guidance={'yaw':0.,'hold':False})
        self.assertEqual(velocity,(0.,0.));self.assertEqual(auto.reason,'FRONT_OBSTACLE_TOO_CLOSE')
        self.assertFalse(auto.status(.1)['coverage_complete'])

    def test_completed_status_contract_requires_real_completion_evidence(self):
        schema=json.loads((ROOT/'handoff/mapping-autonomy-status.schema.json').read_text())
        v=Draft202012Validator(schema)
        status=dict(state='STOPPED',finished=True,reason='COVERAGE_COMPLETE',coverage_complete=True,exploration_mode='frontier',
                    exploration=dict(enabled=True,state='COMPLETE',frontier_count=0))
        self.assertTrue(v.is_valid(status))
        for change in [{'reason':'TIME_LIMIT'},{'exploration':{'enabled':True,'state':'BLOCKED','frontier_count':1}},{'state':'RUNNING'}]:
            self.assertFalse(v.is_valid({**status,**change}))

    def test_virtual_room_exploration_advances_frontiers_then_confirms_completion(self):
        cfg=profile();auto=AutoMapper(cfg);tracker=Tracker(cfg)
        pose=dict(x_m=1.05,y_m=2.05,yaw_rad=0.)
        message=dict(action='START',runId=fixtures.RUN,maxDurationSec=180,stopOnReturn=False)
        auto.accept(message,0.,pose,.9)
        w,h=80,40;known=22
        for step in range(1,260):
            now=step*.5
            known=max(known,min(77,int(pose['x_m']/.1)+16))
            data=bytearray([255]*(w*h))
            for y in range(3,37):
                for x in range(3,known+1):data[y*w+x]=100 if x in (3,77) or y in (3,36) else 0
            snap=dict(width=w,height=h,resolution=.1,origin=[0.,0.,0.],frame_id='map',data=bytes(data))
            result=plan(snap,pose,cfg);self.assertNotEqual(result['state'],'BLOCKED')
            tracker.observe(result,now,step,now,auto.travel)
            auto.accept({**message,'action':'RENEW'},now,pose,.9)
            x,z=auto.current(now,fixtures.CLEAR,.01,pose,True,guidance=guidance(result,pose),hold=result['state']=='NO_FRONTIERS')
            self.assertAlmostEqual(z,0.,places=9,msg='Straight virtual room needs no turn')
            pose['x_m']+=x*.5
            if tracker.complete:break
        self.assertTrue(tracker.complete)
        self.assertGreater(auto.travel,3.)
        self.assertEqual(result['frontier_count'],0)


class AsyncTests(unittest.IsolatedAsyncioTestCase):
    async def test_arrival_preview_is_one_shot_and_never_replays_after_failure_or_map_change(self):
        cfg=profile()
        cfg.update(frontier_controller='nav2', visit_known_space=True)
        snapshot=room()
        target={**POSE,'x_m':POSE['x_m']+.05}
        for case in ('fresh','failed','map','drift','yaw','expired','deferred','same','run','passage'):
            with self.subTest(case=case):
                worker=FrontierWorker(cfg)
                worker.poll(snapshot,POSE,1,1.,fixtures.RUN,10.,1.,active_goal=target)
                await worker.task
                candidate,_=worker.poll(snapshot,POSE,1,1.2,fixtures.RUN,10.2,1.,active_goal=target)
                if case=='passage':candidate['passage']=object()
                worker.exclude_goal(candidate['goal'] if case=='same' else target,1.21,
                                    radius=.12,ttl=5.,arrived=case!='failed')
                if case=='deferred':worker.defer_cluster(candidate['goal'],1.22)
                pose=dict(POSE)
                if case=='drift':pose['y_m']+=.20
                if case=='yaw':pose['yaw_rad']+=.30
                result,err=worker.poll(room(True) if case=='map' else snapshot,pose,2,
                                       2.1 if case=='expired' else 1.3,'other' if case=='run' else fixtures.RUN,10.3,1.)
                self.assertIsNone(err)
                if case=='fresh':
                    self.assertEqual(result['goal'],candidate['goal'])
                    self.assertTrue(result['handoff'])
                else:self.assertIsNone(result)
                self.assertIsNone(worker.handoff)
                self.assertIsNone(worker.tracker.result)
                self.assertFalse(worker.tracker.complete)
                await worker.task

    async def test_preview_refresh_only_accelerates_close_to_active_goal(self):
        cfg=profile();cfg.update(frontier_controller='nav2', visit_known_space=True)
        worker=FrontierWorker(cfg)
        snapshot=room()
        worker.poll(snapshot,POSE,1,1.,fixtures.RUN,10.,1.)
        await worker.task
        worker.poll(snapshot,POSE,2,1.5,fixtures.RUN,10.5,1.,active_goal={**POSE,'x_m':1.})
        self.assertIsNone(worker.task)
        worker.poll(snapshot,POSE,3,1.6,fixtures.RUN,10.6,1.,active_goal={**POSE,'x_m':2.1})
        pending=worker.task
        self.assertIsNotNone(pending)
        worker.poll(snapshot,POSE,4,1.8,fixtures.RUN,10.8,1.,active_goal={**POSE,'x_m':2.1})
        self.assertIs(worker.task,pending)
        await pending

    async def test_cluster_cooldown_rejects_pending_plan_survives_timeout_and_expires(self):
        cfg = profile()
        cfg.update(frontier_controller='nav2', visit_known_space=False)
        worker = FrontierWorker(cfg)
        snapshot = room(True)
        worker.poll(snapshot, POSE, 1, 1., fixtures.RUN, 10., 1.)
        old = await worker.task
        worker.defer_cluster(old['goal'], 1., ttl=5.)
        self.assertEqual(worker.poll(snapshot, POSE, 2, 1.1, fixtures.RUN, 10.1, 1.), (None, None))
        self.assertEqual((await worker.task)['reason'], 'FRONTIER_CLUSTER_DEFERRED')
        worker.reset('same-map', keep_visited=True)
        worker.poll(snapshot, POSE, 3, 4., 'same-map', 0., 0.)
        self.assertEqual((await worker.task)['reason'], 'FRONTIER_CLUSTER_DEFERRED')
        worker.poll(snapshot, POSE, 4, 6., 'same-map', 2., 0.)
        self.assertEqual((await worker.task)['reason'], 'APPROACH_FRONTIER')
        worker.defer_cluster(old['goal'], 7.)
        worker.reset('new-map')
        self.assertFalse(worker.deferred)

    async def test_rejected_goal_during_pending_plan_replans_without_false_timeout(self):
        worker=FrontierWorker(profile());worker.run=fixtures.RUN
        pending=asyncio.get_running_loop().create_future();worker.task=pending;worker.submitted_at=10.
        worker.exclude_goal(dict(x_m=1.,y_m=1.),10.1)
        result,error=worker.poll(room(),POSE,1,10.2,fixtures.RUN,30.,1.)
        self.assertIsNone(error);self.assertIsNone(result);self.assertEqual(worker.submitted_at,10.)
        pending.set_result(plan(room(True),POSE,profile()))
        result,error=worker.poll(room(),POSE,2,10.3,fixtures.RUN,30.,1.)
        self.assertIsNone(error);self.assertIsNone(result);self.assertIsNot(worker.task,pending)
        await worker.task

    async def test_completed_plan_is_replaced_after_polling_pauses_for_room_exit(self):
        worker=FrontierWorker(profile())
        worker.poll(room(True),POSE,1,10.,fixtures.RUN,30.,1.)
        old_task=worker.task
        await old_task
        worker.invalidate_plan()

        result,error=worker.poll(room(True),POSE,2,18.,fixtures.RUN,38.,1.6)

        self.assertIsNone(result)
        self.assertIsNone(error)
        self.assertIsNot(worker.task,old_task)
        self.assertEqual(worker.pending_revision,2)
        await worker.task

    async def test_map_flicker_does_not_restart_the_stationary_wait_timer(self):
        worker=FrontierWorker(profile());worker.tracker.progress_signature='one'
        self.assertFalse(worker.no_progress(100.,True))
        self.assertFalse(worker.no_progress(107.,True))
        self.assertTrue(worker.no_progress(109.,True))
        worker.tracker.progress_signature='two'
        self.assertTrue(worker.no_progress(117.,True))
        self.assertFalse(worker.no_progress(130.,False))
        self.assertFalse(worker.no_progress(131.,True))

    def navigator(self):
        from mediassist.mapping_navigator import MappingNavigator
        adapter=NS(stop=AsyncMock(return_value=True),navigation_velocity=Mock(return_value=((0.,0.,0.),True)))
        exploration=NS(cfg=profile(),exclude_goal=Mock())
        nav=MappingNavigator(adapter,exploration);nav.target=dict(x_m=3.,y_m=2.55,yaw_rad=0.)
        nav.result=asyncio.get_running_loop().create_future();nav.started=nav.progress_at=0.
        nav.progress_pose=dict(POSE);nav.best_distance=.95
        return nav

    async def test_stationary_nav2_goal_is_replaced_after_eight_seconds(self):
        nav=self.navigator()
        modules={'geometry_msgs.msg':NS(PoseStamped=Mock()),'nav2_msgs.action':NS(NavigateToPose=Mock())}
        with patch.dict(sys.modules,modules):
            _,reason=await nav.tick({},POSE,7.9)
            self.assertTrue(nav.active)
            velocity,reason=await nav.tick({},POSE,8.1)
        self.assertEqual(reason,'REPLANNING_STALLED_FRONTIER');self.assertEqual(velocity,(0.,0.,0.))
        self.assertIsNone(nav.target);self.assertIsNone(nav.side);self.assertTrue(nav.side_pending)
        nav.adapter.stop.assert_awaited_once()
        self.assertEqual(nav.exploration.exclude_goal.call_args.kwargs,dict(ttl=20.,radius=.25))

    async def test_stationary_goal_with_fresh_near_zero_odometry_replans_after_two_seconds(self):
        nav=self.navigator()
        modules={'geometry_msgs.msg':NS(PoseStamped=Mock()),'nav2_msgs.action':NS(NavigateToPose=Mock())}
        with patch.dict(sys.modules,modules):
            for now in (1.,2.9):
                nav.adapter.odom_twist_sample=((0.,0.,0.),now)
                _,reason=await nav.tick({},POSE,now)
                self.assertEqual(reason,'FOLLOW_FRONTIER_NAV2')
            nav.adapter.odom_twist_sample=((0.,0.,0.),3.)
            velocity,reason=await nav.tick({},POSE,3.)

        self.assertEqual((velocity,reason),((0.,0.,0.),'REPLANNING_STATIONARY_FRONTIER'))
        nav.adapter.stop.assert_awaited_once()

    async def test_real_translation_retains_a_route_around_a_wall(self):
        nav=self.navigator();pose={**POSE,'x_m':POSE['x_m']-.1}
        modules={'geometry_msgs.msg':NS(PoseStamped=Mock()),'nav2_msgs.action':NS(NavigateToPose=Mock())}
        with patch.dict(sys.modules,modules):
            await nav.tick({},pose,4.)
            await nav.tick({},pose,10.)
        self.assertTrue(nav.active);nav.adapter.stop.assert_not_awaited()

    async def test_total_goal_timeout_limits_endless_small_oscillation(self):
        nav=self.navigator();pose={**POSE,'x_m':POSE['x_m']-.1};nav.progress_at=59.
        modules={'geometry_msgs.msg':NS(PoseStamped=Mock()),'nav2_msgs.action':NS(NavigateToPose=Mock())}
        with patch.dict(sys.modules,modules):
            _,reason=await nav.tick({},pose,60.1)
        self.assertEqual(reason,'REPLANNING_STALLED_FRONTIER');self.assertIsNone(nav.target)
        self.assertIsNone(nav.side);self.assertTrue(nav.side_pending)

    async def test_planner_starts_in_background_then_returns_and_resets_run(self):
        worker=FrontierWorker(profile())
        r,error=worker.poll(room(True),POSE,1,0.,fixtures.RUN,0.,0.)
        self.assertIsNone(r);self.assertIsNone(error)
        await worker.task
        r,error=worker.poll(room(True),POSE,2,.2,fixtures.RUN,.2,0.)
        self.assertEqual(r['state'],'FRONTIERS_PRESENT')
        worker.reset('new-run');self.assertIsNone(worker.tracker.result)

    async def test_slow_planner_waits_without_starting_a_duplicate_and_has_a_hard_limit(self):
        worker=FrontierWorker(profile());pending=asyncio.get_running_loop().create_future()
        worker.run=fixtures.RUN;worker.task=pending;worker.submitted_at=0.
        self.assertEqual(worker.poll(room(),POSE,1,3.1,fixtures.RUN,30.,1.),(None,None))
        self.assertIs(worker.task,pending)
        self.assertEqual(worker.poll(room(),POSE,1,6.01,fixtures.RUN,33.,1.),(None,'EXPLORATION_PLAN_TIMEOUT'))
        pending.cancel()

    async def test_late_result_retries_once_on_a_current_map(self):
        worker=FrontierWorker(profile());pending=asyncio.get_running_loop().create_future()
        worker.run=fixtures.RUN;worker.task=pending;worker.submitted_at=0.
        pending.set_result(plan(room(True),POSE,worker.cfg))
        self.assertEqual(worker.poll(room(True),POSE,2,3.1,fixtures.RUN,30.,1.),(None,None))
        self.assertTrue(worker.late_retry)
        self.assertIsNot(worker.task,pending)
        await worker.task
        result,error=worker.poll(room(True),POSE,3,3.2,fixtures.RUN,31.,1.)
        self.assertIsNone(error)
        self.assertEqual(result['state'],'FRONTIERS_PRESENT')
        self.assertFalse(worker.late_retry)

    async def test_mapping_loop_publishes_zero_and_complete_flag_only_for_fresh_confirmed_map(self):
        fixture=fixtures.MappingIntegrationTests();item,_=fixture.manager()
        item.revision=10;item.grid=(room(),10.);item.auto=AutoMapper(profile())
        item.auto.accept(dict(action='START',runId=fixtures.RUN,maxDurationSec=180,stopOnReturn=False),0.,POSE,.9)
        item.auto.deadline=11.;item.auto.travel=1.;item.auto_selected=True
        worker=FrontierWorker(item.auto.cfg);worker.run=fixtures.RUN
        result=plan(room(),POSE,item.auto.cfg)
        for now,rev in [(0.,1),(8.,2),(16.,3)]:worker.tracker.observe(result,now,rev,40.,1.)
        item.exploration=worker;worker.observed_at=10.;worker.submitted_at=10.
        item.adapter.telemetry=lambda:{'odom_speed':{'age_sec':.01},'map_pose':{'fresh':True,'value':POSE},'gate':{'value':{'reason':'CLEAR'}}}
        def twist():return NS(linear=NS(x=0.,y=0.,z=0.),angular=NS(x=0.,y=0.,z=0.))
        with patch('mediassist.mapping.time.monotonic',return_value=10.),patch.dict(sys.modules,{'geometry_msgs.msg':NS(Twist=twist)}):
            await item.tick(True,True)
        self.assertEqual(item.auto.reason,'COVERAGE_COMPLETE')
        self.assertTrue(item.state['autonomy']['coverage_complete'])
        self.assertEqual(item.velocity.publish.call_args.args[0].linear.x,0.)
        self.assertFalse(item.adapter.lease_message.call_args.args[0])

    async def test_return_detects_updated_map_and_keeps_session_open(self):
        fixture=fixtures.MappingIntegrationTests();item,_=fixture.manager()
        item.auto=AutoMapper(profile())
        item.auto.cfg.update(frontier_controller='nav2',stop_on_return=True)
        item.auto.accept(dict(action='START',runId=fixtures.RUN,maxDurationSec=180,stopOnReturn=True),9.9,POSE,1.)
        item.auto_selected=True
        item.auto.departed=True
        item.auto.complete_frontier_coverage({**POSE,'x_m':3.},True)
        worker=FrontierWorker(item.auto.cfg);worker.run=fixtures.RUN
        worker.tracker.complete=True;worker.tracker.result=plan(room(),POSE,item.auto.cfg)
        worker.poll=Mock(return_value=(None,None))
        item.exploration=worker;item.revision=10;item.grid=(room(True),10.)
        item.navigator=NS(active=True,target=None,egress=None,side=None,record_trail=Mock())
        async def stop():item.navigator.active=False
        item.navigator.stop=AsyncMock(side_effect=stop)
        item.adapter.telemetry=lambda:{'odom_speed':{'age_sec':.01},'map_pose':{'fresh':True,'value':POSE},'gate':{'value':{'reason':'CLEAR'}}}
        def twist():return NS(linear=NS(x=0.,y=0.,z=0.),angular=NS(x=0.,y=0.,z=0.))
        with patch('mediassist.mapping.time.monotonic',return_value=10.),patch.dict(sys.modules,{'geometry_msgs.msg':NS(Twist=twist)}):
            await item.tick(True,True)
        item.navigator.stop.assert_awaited()
        worker.poll.assert_called_once()
        self.assertEqual(item.auto.phase,'RUNNING')
        self.assertFalse(item.auto.returning)
        self.assertFalse(item.state['autonomy']['coverage_complete'])
        self.assertNotEqual(item.state['autonomy']['exploration']['state'],'COMPLETE')
        self.assertTrue(item.state['session_open'])

    async def test_restart_after_time_limit_reuses_visited_floor_in_same_session(self):
        from uuid import uuid4
        fixture=fixtures.MappingIntegrationTests();item,packets=fixture.manager()
        worker=FrontierWorker(item.auto.cfg);item.exploration=worker
        options=dict(action='START',runId=fixtures.RUN,maxDurationSec=180,stopOnReturn=False)
        packet=packets.stop_packet(durationMs=900,autonomy=options)
        with patch('mediassist.mapping.time.monotonic',return_value=10.):
            item.receive_control(packet,packet['transportSessionId'],True,True)
            worker.visited=[(2.,2.)]
            item.auto.stop('TIME_LIMIT')
            packet=packets.stop_packet(sequenceNo=2,durationMs=900,autonomy={**options,'runId':str(uuid4())})
            item.receive_control(packet,packet['transportSessionId'],True,True)
            self.assertEqual(worker.visited,[(2.,2.)])
            item.auto.stop('OPERATOR_STOP')
            packet=packets.stop_packet(sequenceNo=3,durationMs=900,autonomy={**options,'runId':str(uuid4())})
            item.receive_control(packet,packet['transportSessionId'],True,True)
            self.assertEqual(worker.visited,[])


if __name__=='__main__':unittest.main()
