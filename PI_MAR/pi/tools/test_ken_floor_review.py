"""Exercise the Ken-only review from registered samples to both SOS request bodies."""
import asyncio
from datetime import datetime,timezone
import json
import sys
import time
from types import SimpleNamespace as NS
from unittest import IsolatedAsyncioTestCase, TestCase
from unittest.mock import AsyncMock,Mock,patch
from uuid import uuid4
import numpy as np

from mediassist.contracts import StepError
from mediassist.fall_location_update import PendingLocations
from mediassist.fall_observation import FallObservation,report_identity
from mediassist.ken_floor_review import KenFloorReview
from mediassist.media_runtime import overlay_value

if __package__:
    from .test_ken_estimate import scene
    from .test_fall_ranging import observer,MODULES,S,REV,SIZE,detection,exposure
else:
    from test_ken_estimate import scene
    from test_fall_ranging import observer,MODULES,S,REV,SIZE,detection,exposure


def iso(when):
    return datetime.fromtimestamp(when,timezone.utc).isoformat()


def fixture():
    ob=observer()
    _,_,_,ob.config['depth'],tf,worker,grid=scene()
    worker['navigation_session']['session_id']=S
    ob.adapter.worker=worker
    ob.adapter.tf_buffer.lookup_transform=lambda *args:NS(transform=tf)
    return ob,grid


def sample(at,joint=False,track=None,moving=False,provider=False):
    result,box,pair,*_=scene(joint=joint)
    for item in pair:
        item.header.stamp=NS(sec=int(at),nanosec=int((at-int(at))*1e9))
    box.update(track_id=track,state='PERSON_ON_FLOOR' if provider else 'PERSON')
    result['overlay'].update(tracking_revision=REV,captured_at=iso(at),camera_moving=moving)
    result.update(confidence=.9,suspected_fall=provider,detection_kind='PERSON_ON_FLOOR' if provider else None)
    return result,pair


def update(r,ob,value,revision=(S,1)):
    result,pair=value
    top=result['overlay']
    return r.update(ob,result,pair,SIZE,top['captured_at'],'stream',revision,top['camera_moving'])


class ReviewTests(TestCase):
    def setUp(self):
        self.ob,grid=fixture()
        self.r=KenFloorReview()
        self.start=time.time()-1.18
        for p in (patch.dict(sys.modules,MODULES),patch('mediassist.ken_estimate._session_grid',return_value=grid)):
            p.start()
            self.addCleanup(p.stop)

    def test_box_and_single_joint_are_estimates_not_anchors(self):
        for joint,method in ((False,'KEN_BOX_CLUSTER'),(True,'KEN_JOINT_CLUSTER')):
            r=KenFloorReview()
            for i in range(3):
                before,pair=sample(self.start+i*.3,joint)
                res,est,_=update(r,self.ob,(before,pair))
                self.assertIsNone(before['overlay']['detections'][0]['track_id'])
                self.assertFalse(before['suspected_fall'])
                self.assertEqual(res['suspected_fall'],i==2)
                self.assertEqual(est is not None,i>=(1 if joint else 2))
            self.assertEqual(est.key,report_identity(res,'stream'))
            self.assertNotIn('keypoints',res['person'])
            self.assertEqual(est.method,method)
            self.assertEqual(est.location['rangeM'],.7)
            self.assertNotIn('estimateMethod',est.location)
            packet=overlay_value(dict(res['overlay'],status='OK'))
            box=overlay_value(packet)['detections'][0]
            self.assertEqual((box['map_quality'],box['estimate_method']),('ESTIMATED',method))

    def test_no_upgrade_from_replay_stationary_gap_or_conflicting_identity(self):
        frames=[sample(self.start+i*.25,track=8 if i<2 else 9) for i in range(4)]
        for v in [frames[0],frames[0],*frames]:
            res,est,_=update(self.r,self.ob,v)
            self.assertFalse(res['suspected_fall'])
            self.assertIsNone(est)
        expired=sample(time.time()-5,track=9)
        self.assertIsNone(update(self.r,self.ob,expired)[1])

    def test_moving_requests_observation_then_restarts_consensus_at_rest(self):
        for i in range(3):
            res,est,candidate=update(self.r,self.ob,sample(self.start+i*.28,moving=True))
            self.assertFalse(res['suspected_fall'])
            self.assertIsNone(est)
        self.assertEqual(candidate['phase'],'OBSERVATION_CANDIDATE')
        self.assertNotIn('min_keypoint_confidence',candidate['visual_quality'])
        res,est,hold=update(self.r,self.ob,sample(self.start+.87))
        self.assertFalse(res['suspected_fall'])
        self.assertIsNone(est)
        self.assertIsNone(hold)

    def test_one_joint_consensus_and_end_on_box_timing(self):
        for index in range(2):
            result,est,_=update(self.r,self.ob,sample(self.start+.55*index,True))
            self.assertEqual(result['suspected_fall'],index==1)
        self.assertEqual(est.method,'KEN_JOINT_CLUSTER')
        self.r.reset()
        for i in range(4):
            result,pair=sample(self.start+.36*i)
            b=result['overlay']['detections'][0]['bbox']
            pixels=np.frombuffer(pair[1].data,dtype='<u2').reshape(120,160).copy()
            pixels[:,40:70]=2000
            pixels[:,90:120]=2000
            pair[1].data=pixels.tobytes()
            b[0],b[2]=.4375,.125
            result,est,_=update(self.r,self.ob,(result,pair))
            self.assertEqual(result['suspected_fall'],i==3)
        self.assertEqual(est.method,'KEN_BOX_CLUSTER')

    def test_new_native_track_does_not_detach_pending_event_or_mutate_zone_track(self):
        for i in range(3):
            res,est,_=update(self.r,self.ob,sample(self.start+i*.3))
        initial=est.key
        result,pair=sample(self.start+.92,joint=True,track=21)
        target=dict(track_id=21,tracking_revision=REV,bbox=result['overlay']['detections'][0]['bbox'])
        result.update(floor_candidate=dict(track_id=21,person=target),observation_candidate=target)
        changed,est,_=update(self.r,self.ob,(result,pair))
        self.assertEqual(report_identity(changed,'stream'),initial)
        self.assertEqual(changed['observation_candidate']['track_id'],initial[2])
        self.assertEqual(result['floor_candidate']['person']['track_id'],21)
        self.assertEqual(result['overlay']['detections'][0]['track_id'],21)

    def test_no_estimate_for_upright_base_multiple_or_mismatched_frames(self):
        for mode in ('upright','base','multiple','stale_pair'):
            for i in range(4):
                result,pair=sample(self.start+i*.28)
                box=result['overlay']['detections'][0]
                if mode=='upright':box['bbox']=[.44,.05,.12,.85]
                if mode=='base':box['pose_source']='BASE'
                if mode=='multiple':result['overlay']['detections'].append(dict(box,track_id=18))
                if mode=='stale_pair':
                    for item in pair:item.header.stamp.sec-=2
                value,est,_=update(self.r,self.ob,(result,pair))
                self.assertFalse(value['suspected_fall'])
                self.assertIsNone(est)

    def test_visual_alert_immediate_even_without_depth_then_base_only_if_pose_unavailable(self):
        value,_=sample(self.start,provider=True)
        res,est,_=update(self.r,self.ob,(value,None))
        self.assertTrue(res['suspected_fall'] and res['visual_review_eligible'])
        self.assertIsNone(est)
        self.ob.current_revision=self.ob.stationary_revision=lambda:None
        for i in range(3):
            res,est,_=update(self.r,self.ob,sample(self.start+.25+i*.30),None)
            self.assertIsNone(est)
        self.assertTrue(res['suspected_fall'])
        self.assertNotIn('baseXY',str(res))


class ReportTests(IsolatedAsyncioTestCase):
    async def test_only_local_depth_observation_can_request_a_hold_without_keypoints(self):
        ob,grid=fixture()
        ob.monitoring_session=S
        controller=FallObservation(ob)
        controller.run=AsyncMock()
        step=dict(stepType='MOVE',params=dict(mode='PATROL'),jobId='a',jobStepId='b',operationKey='op')
        worker=NS(connection_ready=True,shutting_down=False,session_fault=False,active=step,
                  manual_context=lambda:None,adapter=NS(begin_fall_motion_hold=Mock()))
        r=KenFloorReview()
        start=time.time()-.86
        with patch.dict(sys.modules,MODULES),patch('mediassist.ken_estimate._session_grid',return_value=grid):
            for i in range(3):
                res,_,candidate=update(r,ob,sample(start+.32*i,moving=True))
        self.assertTrue(candidate)
        res['observation_candidate']=candidate
        args=worker,res,res['overlay']['captured_at'],time.monotonic(),'stream'
        controller.offer(*args,depth_candidate=dict(candidate))
        worker.adapter.begin_fall_motion_hold.assert_not_called()
        controller.offer(*args,depth_candidate=candidate)
        worker.adapter.begin_fall_motion_hold.assert_called_once()
        await controller.task
        controller.run.assert_awaited_once()

    async def test_refine_box_to_joint_to_two_points_on_one_event_only(self):
        ob,grid=fixture()
        updates=PendingLocations()
        track=('stream',REV,8)
        start=time.time()-1.30
        event=dict(eventId=str(uuid4()),monitoringSessionId=S,trackId=8,trackingRevision=REV,detectedAt=iso(start-.4))
        receipt=dict(detectionEventId=event['eventId'],incidentId=str(uuid4()),locationPending=True)
        updates.accepted(event,receipt,track,(S,1))
        ob.be.request.side_effect=lambda path,body,timeout:dict(receipt,estimateMethod=body.get('estimateMethod'))
        r=KenFloorReview()
        with patch.dict(sys.modules,MODULES),patch('mediassist.ken_estimate._session_grid',return_value=grid):
            for i in range(5):
                frame=sample(start+i*.28,joint=i>=3,track=8)
                result,est,_=update(r,ob,frame)
                updates.observe(ob,result,frame[1],SIZE,iso(start+i*.28),'stream',(S,1),False,estimate=est)
                if updates.upload:await updates.upload
            bodies=[call.args[1] for call in ob.be.request.call_args_list]
            self.assertEqual([body['estimateMethod'] for body in bodies],['KEN_BOX_CLUSTER','KEN_JOINT_CLUSTER'])
            for b in bodies:self.assertNotIn('patientLocation',b)
            verified=observer()
            verified.be=ob.be
            for ms in (0,200):
                updates.observe(verified,detection(),exposure(ms),SIZE,iso(time.time()),'stream',(S,1),False)
            await updates.upload
            self.assertFalse(updates.entries)
            self.assertIn('patientLocation',ob.be.request.call_args.args[1])
            self.assertEqual(ob.be.request.call_count,3)
            for call in ob.be.request.call_args_list:
                self.assertEqual(call.args[0],'/api/v1/pi/fall-events/'+event['eventId']+'/location')
        await updates.close()

    async def exercise(self,checkpoint,joint,visual=False):
        ob,grid=fixture()
        ob.config.update(rate_hz=4,min_available_memory_mb=512,cooldown_sec=60,request_timeout_sec=.5,token_file='unused')
        ob.monitoring_session=S
        ob.work=ob.monitor_state=ob.last_stationary_limb=None
        ob.camera={}
        ob.health_at=ob.ground_warning_at=0.
        ob.monitor_health=Mock()
        ob.monitor_counts=dict(no_frame=0,submitted=0,ok=0,failed=0,dropped=0)
        ob.last_provider_error=None
        ob.observation=NS(offer=Mock(),report_id=Mock(return_value=None),report_finished=Mock(),close=AsyncMock())
        ob.restricted_enabled=True
        ob.restricted=NS(close=AsyncMock(),update=Mock())
        ob.display_overlay=Mock()
        step=dict(jobStepId=str(uuid4()),stepType='EXECUTE_SENSING',params=dict(window_sec=1.5,fall_detection=True))
        worker=NS(connection_ready=True,shutting_down=False,session_fault=False,staff_qr=None,active=step if checkpoint else None)
        ob.monitor_worker=worker
        calls=[]
        def send(path,body,**kwargs):
            calls.append((path,body))
            return dict(detectionEventId=calls[0][1]['eventId'],incidentId=str(uuid4()),locationPending=True,
                        estimateMethod=body.get('estimateMethod'))
        ob.be.request.side_effect=send
        frames=[]
        start=time.time()-.89
        class Cam:
            def __init__(self,*args,**kwargs):
                self.depth=self.preview=self
            def take_sample_with_header(self,_):
                if len(frames)>=5:raise asyncio.CancelledError()
                idx=len(frames)
                at=start+idx*.31
                frames.append(sample(at,joint,provider=visual and idx==0))
                return (b'',160,120,480,'rgb8',iso(at),time.monotonic()),idx
            def for_rgb(self,idx,*args):
                return None if visual and not idx else frames[idx][1]
            async def set_enabled(self,_):pass
        ob.analyze=lambda *args:frames[-1][0]
        with patch.dict(sys.modules,MODULES),patch('mediassist.patrol_fall.Capture',Cam), \
                patch('mediassist.ken_estimate._session_grid',return_value=grid), \
                patch('mediassist.media_runtime.audio_reserved',return_value=False), \
                patch('mediassist.patrol_fall.enough_memory',return_value=True), \
                patch('mediassist.patrol_fall.read_token',return_value='test'), \
                patch('mediassist.patrol_fall.encode_jpeg',side_effect=lambda s,c:dict(jpeg=b'x',width=160,height=120,captured_at=s[-2])):
            if checkpoint:
                with self.assertRaises(StepError) as err:await ob.observe(step)
                self.assertEqual(err.exception.code,'PATROL_FALL_REVIEW_REQUIRED')
            else:
                with self.assertRaises(asyncio.CancelledError):await asyncio.wait_for(ob.monitor(worker),3.)
        for call in ob.restricted.update.call_args_list:
            native=call.args[1]['overlay']['detections'][0]
            self.assertIsNone(native.get('track_id'))
            self.assertNotIn('estimate_method',native)
        self.assertGreater(ob.restricted.update.call_count,0)
        self.assertEqual(len(calls),2 if visual else 1)
        self.assertEqual(calls[0][0],'/api/v1/pi/patrol-fall-events' if checkpoint else '/api/v1/pi/fall-events')
        body=calls[0][1]
        self.assertTrue(body['visualReview'])
        self.assertEqual(body['detectionKind'],'PERSON_ON_FLOOR')
        self.assertNotIn('patientLocation',body)
        if visual:
            self.assertNotIn('patientLocationEstimate',body)
            self.assertEqual(calls[-1][0],calls[0][0]+'/'+body['eventId']+'/location')
        final=calls[-1][1]
        self.assertEqual(final['estimateMethod'],'KEN_JOINT_CLUSTER' if joint else 'KEN_BOX_CLUSTER')
        self.assertEqual(final['patientLocationEstimate']['xM'],.7)

    async def test_continuous_first_post_includes_cluster_for_untracked_box(self):
        await self.exercise(False,False)

    async def test_visual_pulse_does_not_wait_for_later_single_joint_depth(self):
        await self.exercise(False,True,True)

    async def test_checkpoint_posts_both_estimate_types(self):
        for joint in (False,True):
            await self.exercise(True,joint)
