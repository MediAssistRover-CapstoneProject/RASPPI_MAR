"""Synthetic registered depth exposures, no camera, motor or HTTP access."""
import asyncio
from datetime import datetime, timezone
import json
import sys
import time
from types import SimpleNamespace as NS
from unittest import TestCase, IsolatedAsyncioTestCase
from unittest.mock import Mock, patch
from uuid import uuid4

import cv2  # Load native bindings before the scoped ROS module substitutions.
import numpy as np

from mediassist.fall_depth import project_person
from mediassist.fall_location_update import PendingLocations
from mediassist.fall_ranging import add_ranges, alternative_anchors, ray_blocked
from mediassist.patrol_fall import PatrolFallObserver

S, REV = str(uuid4()), str(uuid4())
SIZE=(160,120)
CONFIG=dict(rgb_rectified=False,floor_z_m=0.,end_on_max_height_m=.30)
TF = NS(translation=NS(x=0.,y=0.,z=.05),rotation=NS(x=-.5,y=.5,z=-.5,w=.5))
MODULES = {'rclpy.time':NS(Time=NS(from_msg=lambda v:v)), 'tf2_ros':NS(TransformException=RuntimeError)}


def exposure(ms=0, z=700, skew=0):
    def header(n):
        return NS(frame_id='rgb',stamp=NS(sec=123,nanosec=n*1000000))
    rgb=NS(header=header(ms),width=160,height=120)
    values=np.full((120,160),z,dtype='<u2')
    depth=NS(header=header(ms+skew),width=160,height=120,encoding='16UC1',is_bigendian=False,
             step=320,data=values.tobytes())
    info=NS(header=header(ms),width=160,height=120,binning_x=0,binning_y=0,
            roi=NS(x_offset=0,y_offset=0,width=0,height=0),distortion_model='',d=[],
            k=[160.,0.,80.,0.,160.,60.,0.,0.,1.])
    return rgb,depth,info,info


def detection():
    box=dict(track_id=8,subject='DOLL',confidence=.85,bbox=[.25,.25,.5,.5],state='SUSPECTED_FALL',
             keypoints={'11':[.5,.5,.9],'12':[.51,.5,.9],'5':[.35,.5,.9]})
    person=dict(image_width=160,image_height=120,track_id=8,tracking_revision=REV,bbox=box['bbox'],
                keypoints=[dict(x=.5,y=.5),dict(x=.51,y=.5)],keypoint_roles=['hip','hip'])
    return dict(suspected_fall=True,detection_kind='FALL_TRANSITION',person=person,
                overlay=dict(tracking_revision=REV,width=160,height=120,detections=[box]))


def observer():
    ob=object.__new__(PatrolFallObserver)
    ob.config={'depth':CONFIG}
    ob.adapter=NS(cfg={'ros':{'base_frame':'base_footprint','map_frame':'map'}},
        worker={'navigation_session':{'session_id':S,'map_id':'demo','map_asset_hash':'verified'}},
        tf_buffer=NS(lookup_transform=lambda *args:NS(transform=TF)))
    ob.stationary_revision=ob.current_revision=lambda:(S,1)
    ob.camera_moving=lambda:False
    ob.be=NS(request=Mock(return_value=b'{}'))
    return ob


class DepthTests(TestCase):
    def test_first_transition_frame_with_one_matching_track_needs_no_second_exposure(self):
        result=detection()
        result['person']=None
        ob=observer()
        with patch.dict(sys.modules,MODULES):
            pos=ob.patient_location(exposure(),result,SIZE,'capture',(S,1))
            self.assertEqual(pos['rangeM'],.7)
            result['overlay']['detections'][0]['state']='PERSON'
            self.assertIsNone(ob.patient_location(exposure(),result,SIZE,'capture',(S,1)))

    def test_restricted_zone_rejects_projected_feet_behind_a_wall(self):
        from mediassist.restricted_monitor import SharedRestrictedMonitor
        ob=observer()
        ob.config['restricted_monitor']={'enabled':True}
        monitor=SharedRestrictedMonitor(ob)
        res=detection()
        res.update(ground_people_version=1,ground_people=[dict(res['person'],confidence=.95)])
        feet=({'xM':.65,'yM':.03},{'xM':.65,'yM':-.03})
        with patch.dict(sys.modules,MODULES),patch('mediassist.restricted_monitor.measure_person',return_value=True), \
                patch('mediassist.restricted_monitor.project_ground',return_value=feet), \
                patch('mediassist.restricted_monitor.clear_view',side_effect=[True,False]):
            people,complete,_=monitor.project(res,exposure(),SIZE,'capture',(S,1))
        self.assertEqual(people,[])
        self.assertFalse(complete)

    def test_overlap_recovered_with_same_side_hip_and_shoulder(self):
        result=detection()
        ob=observer()
        with patch.dict(sys.modules,MODULES):
            pos=ob.patient_location(exposure(),result,SIZE,'capture',(S,1))
        self.assertEqual(ob.location_diagnostics['primary_reason'],'DEPTH_ANCHORS_OVERLAP')
        self.assertEqual(ob.location_diagnostics['fallback_joints'],[11,5])
        self.assertEqual((pos['rangeM'],pos['xM'],pos['yM']),(.7,.7,0.))

    def test_missing_depth_first_hip_can_use_other_leg(self):
        result=detection()
        box=result['overlay']['detections'][0]
        box['keypoints'].update({'12':[.56,.5,.96],'14':[.69,.5,.97]})
        rgb,depth,a,b=exposure()
        values=np.frombuffer(depth.data,dtype='<u2').reshape(120,160).copy()
        values[58:63,78:83]=0
        depth.data=values.tobytes()
        ob=observer()
        with patch.dict(sys.modules,MODULES):
            pos=ob.patient_location((rgb,depth,a,b),result,SIZE,'capture',(S,1))
        self.assertEqual(pos['rangeM'],.7)
        self.assertEqual(ob.location_diagnostics['fallback_joints'],[12,14])

    def test_no_joint_reuse_across_tracks_or_people(self):
        for case in ('base','revision','overlap','wrong track','wrong box'):
            result=detection()
            boxes=result['overlay']['detections']
            if case=='base': boxes[0]['pose_source']='BASE'
            if case=='revision':result['overlay']['tracking_revision']=str(uuid4())
            if case=='overlap':boxes.append(dict(track_id=33,bbox=[.2,.3,.4,.5]))
            if case=='wrong track':boxes[0]['track_id']=15
            if case=='wrong box':result['person']['bbox']=[.1,.1,.2,.2]
            self.assertIsNone(alternative_anchors(result,result['person'],exposure(),CONFIG,{}),case)

    def test_depth_previews_and_skew(self):
        res=detection()
        box=res['overlay']['detections'][0]
        for mm in (350,700,1050):
            add_ranges(res,exposure(z=mm),SIZE,CONFIG)
            self.assertEqual((box['range_quality'],box['depth_m']),('MEASURED',mm/1000))
        box['keypoints']={}
        add_ranges(res,exposure(),SIZE,CONFIG)
        self.assertEqual(box['range_quality'],'ESTIMATED')
        self.assertEqual(box['map_quality'],'UNAVAILABLE')
        self.assertIsNone(alternative_anchors(res,res['person'],exposure(),CONFIG,{}))
        for pair in (None,exposure(skew=41),exposure(z=0)):
            add_ranges(res,pair,SIZE,CONFIG)
            self.assertEqual(box['range_quality'],'UNAVAILABLE')
            self.assertNotIn('depth_m',box)

    def test_small_leg_is_only_allowed_in_ken_mode(self):
        leg=([(0.,.025,.7),(.065,.025,.7)],0)
        kw=dict(end_on=True,limb_roles=['knee','ankle'])
        self.assertIsNone(project_person(leg,TF,0.,**kw))
        self.assertIsNotNone(project_person(leg,TF,0.,ken=True,**kw))
        self.assertIsNone(project_person(leg,TF,-.15,ken=True,**kw))

    def test_occlusion_does_not_create_target_through_wall(self):
        grid=dict(width=10,height=10,origin=[0,0,0],resolution=.1,data=[0]*100)
        self.assertFalse(ray_blocked(grid,(.15,.45),(.65,.45)))
        grid['data'][44]=100
        self.assertTrue(ray_blocked(grid,(.15,.45),(.65,.45)))
        self.assertTrue(ray_blocked(grid,(.15,.45),(-.15,.45)))
        ob=observer()
        ob.adapter.worker['navigation_runtime']={'map_yaml':'test.yaml'}
        with patch.dict(sys.modules,MODULES),patch('mediassist.patrol_fall.clear_view',return_value=False):
            self.assertIsNone(ob.patient_location(exposure(),detection(),SIZE,'capture',(S,1)))
            self.assertEqual(ob.location_reason,'DEPTH_MAP_VIEW_OBSTRUCTED')


class Updates(IsolatedAsyncioTestCase):
    async def test_422_needs_new_exposures_and_retry_is_bounded(self):
        from mediassist.contracts import StepError
        ob=observer()
        ob.be.request.side_effect=StepError('NAVIGATION_SESSION_HTTP_422')
        updates=PendingLocations()
        result=detection()
        key=('stream',REV,8)
        def stamp(seconds):
            return datetime.fromtimestamp(time.time()-seconds,timezone.utc).isoformat()
        event=dict(eventId=str(uuid4()),monitoringSessionId=S,trackId=8,trackingRevision=REV,detectedAt=stamp(2))
        updates.accepted(event,dict(detectionEventId=event['eventId'],incidentId=str(uuid4())),key,(S,1))
        with patch.dict(sys.modules,MODULES):
            for i in (0,1):
                for ms in (100,250):
                    updates.observe(ob,result,exposure(300*i+ms),SIZE,stamp(.1),'stream',(S,1),False)
                    if ms==100:self.assertEqual(ob.be.request.call_count,i)
                await updates.upload
                self.assertEqual(key in updates.entries,i==0)
        self.assertEqual(ob.be.request.call_count,2)
        await updates.close()

    async def test_be_can_request_remeasurement_when_first_position_was_rejected(self):
        event=dict(eventId=str(uuid4()),monitoringSessionId=S,trackId=8,trackingRevision=REV,
                   patientLocation={'xM':1.},detectedAt=datetime.now(timezone.utc).isoformat())
        receipt=dict(detectionEventId=event['eventId'],incidentId=str(uuid4()))
        key=('stream',REV,8)
        updates=PendingLocations()
        updates.accepted(event,dict(receipt,locationPending=False),key,(S,1))
        self.assertFalse(updates.entries)
        updates.accepted(event,dict(receipt,locationPending=True),key,(S,1))
        self.assertIn(key,updates.entries)

    async def test_same_incident_update_waits_for_two_exposures_and_correct_revision(self):
        ob=observer()
        result=detection()
        updates=PendingLocations()
        def stamp(seconds):
            return datetime.fromtimestamp(time.time()-seconds,timezone.utc).isoformat()
        event=dict(eventId=str(uuid4()),monitoringSessionId=S,trackId=8,trackingRevision=REV,detectedAt=stamp(2))
        receipt=dict(detectionEventId=event['eventId'],incidentId=str(uuid4()))
        key=('stream',REV,8)
        updates.accepted(event,json.dumps(receipt).encode(),key,(S,1))
        def measure(ms):
            updates.observe(ob,result,exposure(ms),SIZE,stamp(.1),'stream',(S,1),False)
        with patch.dict(sys.modules,MODULES):
            result['overlay']['tracking_revision']=str(uuid4())
            measure(10)
            result['overlay']['tracking_revision']=REV
            result['overlay']['detections'][0]['state']='PERSON'
            measure(15)
            self.assertIsNone(updates.entries[key]['previous'])
            result['overlay']['detections'][0]['state']='PERSON_ON_FLOOR'
            measure(20)
            measure(20)
            self.assertIsNone(updates.upload)
            measure(300)
            await updates.upload
            measure(600)
        ob.be.request.assert_called_once()
        path,body=ob.be.request.call_args.args
        self.assertEqual(path,'/api/v1/pi/fall-events/'+event['eventId']+'/location')
        self.assertEqual(body['trackId'],8)
        self.assertEqual(body['patientLocation']['rangeM'],.7)
        self.assertFalse(updates.entries)
        await updates.close()

    async def test_ignores_coalesced_closed_context_expired_or_already_located(self):
        ob=observer()
        updates=PendingLocations()
        key=('stream',REV,8)
        now=datetime.now(timezone.utc).isoformat()
        event=dict(eventId=str(uuid4()),trackId=8,trackingRevision=REV,detectedAt=now,monitoringSessionId=S)
        receipt=dict(detectionEventId=event['eventId'],incidentId=str(uuid4()))
        updates.accepted(event,dict(receipt,detectionEventId=str(uuid4())),key,(S,1))
        updates.accepted(dict(event,patientLocation={}),receipt,key,(S,1))
        self.assertFalse(updates.entries)
        updates.accepted(event,receipt,key,(S,1))
        updates.observe(ob,detection(),None,SIZE,now,'stream',(S,2),False)
        self.assertFalse(updates.entries)
        updates.accepted(dict(event,detectedAt='2020-01-01T00:00:00Z'),receipt,key,(S,1))
        updates.observe(ob,detection(),None,SIZE,now,'stream',(S,1),False)
        self.assertFalse(updates.entries)
        ob.be.request.assert_not_called()
