"""Offline RGB-D fixtures for Ken-only SOS estimates. No ROS or motors."""
from types import SimpleNamespace as NS
from unittest import TestCase
from unittest.mock import patch

import numpy as np

from mediassist.ken_estimate import estimate_sample


def scene(mm=700, joint=True):
    """Optical axis along map +x. Camera 15 cm above a planar floor."""
    distance = mm / 1000
    width,height = 160,120
    def header():
        return NS(frame_id='rgb',stamp=NS(sec=123,nanosec=0))
    rgb = NS(header=header(),width=width,height=height)
    pixels = np.full((height,width),2000,dtype='<u2')
    for row in range(61,height):
        pixels[row,:] = min(2000,round(150*160/(row-60)))
    half_width = round(.12*160/distance)
    top = round(60+.095*160/distance)
    bottom = min(height,round(60+.142*160/distance))
    pixels[top:bottom,80-half_width:80+half_width] = mm
    depth = NS(header=header(),width=width,height=height,encoding='16UC1',is_bigendian=False,
               step=2*width,data=pixels.tobytes())
    info = NS(header=header(),width=width,height=height,binning_x=0,binning_y=0,
              roi=NS(x_offset=0,y_offset=0,width=0,height=0),distortion_model='',d=[],
              k=[160.,0.,80.,0.,160.,60.,0.,0.,1.])
    x = (80-half_width-3)/width
    y = (top-2)/height
    bounds = [x,y,1-2*x,min(height,bottom+2)/height-y]
    kp = {'13':[.5,(top+bottom)/2/height,.88]} if joint else {}
    box = dict(track_id=8,subject='DOLL',pose_source='KEN',confidence=.9,bbox=bounds,
               keypoints=kp,state='SUSPECTED_FALL')
    result = dict(algorithm='yolov8n-pose-ken-fall-v2-base-fallback',suspected_fall=True,
                  detection_kind='FALL_TRANSITION',
                  overlay=dict(width=width,height=height,detections=[box],
                               tracking_revision='00000000-0000-4000-8000-000000000001'))
    config = dict(enabled=True,registered_depth_verified=True,rgb_rectified=False,floor_z_m=0.)
    tf = NS(translation=NS(x=0.,y=0.,z=.15),rotation=NS(x=-.5,y=.5,z=-.5,w=.5))
    worker = dict(navigation_runtime=dict(map_yaml='demo.yaml'),
                  navigation_session=dict(session_id='demo-session',map_id='demo',map_asset_hash='test'))
    grid = dict(width=100,height=100,resolution=.025,origin=[-.5,-1.,0.],data=[0]*10000)
    return result, box, (rgb,depth,info,info), config, tf, worker, grid


def measure(data):
    with patch('mediassist.ken_estimate._session_grid',return_value=data[-1]):
        return estimate_sample(*data[:-1])


class KenEstimateTests(TestCase):
    def test_one_or_zero_valid_joints_at_three_ranges(self):
        for mm in (350,700,1050):
            for joint in (False,True):
                with self.subTest(mm=mm, joint=joint):
                    data = scene(mm,joint)
                    value = measure(data)
                    self.assertIsNotNone(value)
                    self.assertEqual(value['rangeM'],mm/1000)
                    self.assertAlmostEqual(value['xM'],mm/1000,places=3)
                    self.assertLess(abs(value['yM']),.02)
                    self.assertTrue(.008 <= value['floorHeightM'] <= .055)
                    self.assertEqual(value['estimateMethod'],'KEN_JOINT_CLUSTER' if joint else 'KEN_BOX_CLUSTER')
                    self.assertNotIn('patientLocation',value)
                    self.assertNotIn('map_quality',data[1])

    def test_unreliable_joint_downgrades_to_box_only(self):
        for point in ([.5,.73,.22],[.01,.01,.91],[.5,float('nan'),.91]):
            data = scene()
            data[1]['keypoints']['13'] = point
            self.assertEqual(measure(data)['estimateMethod'],'KEN_BOX_CLUSTER')

    def test_requires_registered_current_input(self):
        for case in ('disabled','skew','calibration','size','frame','stale_info','no_tf','no_map'):
            with self.subTest(case=case):
                data = scene()
                _,_,(_,depth,info,_),config,tf,worker,_ = data
                if case=='disabled':config['registered_depth_verified']=False
                if case=='skew':depth.header.stamp.nanosec=41_000_000
                if case=='calibration':info.k[0]=0.
                if case=='size':depth.width=320
                if case=='frame':depth.header.frame_id='other'
                if case=='stale_info':info.header.stamp.sec=120
                if case=='no_tf':tf.rotation.w=float('nan')
                if case=='no_map':worker.pop('navigation_runtime')
                self.assertIsNone(measure(data))

    def test_rejects_floor_only_wall_only_missing_and_two_surfaces(self):
        for case in ('wall','floor','missing','two','sparse'):
            with self.subTest(case=case):
                data = scene()
                depth = data[2][1]
                z = np.frombuffer(depth.data,dtype='<u2').reshape((120,160)).copy()
                if case=='wall':z[:]=700
                elif case=='floor':
                    for row in range(61,120):
                        z[row,:] = min(2000,round(150*160/(row-60)))
                elif case=='missing':z[:]=0
                elif case=='two':z[82:92,80:107]=430
                elif case=='sparse':
                    z[:]=0
                    z[84:89,78:83]=700
                depth.data=z.tobytes()
                self.assertIsNone(measure(data))

    def test_rejects_wrong_subject_and_ambiguous_track(self):
        for case in ('base','low_score','overlap','track','bad_box','wrong_overlay'):
            with self.subTest(case=case):
                data = scene()
                box,overlay = data[1],data[0]['overlay']
                if case=='base':box['pose_source']='BASE'
                if case=='low_score':box['confidence']=.3
                if case=='overlap':overlay['detections'].append(dict(box,track_id=9))
                if case=='track':overlay['detections'].append(dict(box,bbox=[0.,0.,.1,.1]))
                if case=='bad_box':box['bbox'][3]=2.
                if case=='wrong_overlay':overlay['width']=320
                self.assertIsNone(measure(data))

    def test_rejects_obstacle_unknown_cell_and_out_of_map(self):
        for case in ('wall','unknown','occupied','outside'):
            with self.subTest(case=case):
                data = scene()
                grid = data[-1]
                if case=='outside':
                    grid['origin'][0]=-2.
                else:
                    index = 30 if case=='wall' else 48
                    for row in range(100):
                        for dx in (-1,0,1):grid['data'][row*100+index+dx]=-1 if case=='unknown' else 100
                self.assertIsNone(measure(data))
