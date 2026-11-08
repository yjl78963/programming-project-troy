from dataclasses import replace
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from pp_tracking.presentation_range import RangeLimitedFusion
from pp_tracking.fusion_tracking_core import Frame,FootEvidence,PositionPolicy
from pp_tracking.fusion_distance_core import Camera,Detection,Plane,Transform,Policy
from pp_tracking.tracking_core import Policy as TrackingPolicy


class RangeTests(unittest.TestCase):
    identity=((1.,0.,0.),(0.,1.,0.),(0.,0.,1.))
    camera=Camera(1280,720,1000.,1000.,640.,360.,(0.,)*5)
    lidar=Transform('lidar_top','base_link',identity,(0.,0.,0.))
    optical=Transform('base_link','camera_front_optical',((0.,-1.,0.),(0.,0.,-1.),(1.,0.,0.)),(0.,1.5,0.))
    map_tf=Transform('base_link','map',identity,(100.,20.,0.))

    def setUp(self):
        self.core=RangeLimitedFusion(Policy(.5,50.,.2,3.,3,.75,.5,.05),PositionPolicy(.5,50.,.01),
                                     TrackingPolicy(.25,5.,.01,.25,2,.5,.5,3,64))

    def inputs(self,tick=1,far=True):
        stamp=100_000_000_000+tick*100_000_000
        frame=lambda name,data:Frame(tick,stamp,name,data)
        boxes=[Detection('person',.9,625.,370.,655.,510.)]
        points=[(9.9,0.,1.),(10.,0.,1.),(10.1,0.,1.)]
        if far:
            boxes.append(Detection('person',.9,665.,365.,695.,360.+1500./50.2))
            points.extend((x,-2.,1.) for x in (49.7,49.8,49.9))
        return dict(ego=frame('map',self.map_tf),detections=frame('camera_front_optical',boxes),
            points=frame('lidar_top',points),ground=frame('base_link',Plane((0.,0.,1.),0.)),
            feet=frame('camera_front_optical',[FootEvidence(True,True)]*len(boxes)),
            camera=self.camera,lidar_to_base=self.lidar,base_to_optical=self.optical)

    def test_outside_range_does_not_hide_supported_child(self):
        for tick in (1,2):
            result=self.core.update(**self.inputs(tick))
            self.assertTrue(result.valid)
            self.assertEqual(len(result.observations),1)
            self.assertEqual(self.core.range_excluded[0][0],1)
            self.assertGreater(self.core.range_excluded[0][1],50.)
        self.assertIsNotNone(result.tracking.tracks[0].velocity)

    def test_ordinary_frame_matches_legacy_without_exclusions(self):
        from pp_tracking.fusion_tracking_core import FusionTracking
        legacy=FusionTracking(self.core.distance_policy,self.core.position_policy,self.core.tracker.policy)
        inputs=self.inputs(far=False)
        self.assertEqual(self.core.update(**inputs),legacy.update(**inputs))
        self.assertEqual(self.core.range_excluded,())

    def test_depth_disagreement_is_not_dropped(self):
        inputs=self.inputs();boxes=list(inputs['detections'].data)
        boxes[1]=replace(boxes[1],ymax=360.+1500./51.)
        inputs['detections']=replace(inputs['detections'],data=boxes)
        result=self.core.update(**inputs)
        self.assertFalse(result.valid);self.assertEqual(self.core.range_excluded,())
        self.assertIn('LIDAR_DEPTH_DISAGREEMENT',str(result.issues))

    def test_unconfirmed_foot_is_not_dropped(self):
        inputs=self.inputs();inputs['feet']=replace(inputs['feet'],data=[FootEvidence(True,True),FootEvidence(None,True)])
        result=self.core.update(**inputs)
        self.assertFalse(result.valid);self.assertEqual(self.core.range_excluded,())

    def test_unsupported_box_is_not_dropped(self):
        inputs=self.inputs();inputs['points']=replace(inputs['points'],data=inputs['points'].data[:3])
        result=self.core.update(**inputs)
        self.assertFalse(result.valid);self.assertEqual(self.core.range_excluded,())

    def test_empty_frame_remains_empty(self):
        inputs=self.inputs(far=False);inputs['detections']=replace(inputs['detections'],data=[]);inputs['feet']=replace(inputs['feet'],data=[])
        result=self.core.update(**inputs)
        self.assertTrue(result.valid);self.assertEqual(result.observations,());self.assertEqual(self.core.range_excluded,())

    def test_other_invalid_object_still_rejects_frame(self):
        inputs=self.inputs();boxes=list(inputs['detections'].data)
        boxes[0]=replace(boxes[0],ymax=720.)
        inputs['detections']=replace(inputs['detections'],data=boxes)
        result=self.core.update(**inputs)
        self.assertFalse(result.valid);self.assertIn('TRUNCATED_BOX',str(result.issues))

    def test_remaining_error_keeps_original_detection_index(self):
        inputs=self.inputs();near,far=inputs['detections'].data
        inputs['detections']=replace(inputs['detections'],data=[far,replace(near,ymax=720.)])
        result=self.core.update(**inputs)
        self.assertEqual(result.issues,((1,'TRUNCATED_BOX'),))


if __name__=='__main__':unittest.main()
