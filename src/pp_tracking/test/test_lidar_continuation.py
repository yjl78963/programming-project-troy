from copy import deepcopy
from dataclasses import replace
import unittest
import test_fusion_tracking_core as fixtures
from pp_tracking.partial_position_core import PartialPositionFusion
from pp_tracking.lidar_continuation import Policy


class ContinuationTest(unittest.TestCase):
    def setUp(self):
        self.f=fixtures.FusionTrackingTest();self.f.setUp()
        self.core=PartialPositionFusion(self.f.distance_policy,self.f.position_policy,
            self.f.tracking_policy,continuation_policy=Policy(enabled=True))

    def inputs(self,tick,clipped=False,ground=True):
        a=self.f.inputs(tick)
        if clipped:a['detections']=replace(a['detections'],data=[replace(a['detections'].data[0],ymax=480.)])
        cloud=[(x,y,z) for x in (9.9,10.,10.1) for y in (-.1,0.,.1) for z in (.4,.8,1.2)]
        if ground:cloud += [(9.5+i*.1,-.5+j*.1,0.) for i in range(11) for j in range(11)]
        a['points']=replace(a['points'],data=cloud)
        return a

    def seed(self):
        self.core.update(**self.inputs(1));self.core.update(**self.inputs(2))
        self.assertIn(1,self.core.continuation.states)

    def test_current_support_continues_id_without_using_clipped_foot(self):
        self.seed();stamp=self.core.continuation.states[1]['foot_stamp_ns']
        for tick in range(3,20):
            result=self.core.update(**self.inputs(tick,True))
            self.assertTrue(result.valid);self.assertTrue(self.core.output_ready)
            self.assertEqual(self.core.output_tracks[0].track_id,1)
            self.assertTrue(self.core.output_tracks[0].reliable)
            self.assertEqual(self.core.output_tracks[0].position,(110.,20.,0.))
            self.assertEqual(self.core.continuation.states[1]['foot_stamp_ns'],stamp)
            self.assertEqual(self.core.partial_info['lidar_continuation']['tracks'][0]['support_stamp_ns'],100_000_000_000+tick*100_000_000)

    def test_cannot_create_identity_from_a_clipped_first_frame(self):
        self.assertFalse(self.core.update(**self.inputs(1,True)).valid)
        self.assertFalse(self.core.continuation.used)

    def test_no_ground_returns_are_not_free_space(self):
        self.seed();self.assertFalse(self.core.update(**self.inputs(3,True,False)).valid)
        self.assertFalse(self.core.continuation.used)

    def test_ground_model_disagreement_withholds(self):
        self.seed();a=self.inputs(3,True)
        a['ground']=replace(a['ground'],data=replace(a['ground'].data,offset=.1))
        self.assertFalse(self.core.update(**a).valid)

    def test_no_support_or_depth_mixture_cannot_continue(self):
        for cloud in ([],[(x,0.,.8) for x in (9.8,10.1,10.5)]):
            self.setUp();self.seed();a=self.inputs(3,True);a['points']=replace(a['points'],data=cloud)
            self.core.update(**a);self.assertFalse(self.core.continuation.used)

    def test_gap_and_stale_anchor_do_not_continue(self):
        self.seed();self.assertFalse(self.core.update(**self.inputs(4,True)).valid)
        self.assertFalse(self.core.continuation.used)

    def test_two_matching_identities_are_not_collapsed(self):
        self.seed();self.core.continuation.states[2]=deepcopy(self.core.continuation.states[1])
        self.assertFalse(self.core.update(**self.inputs(3,True)).valid)

    def test_support_jump_cannot_reidentify(self):
        self.seed();a=self.inputs(3,True);a['points']=replace(a['points'],data=[(x+4.,y,z) for x,y,z in a['points'].data])
        self.assertFalse(self.core.update(**a).valid)

    def test_bad_frame_still_rejects(self):
        self.seed();a=self.inputs(3,True);a['points']=replace(a['points'],stamp_ns=1)
        self.assertFalse(self.core.update(**a).valid)

    def test_reentry_uses_new_measurement_not_a_stale_clear_position(self):
        self.seed();a=self.inputs(3,True)
        a['points']=replace(a['points'],data=[(x,y+.2,z) for x,y,z in a['points'].data])
        self.core.update(**a)
        self.assertGreater(self.core.output_tracks[0].position[1],20.)


if __name__=='__main__':unittest.main()
