from dataclasses import replace
from copy import deepcopy
import unittest
import test_presentation_range as fixtures
from pp_tracking.partial_position_core import PartialPositionFusion
from pp_tracking.fusion_tracking_core import FootEvidence


class PartialTest(unittest.TestCase):
    def setUp(self):
        self.fixture=fixtures.RangeTests();self.fixture.setUp();c=self.fixture.core
        self.core=PartialPositionFusion(c.distance_policy,c.position_policy,c.tracker.policy)
    def step(self,tick=1,bad=False,**kwargs):
        args=self.fixture.inputs(tick,far=False)
        if bad:args['feet']=replace(args['feet'],data=[FootEvidence(None,True)])
        args.update(kwargs);return self.core.update(**args)
    def test_first_position_published_with_velocity_unknown(self):
        self.assertTrue(self.step().valid);self.assertEqual(len(self.core.output_tracks),1)
        self.assertEqual(len(self.core.partial_info['velocity_unconfirmed_ids']),1)
    def test_bad_new_box_withholds_frame_without_discarding_valid_measurement(self):
        args=self.fixture.inputs(far=True);args['feet']=replace(args['feet'],data=[FootEvidence(True,True),FootEvidence(None,True)])
        self.assertFalse(self.core.update(**args).valid);self.assertEqual(len(self.core.output_tracks),1)
        self.assertFalse(self.core.output_ready);self.assertTrue(self.core.anchors)
        self.assertEqual(self.core.partial_info['excluded_unlocalized_boxes'],[1])
    def test_held_position_zero_velocity_and_explicit_low_quality(self):
        self.step(1);self.step(2);old=self.core.output_tracks[0]
        self.assertTrue(self.step(3,bad=True).valid);held=self.core.output_tracks[0]
        self.assertEqual(held.track_id,old.track_id);self.assertEqual(held.position,old.position)
        self.assertEqual(held.velocity,(0.,0.,0.));self.assertFalse(held.observed)
        self.assertEqual(held.confidence,0.);self.assertEqual(held.num_points,0)
        self.assertEqual(self.core.partial_info['position_unconfirmed_ids'],[old.track_id])
    def test_repeated_hold_does_not_refresh_measurement_time_or_hits(self):
        self.step(1);self.step(2);stamp=self.core.anchors[1]['position_stamp_ns'];hits=self.core.anchors[1]['track'].consecutive_hits
        for tick in range(3,15):self.step(tick,bad=True)
        self.assertEqual(self.core.anchors[1]['position_stamp_ns'],stamp)
        self.assertEqual(self.core.anchors[1]['track'].consecutive_hits,hits)
        self.assertEqual(self.core.output_tracks[0].missed_ticks,12)
        self.assertEqual(self.core.output_tracks[0].age,14)
    def test_unlocalized_new_box_excluded_but_not_confirmed_empty(self):
        self.assertFalse(self.step(bad=True).valid);self.assertFalse(self.core.output_tracks)
        self.assertFalse(self.core.output_ready)
        self.assertFalse(self.core.partial_info['empty_detection_frame'])
    def test_real_empty_frame_is_marked_confirmed_empty(self):
        args=self.fixture.inputs(far=False);args['detections']=replace(args['detections'],data=[]);args['feet']=replace(args['feet'],data=[])
        self.assertTrue(self.core.update(**args).valid);self.assertTrue(self.core.partial_info['empty_detection_frame'])
    def test_short_empty_after_unlocalized_box_is_withheld_with_bounded_budget(self):
        self.assertFalse(self.step(1,bad=True).valid)
        for tick in (2,3,4):
            args=self.fixture.inputs(tick,far=False)
            args['detections']=replace(args['detections'],data=[]);args['feet']=replace(args['feet'],data=[])
            result=self.core.update(**args)
            if tick<=3:
                self.assertFalse(result.valid);self.assertFalse(self.core.output_ready)
                self.assertEqual(result.reason,'UNLOCALIZED_DETECTION_GAP_WITHHELD')
            else:self.assertTrue(result.valid);self.assertTrue(self.core.output_ready)
    def test_rewind_clears_pending_unlocalized_gap(self):
        self.step(10,bad=True);self.core.tracker.reset()
        args=self.fixture.inputs(1,far=False)
        args['detections']=replace(args['detections'],data=[]);args['feet']=replace(args['feet'],data=[])
        self.assertTrue(self.core.update(**args).valid);self.assertTrue(self.core.output_ready)
    def test_empty_detection_keeps_recent_object_only_within_existing_gap_budget(self):
        self.step(1);self.step(2);stamp=self.core.anchors[1]['position_stamp_ns']
        for tick in (3,4,5):
            args=self.fixture.inputs(tick,far=False);args['detections']=replace(args['detections'],data=[])
            args['feet']=replace(args['feet'],data=[]);self.assertTrue(self.core.update(**args).valid)
            if tick<=4:
                self.assertEqual(self.core.partial_info['detection_gap_held_ids'],[1])
                self.assertEqual(self.core.anchors[1]['position_stamp_ns'],stamp)
            else:self.assertFalse(self.core.output_tracks)
    def test_bad_frame_header_still_rejects(self):
        args=self.fixture.inputs(far=False);args['points']=replace(args['points'],stamp_ns=1)
        self.assertFalse(self.core.update(**args).valid);self.assertFalse(self.core.output_ready)
    def test_truncated_box_is_not_a_recoverable_quality_error(self):
        args=self.fixture.inputs(far=False);args['detections']=replace(args['detections'],data=[replace(args['detections'].data[0],ymax=720.)])
        self.assertFalse(self.core.update(**args).valid)
    def mixed(self,tick,reason):
        args=self.fixture.inputs(tick,far=False)
        box=replace(args['detections'].data[0],xmin=200.,xmax=260.)
        points=[(10.,4.1,1.),(10.2,4.1,1.),(10.6,4.1,1.)]
        if reason=='TRUNCATED_BOX':
            box=replace(box,xmin=0.)
            points=[(x,4.1,1.) for x in (9.9,10.,10.1)]
        args['detections']=replace(args['detections'],data=[args['detections'].data[0],box])
        args['feet']=replace(args['feet'],data=[FootEvidence(True,True)]*2)
        args['points']=replace(args['points'],data=list(args['points'].data)+points)
        return args

    def test_mixed_depth_spread_or_truncation_keeps_good_measurement_but_withholds(self):
        for reason in ('DEPTH_SPREAD_TOO_LARGE','TRUNCATED_BOX'):
            self.setUp()
            for tick in range(1,6):
                result=self.core.update(**self.mixed(tick,reason))
                self.assertFalse(result.valid)
                self.assertEqual(result.reason,'UNLOCALIZED_DETECTIONS_WITHHELD')
                self.assertIn((1,reason),result.issues)
                self.assertFalse(self.core.output_ready)
                self.assertEqual(len(self.core.output_tracks),1)
                self.assertEqual(self.core.anchors[1]['position_tick'],tick)
                self.assertEqual(self.core.partial_info['withheld_only_box_indices'],[1])
            self.assertIsNotNone(self.core.output_tracks[0].velocity)

    def test_failed_box_cannot_use_even_a_matching_existing_anchor(self):
        for reason in ('DEPTH_SPREAD_TOO_LARGE','TRUNCATED_BOX'):
            self.setUp();self.step(1);self.step(2)
            args=self.fixture.inputs(3,far=False)
            if reason=='TRUNCATED_BOX':
                args['detections']=replace(args['detections'],data=[replace(args['detections'].data[0],xmin=0.)])
            else:
                args['points']=replace(args['points'],data=[(x,0.,1.) for x in (9.9,10.2,10.6)])
            result=self.core.update(**args)
            self.assertFalse(result.valid);self.assertFalse(self.core.output_ready)
            self.assertEqual(self.core.anchors[1]['position_tick'],2)
            self.assertEqual(self.core.partial_info['position_unconfirmed_ids'],[])
            self.assertEqual(self.core.partial_info['withheld_only_box_indices'],[0])
            for tick in (4,5):
                empty=self.fixture.inputs(tick,far=False)
                for name in ('detections','feet'):empty[name]=replace(empty[name],data=[])
                self.assertEqual(self.core.update(**empty).reason,'UNLOCALIZED_DETECTION_GAP_WITHHELD')
                self.assertFalse(self.core.output_ready)

    def test_overlapping_duplicate_boxes_still_reject_at_input_validation(self):
        self.step(1);self.step(2);args=self.fixture.inputs(3,far=False);box=args['detections'].data[0]
        args['detections']=replace(args['detections'],data=[box,replace(box,xmin=box.xmin+1)])
        args['feet']=replace(args['feet'],data=[FootEvidence(None,True)]*2)
        self.assertFalse(self.core.update(**args).valid);self.assertFalse(self.core.output_ready)
    def test_ambiguous_projected_anchors_are_not_assigned_to_one_bad_box(self):
        self.step(1);self.step(2);other=deepcopy(self.core.anchors[1]);track=other['track']
        other['track']=replace(track,track_id=2,position=(track.position[0],track.position[1]+.2,track.position[2]))
        self.core.anchors[2]=other
        self.assertFalse(self.step(3,bad=True).valid);self.assertFalse(self.core.output_tracks)
        self.assertEqual(self.core.partial_info['excluded_unlocalized_boxes'],[0])
    def test_rewind_does_not_reuse_old_anchor(self):
        self.step(1);self.step(2);self.core.tracker.reset();self.step(1,bad=True)
        self.assertFalse(self.core.anchors);self.assertFalse(self.core.output_tracks)
    def test_reused_tick_with_changed_stamp_does_not_reuse_old_anchor(self):
        self.step(1);self.step(2);self.core.tracker.reset();args=self.fixture.inputs(2,far=False)
        for key in ('ego','detections','points','ground','feet'):args[key]=replace(args[key],stamp_ns=args[key].stamp_ns+1)
        args['feet']=replace(args['feet'],data=[FootEvidence(None,True)])
        self.assertFalse(self.core.update(**args).valid);self.assertFalse(self.core.anchors)
    def test_reobservation_uses_measured_position_without_duplicate_held_object(self):
        self.step(1);self.step(2);self.step(3,bad=True);self.step(4)
        self.assertEqual(len(self.core.output_tracks),1);self.assertFalse(self.core.partial_info['position_unconfirmed_ids'])


if __name__=='__main__':unittest.main()
