from dataclasses import replace
import unittest
import test_partial_position as fixtures
from pp_tracking.uncertainty_contract import geometry_sha


class EvidenceTest(unittest.TestCase):
    def setUp(self):
        fixture=fixtures.PartialTest();fixture.setUp()
        self.core,self.fixture=fixture.core,fixture.fixture
        self.step,self.mixed=fixture.step,fixture.mixed
    def test_contract_must_match_both_anchor_and_current_geometry(self):
        inputs=self.fixture.inputs(1,far=False)
        changed=replace(inputs['camera'],fx=500.)
        self.core.bounds_contract=dict(geometry_sha256=geometry_sha(changed,inputs['lidar_to_base'],
            inputs['base_to_optical'],inputs['ground'].data),contract_sha256='f'*64,
            max_position_error_m=.75,max_object_speed_mps=5.)
        self.step(1);self.step(2)
        self.step(3,bad=True,camera=changed)
        anchor=self.core.partial_info['object_evidence_v1']['uncertain_objects'][0]['anchor']
        self.assertIsNotNone(anchor);self.assertFalse(anchor['metric_bound_verified'])
    def test_matching_reviewed_contract_is_explicit_not_inferred_from_gates(self):
        inputs=self.fixture.inputs(1,far=False)
        self.core.bounds_contract=dict(geometry_sha256=geometry_sha(inputs['camera'],inputs['lidar_to_base'],
            inputs['base_to_optical'],inputs['ground'].data),contract_sha256='f'*64,
            max_position_error_m=.75,max_object_speed_mps=5.)
        self.step(1);self.step(2);self.step(3,bad=True)
        anchor=self.core.partial_info['object_evidence_v1']['uncertain_objects'][0]['anchor']
        self.assertTrue(anchor['metric_bound_verified']);self.assertEqual(anchor['bound_contract_sha256'],'f'*64)
    def test_other_good_measurement_is_available_on_withheld_frame(self):
        for tick in (1,2):self.core.update(**self.mixed(tick,'DEPTH_SPREAD_TOO_LARGE'))
        data=self.core.partial_info['object_evidence_v1']
        self.assertEqual(len(data['known_objects']),1)
        self.assertTrue(data['known_objects'][0]['reliable'])
        self.assertIsNone(data['uncertain_objects'][0]['anchor'])
        self.assertFalse(self.core.output_ready)
    def test_depth_mixture_never_creates_a_certified_anchor(self):
        self.step(1);self.step(2);args=self.fixture.inputs(3,far=False)
        args['points']=replace(args['points'],data=[(x,0.,1.) for x in (9.9,10.2,10.6)])
        self.core.update(**args);data=self.core.partial_info['object_evidence_v1']
        self.assertIsNone(data['uncertain_objects'][0]['anchor'])
        self.assertEqual(data['uncertain_objects'][0]['reason'],'DEPTH_SPREAD_TOO_LARGE')
    def test_uncertain_observation_never_refreshes_anchor_stamp(self):
        self.step(1);self.step(2);stamp=self.core.anchors[1]['position_stamp_ns']
        for tick in (3,4,5):
            self.step(tick,bad=True);data=self.core.partial_info['object_evidence_v1']
            anchor=data['uncertain_objects'][0]['anchor']
            if anchor:self.assertEqual(anchor['stamp_ns'],stamp)
            self.assertFalse(data['measurement_times_refreshed_by_uncertainty'])
    def test_clipped_box_does_not_supply_a_new_foot_position(self):
        self.step(1);self.step(2);args=self.fixture.inputs(3,far=False)
        box=args['detections'].data[0]
        args['detections']=replace(args['detections'],data=[replace(box,xmin=0.)])
        self.core.update(**args);data=self.core.partial_info['object_evidence_v1']
        self.assertFalse(data['known_objects'])
        anchor=data['uncertain_objects'][0]['anchor']
        self.assertIsNotNone(anchor);self.assertEqual(anchor['tick'],2)
        self.assertEqual(anchor['position'],list(self.core.anchors[1]['track'].position))
    def test_current_support_is_required_even_with_old_anchor(self):
        self.step(1);self.step(2);args=self.fixture.inputs(3,far=False)
        args['points']=replace(args['points'],data=[]);self.core.update(**args)
        self.assertIsNone(self.core.partial_info['object_evidence_v1']['uncertain_objects'][0]['anchor'])


if __name__=='__main__':unittest.main()
