"""Synthetic bounded-object policy and Risk composition; no sensor replay or ROS claim."""
from copy import deepcopy
from dataclasses import asdict, replace
import json
import unittest

from pp_planning.uncertain_object_core import Policy, UncertaintyMemory, decode, assess
from pp_planning.risk_integration import Frame, ObservationHold, RiskCoordinator, ZoneData
from pp_planning.risk_core import RiskPolicy
from pp_planning.pedestrian_core import Pedestrian, PedestrianPolicy
from pp_planning.occlusion_core import Candidate

BRAKING = RiskPolicy(4.,1.,2.,2.,2.,2.,1.)
PEDESTRIAN = PedestrianPolicy(BRAKING,1.,.3,.2,3.,50.,.5,.1,2,1.5,.3)
ROUTE = [(0.,0.,1.,0.,500.,0.)]


def packet(position=(5.,15.,0.), *, tick=3, stamp=10_100_000_000):
    return dict(schema='troy.object-evidence.v1',stream_id='e'*32,tick=tick,stamp_ns=stamp,
        known_objects=[], detection_gap=False, measurement_times_refreshed_by_uncertainty=False,
        uncertain_objects=[dict(detection_index=0,reason='TRUNCATED_BOX',
            box=dict(class_name='person',score=.9,xmin=0.,xmax=30.,ymin=100.,ymax=500.),
            anchor=dict(track_id=7,position=list(position),velocity=[0.,0.,0.],tick=tick-1,
                stamp_ns=10_000_000_000,position_error=.75,speed_bound=5.,
                support_stamp_ns=stamp,support_points=5,support_span=.1,support_map=list(position),
                metric_bound_verified=True,bound_contract_sha256='f'*64,
                basis='RECENT_RELIABLE_TRACK_AND_UNIQUE_CURRENT_EXCLUSIVE_DEPTH'))])


def relation(data, *, speed=0., route=ROUTE, ego_s=0.):
    parsed=decode(json.dumps(data),data['tick'],data['stamp_ns'])
    return assess(parsed,route,ego_s,speed,BRAKING,PEDESTRIAN,Policy(contract_sha256='f'*64))


class BoundsTest(unittest.TestCase):
    def test_unvalidated_metric_gate_is_not_a_position_error_certificate(self):
        data=packet()
        self.assertEqual(assess(data,ROUTE,0.,0.,BRAKING,PEDESTRIAN).relations[0].state,'C')
        data['uncertain_objects'][0]['anchor']['metric_bound_verified']=False
        self.assertEqual(relation(data).relations[0].state,'C')
    def test_C_identity_is_not_deleted_by_empty_frames_time_or_new_B(self):
        memory=UncertaintyMemory();data=packet();data['uncertain_objects'][0]['anchor']=None
        self.assertEqual(memory.observe(data,relation(data)).speed_cap,0.)
        for tick in range(4,1004):self.assertIsNotNone(memory.reobserve(tick,()))
        later=packet(tick=1004)
        self.assertEqual(memory.observe(later,relation(later)).speed_cap,0.)
    def test_bound_track_requires_current_evidence_or_same_ID_reobservation(self):
        memory=UncertaintyMemory();data=packet()
        self.assertEqual(memory.observe(data,relation(data)).speed_cap,1.)
        self.assertIsNotNone(memory.reobserve(4,()))
        other=Pedestrian(8,10.,20.,0.,0.,True,2.,0.)
        self.assertIsNotNone(memory.reobserve(5,(other,),'e'*32))
        self.assertIsNone(memory.reobserve(6,(replace(other,track_id=7),),'e'*32))
    def test_fusion_restart_and_reused_ID_cannot_erase_pending_object(self):
        memory=UncertaintyMemory();data=packet();memory.observe(data,relation(data))
        person=Pedestrian(7,10.,20.,0.,0.,True,2.,0.)
        self.assertIsNotNone(memory.reobserve(4,(person,),'a'*32))
        self.assertTrue(memory.unresolved_identity)
    def test_plain_object_ID_without_current_Fusion_stream_cannot_clear(self):
        memory=UncertaintyMemory();data=packet();memory.observe(data,relation(data))
        self.assertIsNotNone(memory.reobserve(4,(Pedestrian(7,10.,20.,0.,0.,True,2.,0.),)))
    def test_corroborated_off_path_anchor_has_bounded_crawl(self):
        result=relation(packet());self.assertTrue(result.all_outside)
        self.assertEqual(result.speed_cap,1.);self.assertEqual(result.relations[0].state,'B')
        self.assertAlmostEqual(result.relations[0].radius,7.5)
    def test_near_path_and_reentry_are_A(self):
        for point in ((5.,0.,0.),(5.,3.,0.),(5.,8.,0.)):
            result=relation(packet(point));self.assertEqual(result.speed_cap,0.)
            self.assertEqual(result.relations[0].state,'A')
    def test_moving_ego_uses_actual_speed_not_crawl_speed(self):
        self.assertTrue(relation(packet()).all_outside)
        self.assertFalse(relation(packet(),speed=8.).all_outside)
    def test_whole_bent_route_in_stopping_envelope(self):
        route=[(0.,0.,1.,0.,10.,0.),(10.,0.,0.,1.,100.,10.)]
        result=relation(packet((10.,5.,0.)),route=route,ego_s=8.)
        self.assertEqual(result.relations[0].state,'A')
    def test_single_bearing_without_anchor_is_C(self):
        data=packet();data['uncertain_objects'][0]['anchor']=None
        self.assertEqual(relation(data).relations[0].state,'C')
        self.assertEqual(relation(data).speed_cap,0.)
    def test_insufficient_points_and_depth_mixture_cannot_be_proof(self):
        for key,value in [('support_points',2),('support_span',.6),('support_stamp_ns',1)]:
            data=packet();data['uncertain_objects'][0]['anchor'][key]=value
            with self.assertRaises(ValueError):relation(data)
    def test_anchor_age_only_expands_or_stops_never_releases(self):
        radii=[]
        for dt in (.1,.2,.3,.4,.5,.6,10.):
            data=packet(stamp=10_000_000_000+round(dt*1e9));result=relation(data)
            if dt<=.5:radii.append(result.relations[0].radius)
            else:self.assertEqual((result.relations[0].state,result.speed_cap),('C',0.))
        self.assertEqual(radii,sorted(radii))
    def test_detector_gap_cannot_keep_B(self):
        data=packet();data.update(detection_gap=True,uncertain_objects=[])
        self.assertEqual((relation(data).relations[0].state,relation(data).speed_cap),('C',0.))
    def test_no_current_support_or_false_identity_remains_C(self):
        data=packet();data['uncertain_objects'][0]['anchor']['support_map']=[20.,15.,0.]
        self.assertEqual(relation(data).relations[0].state,'C')
    def test_multibox_one_C_or_A_stops_all_B(self):
        for anchor in (None,packet((5.,1.,0.))['uncertain_objects'][0]['anchor']):
            data=packet();second=deepcopy(data['uncertain_objects'][0]);second['detection_index']=1
            second['anchor']=anchor
            if anchor:second['anchor']['track_id']=8
            data['uncertain_objects'].append(second)
            self.assertFalse(relation(data).all_outside);self.assertEqual(relation(data).speed_cap,0.)
    def test_duplicate_ID_or_index_cannot_authorize_crawl(self):
        for field in ('detection_index','track_id'):
            data=packet();second=deepcopy(data['uncertain_objects'][0]);second['detection_index']=1
            if field=='detection_index':second['detection_index']=0;second['anchor']['track_id']=8
            data['uncertain_objects'].append(second)
            with self.assertRaises(ValueError):relation(data)
    def test_duplicate_JSON_keys_and_nan_rejected(self):
        with self.assertRaises(ValueError):decode('{"schema":1,"schema":2}',3,10)
        for value in ('NaN','Infinity','-Infinity'):
            with self.assertRaises(ValueError):decode('{"x":'+value+'}',3,10)
    def test_future_stamp_past_tick_bool_and_changed_stamp_rejected(self):
        for path,value in [('tick',True),('stamp_ns',1)]:
            data=packet();data[path]=value
            with self.assertRaises(ValueError):decode(json.dumps(data),3,10_100_000_000)
        data=packet();data['uncertain_objects'][0]['anchor']['stamp_ns']=data['stamp_ns']
        with self.assertRaises(ValueError):relation(data)
    def test_route_end_or_invalid_tangent_is_D(self):
        for route in ([(0.,0.,1.,0.,2.,0.)],[(0.,0.,2.,0.,500.,0.)],[]):
            self.assertEqual(relation(packet(),route=route).relations[0].state,'D')
    def test_crawl_and_minimum_uncertainty_parameters_are_validated(self):
        for kw in (dict(crawl_speed=1.1),dict(position_error=.1),dict(pedestrian_speed=2.),dict(max_anchor_age=1.)):
            with self.assertRaises(ValueError):Policy(**kw)
    def test_known_unreliable_velocity_is_not_declared_measured(self):
        data=packet();data['known_objects']=[dict(track_id=9,class_name='person',position=[1.,0.,0.],
            velocity=None,reliable=True,confidence=.9,num_points=3,age=2)]
        with self.assertRaises(ValueError):relation(data)


class CompositionTest(unittest.TestCase):
    def setUp(self):self.core=RiskCoordinator(BRAKING,PEDESTRIAN)
    def step(self,tick=3, *, known=(),proof=None,rule=False,sensor=False,candidates=(),speed=0.):
        return self.core.evaluate(tick,0.,speed,Frame(tick,ZoneData(8.,candidates,3.),True),
            Frame(tick,ObservationHold('synthetic',known,proof or relation(packet(tick=tick))),True),
            Frame(tick,rule,True),sensor=Frame(tick,sensor,True))
    def test_B_requests_only_limited_speed_and_not_normal_recovery(self):
        result=self.step();self.assertEqual(result.v_allowed,1.);self.assertFalse(result.inputs_complete)
        self.assertTrue(result.request_ready);self.assertFalse(result.emergency)
    def test_known_actual_pedestrian_is_processed_during_C(self):
        data=packet();data['uncertain_objects'][0]['anchor']=None
        person=Pedestrian(9,10.,0.,0.,0.,True,0.,0.)
        result=self.step(known=(person,),proof=relation(data))
        self.assertEqual(result.v_allowed,0.);self.assertIn(9,self.core.pedestrians.held)
    def test_existing_hazard_memory_is_not_deleted_by_B(self):
        self.step(2,known=(Pedestrian(9,10.,0.,0.,0.,True,0.,0.),))
        for tick in range(3,20):
            result=self.step(tick);self.assertEqual(result.v_allowed,0.)
            self.assertIn(9,self.core.pedestrians.held)
    def test_rule_health_occlusion_and_emergency_always_win(self):
        for kw in (dict(rule=True),dict(sensor=True),dict(candidates=(Candidate(1,1.,2.,0.),)),
                   dict(known=(Pedestrian(9,1.,0.,0.,0.,True,0.,0.),),speed=2.)):
            self.setUp();result=self.step(**kw);self.assertEqual(result.v_allowed,0.)
        self.assertTrue(result.emergency)
    def test_C_after_B_stops_immediately(self):
        self.assertEqual(self.step().v_allowed,1.)
        data=packet(tick=4);data['uncertain_objects'][0]['anchor']=None
        self.assertEqual(self.step(4,proof=relation(data)).v_allowed,0.)
    def test_past_proof_cannot_authorize_current_request(self):
        self.assertEqual(self.step(4,proof=relation(packet(tick=3))).v_allowed,0.)
    def test_duplicate_tick_cannot_override_prior_stop(self):
        data=packet();data['uncertain_objects'][0]['anchor']=None
        stopped=self.step(proof=relation(data));self.assertEqual(self.step(),stopped)


if __name__=='__main__':unittest.main()
