from types import SimpleNamespace as NS
import unittest
from pp_planning.risk_node import RiskEvaluator
from pp_planning.pedestrian_core import Pedestrian
from pp_planning.presentation_yield import TimedObservationYield
import test_presentation_yield as yield_fixtures
import json,time


class BoundsTest(unittest.TestCase):
    def test_inflation_moves_uncertain_bounds_toward_the_corridor(self):
        people=(Pedestrian(1,30.,3.3,0.,0.,True,2.,0.),Pedestrian(2,10.,0.,0.,0.,True,0.,0.))
        data=dict(tracks=[dict(track_id=1)],position_error=1.1)
        bounded=RiskEvaluator.inflate_continued_people(NS(),people,data,NS(route_s=20.))
        self.assertAlmostEqual(bounded[0].lateral,2.2);self.assertAlmostEqual(bounded[0].s,28.9)
        self.assertAlmostEqual(bounded[0].road_edge_distance,.9)
        self.assertEqual(bounded[1],people[1])
    def test_uncertainty_overlapping_the_corridor_remains_inside(self):
        p=Pedestrian(1,30.,.8,0.,0.,True,0.,1.)
        b=RiskEvaluator.inflate_continued_people(NS(),(p,),dict(tracks=[dict(track_id=1)],position_error=1.1),NS(route_s=20.))
        self.assertEqual(b[0].lateral,0.)
    def test_missing_bound_object_is_invalid(self):
        with self.assertRaisesRegex(ValueError,'OBJECT_MISSING'):
            RiskEvaluator.inflate_continued_people(NS(),(),dict(tracks=[dict(track_id=1)],position_error=1.1),NS(route_s=20.))

    def test_unaware_wire_quality_stays_uncertain_and_copy_is_explicit(self):
        objects=NS(objects=[NS(track_id=1,confidence=0.,num_points=0)])
        data=dict(tracks=[dict(track_id=1,measured_reliable=True,confidence=.9,num_points=20)])
        copied=RiskEvaluator.continued_object_copy(NS(),objects,data)
        self.assertEqual(objects.objects[0].confidence,0.)
        self.assertEqual(copied.objects[0].num_points,20)
        data['tracks'][0]['measured_reliable']=False
        self.assertEqual(RiskEvaluator.continued_object_copy(NS(),objects,data).objects[0].confidence,0.)


class SupportedClearanceTest(unittest.TestCase):
    def setUp(self):
        self.core=TimedObservationYield(yield_fixtures.TimedYieldTests.policy);self.tick=0
        self.step((Pedestrian(1,20.,-1.,0.,1.,True,0.,1.),))
    def person(self,vl=.15,lateral=2.2,identity=1,reliable=True):
        return Pedestrian(identity,20.,lateral,0.,vl,reliable,0.,-vl)
    def step(self,people,supported=True,degraded=False):
        self.tick+=1;self.core.stamp_ns=10**11+self.tick*50_000_000
        self.core.current_support_ids={1} if supported else set()
        return self.core.evaluate(self.tick,0.,0.,8.,people,sensor_degraded=degraded)
    def ready(self):
        for i in range(21):result=self.step((self.person(vl=.15 if i%2 else -.15),))
        return result
    def test_spatial_current_trajectory_releases_without_velocity_sign_streak(self):
        result=self.ready();self.assertEqual(result.held_ids,())
        self.assertEqual(self.core.release_evidence[1]['basis'],'CURRENT_LIDAR_TRAJECTORY_OPPOSITE_SIDE')
    def test_current_reentry_or_intent_immediately_stops(self):
        self.ready()
        self.assertEqual(self.step((self.person(vl=-.5),)).v_allowed,0.)
        self.assertIn(1,self.core.held)
    def test_predicted_entry_alone_prevents_clearance(self):
        for _ in range(25):result=self.step((self.person(vl=-.25),))
        self.assertIn(1,result.held_ids)
    def test_missing_measurement_cannot_count_as_clearance(self):
        for _ in range(15):self.step((self.person(vl=-.15),))
        self.step((),supported=False)
        for _ in range(10):result=self.step((self.person(vl=-.15),))
        self.assertIn(1,result.held_ids)
    def test_unreliable_input_and_sensor_loss_reset_evidence(self):
        for _ in range(15):self.step((self.person(vl=-.15),))
        self.step((self.person(reliable=False),))
        self.assertFalse(self.core.support_history)
        self.step(None,supported=False,degraded=True)
        self.assertFalse(self.core.support_history)
    def test_current_corridor_occupancy_keeps_stop(self):
        self.ready();result=self.step((self.person(lateral=.8,vl=-1.),))
        self.assertEqual(result.v_allowed,0.);self.assertIn(1,result.held_ids)
    def test_other_pedestrian_memory_is_not_removed(self):
        for i in range(21):result=self.step((self.person(vl=.15 if i%2 else -.15),self.person(identity=2,lateral=0.,vl=0.)))
        self.assertEqual(result.held_ids,(2,));self.assertEqual(result.v_allowed,0.)
    def test_same_side_does_not_release(self):
        for _ in range(25):result=self.step((self.person(lateral=-2.2,vl=.15),))
        self.assertIn(1,result.held_ids)
    def test_id_change_does_not_inherit_positive_history(self):
        for _ in range(15):self.step((self.person(vl=-.15),))
        for _ in range(25):result=self.step((self.person(identity=2,vl=-.15),))
        # Existing unique measured rebind may move held 1 -> 2. The hazard
        # must remain held; the new ID must not inherit the support history.
        self.assertEqual(result.v_allowed,0.)
        self.assertTrue(result.held_ids)
        self.assertNotIn(2,self.core.support_history)


class StatusBindingTest(unittest.TestCase):
    def setUp(self):
        self.ego=NS(tick=7,header=NS(stamp=NS(sec=100,nanosec=0)))
        self.data=dict(schema='troy.lidar-continuation.v1',tick=7,stamp_ns=100_000_000_000,
            enabled=True,model='CURRENT_EXCLUSIVE_LIDAR_WITH_RECENT_TRUSTED_OFFSET',position_error=1.1,
            tracks=[dict(track_id=1,support_stamp_ns=100_000_000_000,foot_stamp_ns=99_000_000_000,
                measured_reliable=True,confidence=.9,num_points=12)])
        from pp_planning.uncertain_object_core import Policy
        self.evidence=dict(schema='troy.object-evidence.v1',tick=7,stamp_ns=100_000_000_000,
            stream_id='a'*32,known_objects=[],uncertain_objects=[],detection_gap=False,
            measurement_times_refreshed_by_uncertainty=False)
        self.node=NS(lidar_continuation_enabled=True,timeout=.6,pedestrian=NS(pedestrian_radius=.3),
            uncertainty_policy=Policy(),fusion_statuses={})
    def read(self,stamp=100_000_000_000,age=0.,frame='map'):
        self.node.fusion_statuses[7]=((stamp,frame,'PUBLISHED',False,json.dumps(self.evidence),True,json.dumps(self.data)),time.monotonic()-age)
        return RiskEvaluator.continuation_evidence(self.node,self.ego)
    def test_current_stamp_bound_status_is_accepted(self):self.assertEqual(self.read(),self.data)
    def test_stale_or_wrong_header_status_never_authorizes_quality(self):
        for kw in (dict(age=1.),dict(stamp=1),dict(frame='camera')):
            with self.assertRaisesRegex(ValueError,'WAIT_CURRENT'):self.read(**kw)
    def test_duplicate_id_or_forged_support_time_rejected(self):
        from copy import deepcopy
        original=deepcopy(self.data)
        self.data['tracks']*=2
        with self.assertRaises(ValueError):self.read()
        self.data=original;self.data['tracks'][0]['support_stamp_ns']-=1
        with self.assertRaises(ValueError):self.read()
    def test_old_foot_is_not_relabelled_as_a_current_measurement(self):
        self.data['tracks'][0]['foot_stamp_ns']=100_000_000_000
        with self.assertRaises(ValueError):self.read()
    def test_small_or_nonfinite_error_rejected(self):
        for error in (.1,float('nan'),10.):
            self.data['position_error']=error
            with self.assertRaises(ValueError):self.read()
    def test_invalid_or_unreliable_source_quality_cannot_be_restored(self):
        for key,value in [('confidence',float('nan')),('num_points',0),('measured_reliable','true')]:
            original=self.data['tracks'][0][key];self.data['tracks'][0][key]=value
            with self.assertRaises(ValueError):self.read()
            self.data['tracks'][0][key]=original
    def test_default_feature_does_not_interpret_conditional_evidence(self):
        self.node.lidar_continuation_enabled=False
        self.assertIsNone(RiskEvaluator.continuation_evidence(self.node,self.ego))

    def test_fusion_restart_id_reuse_invalidates_session_without_clearing_memory(self):
        self.node.held={1:10.};self.read()
        self.evidence['stream_id']='b'*32
        with self.assertRaisesRegex(ValueError,'STREAM_CHANGED'):self.read()
        self.assertEqual(self.node.held,{1:10.})
        self.evidence['stream_id']='a'*32
        with self.assertRaisesRegex(ValueError,'STREAM_CHANGED'):self.read()
    def test_malformed_first_stream_cannot_establish_a_binding(self):
        self.evidence['stream_id']='invalid'
        with self.assertRaises(ValueError):self.read()
        self.assertIsNone(getattr(self.node,'lidar_continuation_stream',None))

    def test_explicit_legacy_hold_without_continuation_preserves_stop_path(self):
        self.node.fusion_statuses[7]=((100_000_000_000,'map','POSITION_UNCONFIRMED',True,None,False,None),time.monotonic())
        self.assertIsNone(RiskEvaluator.continuation_evidence(self.node,self.ego))
        self.assertIsNone(getattr(self.node,'lidar_continuation_stream',None))
    def test_published_without_continuation_is_still_invalid(self):
        self.node.fusion_statuses[7]=((100_000_000_000,'map','PUBLISHED',False,None,True,None),time.monotonic())
        with self.assertRaises((ValueError,TypeError)):RiskEvaluator.continuation_evidence(self.node,self.ego)
