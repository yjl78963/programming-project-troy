from dataclasses import replace
import unittest
from pp_planning.occlusion_core import Candidate
from pp_planning.occlusion_creep import (evaluate_creep, evaluate_preview, PreviewPolicy,
    CreepCoordinator, validate_distance_tolerance)
from pp_planning.risk_core import RiskPolicy
from pp_planning.pedestrian_core import PedestrianPolicy, Pedestrian
from pp_planning.risk_integration import Frame, ZoneData


class EnvelopeToleranceTest(unittest.TestCase):
    policy=RiskPolicy(4.,1.,2.,2.,2.,2.,1.)
    c=Candidate(1,52.,58.,.45)

    def calc(self,s=50.,v=3.,creep=1.,tolerance=1.,items=None,policy=None):
        return evaluate_creep(s,v,8.33,(self.c,) if items is None else items,
            policy=policy or self.policy,creep_speed=creep,distance_tolerance=tolerance)

    def test_zero_is_exact_legacy(self):
        for s in (0.,30.,50.,54.,62.):
            for v in (0.,1.,1.027,8.):
                self.assertEqual(self.calc(s,v,tolerance=0.),evaluate_creep(s,v,8.33,(self.c,),policy=self.policy,creep_speed=1.))

    def test_within_one_metre_keeps_target_cap(self):
        strict=self.calc(tolerance=0.);r=self.calc()
        self.assertTrue(strict.emergency);self.assertFalse(r.emergency)
        self.assertEqual(r.v_allowed,strict.stop_cap)
        self.assertEqual(r.reason,'OCCLUSION_ENVELOPE_TOLERANCE')

    def test_beyond_one_metre_remains_emergency(self):
        self.assertTrue(self.calc(v=4.).emergency)

    def test_exact_distance_boundary(self):
        # usable=5m; at4m/s required=6m, exactly usable+1.
        self.assertFalse(self.calc(s=49.,v=4.,creep=0.).emergency)
        self.assertTrue(self.calc(s=49.,v=4.0001,creep=0.).emergency)

    def test_small_creep_overshoot_uses_equivalent_stopping_distance(self):
        r=self.calc(s=54.,v=1.027)
        self.assertFalse(r.emergency);self.assertEqual(r.v_allowed,1.)

    def test_creep_large_overshoot_stops(self):
        self.assertTrue(self.calc(s=54.,v=2.).emergency)

    def test_corridor_blockage_unchanged(self):
        blocked=(replace(self.c,lateral_gap=0.),)
        self.assertEqual(self.calc(s=52.,v=.5,items=blocked),self.calc(s=52.,v=.5,items=blocked,tolerance=0.))

    def test_mixed_blocked_candidate_wins(self):
        r=self.calc(s=54.,v=1.027,items=(self.c,Candidate(2,52.,58.,0.)))
        self.assertTrue(r.emergency);self.assertEqual(r.v_allowed,0.)

    def test_limit_and_cleared_candidates(self):
        r=evaluate_creep(54.,1.027,.4,(self.c,),policy=self.policy,creep_speed=1.,distance_tolerance=1.)
        self.assertEqual(r.v_allowed,.4)
        self.assertEqual(self.calc(items=(replace(self.c,cleared=True),)).v_allowed,8.33)

    def test_unknown_and_invalid_inputs(self):
        for items in (None,7,(replace(self.c,lateral_gap=-1.),)):
            r=evaluate_creep(50.,3.,8.33,items,policy=self.policy,creep_speed=1.,distance_tolerance=1.)
            self.assertFalse(r.valid)

    def test_configuration_budget(self):
        for v in (-.1,1.01,True,float('nan'),float('inf')):
            with self.assertRaises(ValueError):validate_distance_tolerance(v)
        with self.assertRaises(ValueError):self.calc(policy=replace(self.policy,stop_margin=1.))

    def test_extreme_finite_speed_not_tolerated(self):
        self.assertTrue(self.calc(v=1e308).emergency)

    def test_preview_and_tolerance_compose(self):
        r=evaluate_preview(50.,3.,8.33,(self.c,),policy=self.policy,creep_speed=1.,preview=PreviewPolicy(40.),distance_tolerance=1.)
        self.assertFalse(r.emergency);self.assertLessEqual(r.v_allowed,r.stop_cap)

    def test_pedestrian_rule_missing_and_sensor_precedence(self):
        p=PedestrianPolicy(self.policy,1.,.3,.2,3.,50.,.5,.1,2,1.5,.3)
        for case in ('child','rule','missing','sensor'):
            c=CreepCoordinator(self.policy,p,creep_speed=1.,preview=PreviewPolicy(40.),distance_tolerance=1.)
            people=(Pedestrian(7,53.,0.,0.,0.,True,0.,0.),) if case=='child' else ()
            r=c.evaluate(1,50.,3.,Frame(1,ZoneData(8.33,(self.c,),3.),True),
                None if case=='missing' else Frame(1,people,True),Frame(1,case=='rule',True),sensor=Frame(1,case=='sensor',True))
            self.assertEqual(r.v_allowed,0.,case)

if __name__=='__main__':unittest.main()
