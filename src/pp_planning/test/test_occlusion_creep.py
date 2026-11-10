import unittest
from pp_planning.risk_core import RiskPolicy, evaluate_occlusion_risk
from pp_planning.occlusion_core import Candidate
from pp_planning.occlusion_creep import evaluate_creep, CreepCoordinator
from pp_planning.risk_integration import Frame, ZoneData
from pp_planning.pedestrian_core import Pedestrian, PedestrianPolicy


class CreepTest(unittest.TestCase):
    policy = RiskPolicy(4., 1., 2., 2., 2., 2., 1.)
    pedestrian = PedestrianPolicy(policy, 1., .3, .2, 3., 50., .5, .1, 2, 1.5, .3)

    def calc(self, candidates=None, speed=0., limit=8., creep=1., ego_s=53.9):
        return evaluate_creep(ego_s, speed, limit,
            (Candidate(1, 51., 57., 1.),) if candidates is None else candidates,
            policy=self.policy, creep_speed=creep)

    def test_default_zero_exact_legacy(self):
        for speed in (0., .5, 1., 5.):
            c=(Candidate(1,51.,57.,1.),)
            self.assertEqual(self.calc(c,speed,creep=0.),evaluate_occlusion_risk(53.9,speed,8.,c,policy=self.policy))

    def test_side_near_end_has_one_metre_per_second_floor(self):
        r=self.calc();self.assertEqual((r.v_allowed,r.emergency,r.reason),(1.,False,'OCCLUSION_CREEP_BOUND'))

    def test_going_one_is_not_envelope_emergency(self):
        self.assertFalse(self.calc(speed=1.).emergency)

    def test_above_creep_still_emergency(self):
        r=self.calc(speed=1.00001);self.assertTrue(r.emergency);self.assertEqual(r.v_allowed,0.)

    def test_corridor_occluder_never_gets_floor(self):
        r=self.calc((Candidate(2,51.,57.,0.),),speed=.5)
        self.assertTrue(r.emergency);self.assertEqual(r.v_allowed,0.)

    def test_blocked_candidate_wins_over_side(self):
        r=self.calc((Candidate(1,51.,57.,1.),Candidate(2,51.,57.,0.)))
        self.assertEqual(r.v_allowed,0.)

    def test_zone_limit_below_creep_is_preserved(self):
        self.assertEqual(self.calc(limit=.4).v_allowed,.4)

    def test_far_stop_cap_is_not_reduced(self):
        self.assertGreater(self.calc(ego_s=30.).v_allowed,1.)

    def test_rear_pass_releases(self):
        self.assertEqual(self.calc(ego_s=60.01).v_allowed,8.)

    def test_cleared_candidate_and_empty_have_no_floor(self):
        self.assertEqual(self.calc(()).v_allowed,8.)
        self.assertEqual(self.calc((Candidate(1,51.,57.,1.,True),)).v_allowed,8.)

    def test_invalid_inputs_stay_invalid(self):
        for c in (None,7,(Candidate(1,57.,51.,1.),)):
            if c is None:r=evaluate_creep(53.,0.,8.,None,policy=self.policy,creep_speed=1.)
            else:r=self.calc(c)
            self.assertFalse(r.valid)

    def test_bad_policy_value_rejected(self):
        for x in (-1.,1.01,float('nan'),True):
            with self.assertRaises(ValueError):self.calc(creep=x)

    def run_core(self, people=(), rule=False, objects=True, sensor=None):
        core=CreepCoordinator(self.policy,self.pedestrian,creep_speed=1.)
        r=core.evaluate(1,53.9,1.,Frame(1,ZoneData(8.,(Candidate(1,51.,57.,1.),),3.),True),
            Frame(1,people,True) if objects else None,Frame(1,rule,True),sensor=sensor)
        return core,r

    def test_coordinator_empty_people_creeps(self):
        _,r=self.run_core();self.assertEqual(r.v_allowed,1.);self.assertFalse(r.emergency)

    def test_visible_person_overrides_creep(self):
        _,r=self.run_core((Pedestrian(7,56.,0.,0.,0.,True,0.,0.),))
        self.assertEqual(r.v_allowed,0.);self.assertEqual(r.decision,'PEDESTRIAN_YIELD')

    def test_missing_objects_not_clear(self):
        _,r=self.run_core(objects=False);self.assertFalse(r.request_ready)

    def test_rule_stop_is_preserved(self):
        _,r=self.run_core(rule=True);self.assertEqual(r.v_allowed,0.);self.assertEqual(r.reason,'RULE_STOP')

    def test_sensor_fault_does_not_creep(self):
        _,r=self.run_core(sensor=Frame(1,True,True));self.assertEqual(r.v_allowed,0.)

    def test_duplicate_result_is_identical(self):
        c,r=self.run_core();self.assertIs(c.evaluate(1,0.,0.,None,None,None),r)


if __name__=='__main__':unittest.main()
