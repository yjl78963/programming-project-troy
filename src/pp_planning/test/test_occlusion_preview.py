"""Lookahead constraints and safety precedence, independent of ROS."""
from dataclasses import replace
import math
import unittest
from pp_planning.occlusion_core import Candidate
from pp_planning.occlusion_creep import (PreviewPolicy, evaluate_preview, evaluate_creep,
                                         CreepCoordinator)
from pp_planning.risk_core import RiskPolicy
from pp_planning.risk_integration import Frame, ZoneData
from pp_planning.pedestrian_core import Pedestrian, PedestrianPolicy


class PreviewTest(unittest.TestCase):
    policy = RiskPolicy(4., 1., 2., 2., 2., 2., 1.)
    candidate = Candidate(1, 52., 58., .45)

    def calc(self, s=30., speed=0., items=None, limit=8.33, preview=PreviewPolicy(40.)):
        return evaluate_preview(s, speed, limit,
            (self.candidate,) if items is None else items, policy=self.policy,
            creep_speed=1., preview=preview)

    def test_disabled_exact_legacy(self):
        for s in (0., 30., 50., 54., 62.):
            for v in (0., 1., 8.):
                self.assertEqual(self.calc(s, v, preview=PreviewPolicy()),
                    evaluate_creep(s, v, 8.33, (self.candidate,), policy=self.policy, creep_speed=1.))

    def test_preview_lowers_approach_target_without_emergency(self):
        r = self.calc()
        self.assertEqual(r.reason, 'OCCLUSION_PREVIEW_BOUND')
        self.assertFalse(r.emergency)
        self.assertLess(r.v_allowed, r.stop_cap)

    def test_target_satisfies_every_sampled_deceleration_constraint(self):
        r = self.calc(s=20., limit=12.)
        bounds = []
        for n in range(81):
            d = n * .5
            usable = max(0., 58. - (20. + d) - 4.)
            cap = min(12., max(math.sqrt(16. + 8. * usable) - 4., 1.)) if 20.+d <= 61. else 12.
            bounds.append(math.sqrt(cap*cap + 3.*d))
        self.assertAlmostEqual(r.v_allowed, min(bounds), places=12)

    def test_immediate_emergency_not_relaxed(self):
        self.assertEqual(self.calc(speed=20.),
            evaluate_creep(30., 20., 8.33, (self.candidate,), policy=self.policy, creep_speed=1.))

    def test_creep_floor_preserved(self):
        self.assertEqual(self.calc(s=54., speed=1.).v_allowed, 1.)

    def test_current_zone_limit_preserved(self):
        self.assertLessEqual(self.calc(limit=.4).v_allowed, .4)

    def test_corridor_blockage_keeps_emergency(self):
        r = self.calc(s=52., speed=.5, items=(replace(self.candidate, lateral_gap=0.),))
        self.assertTrue(r.emergency)
        self.assertEqual(r.v_allowed, 0.)

    def test_cleared_passed_and_empty_unrestricted(self):
        for kwargs in ({'items':()}, {'items':(replace(self.candidate, cleared=True),)}, {'s':62.}):
            self.assertEqual(self.calc(**kwargs).v_allowed, 8.33)

    def test_unknown_and_invalid_inputs_remain_invalid(self):
        for items in (None, 7, (replace(self.candidate, lateral_gap=-1.),)):
            r = evaluate_preview(30., 0., 8.33, items, policy=self.policy,
                                 creep_speed=1., preview=PreviewPolicy(40.))
            self.assertFalse(r.valid)

    def test_generator_and_candidate_order(self):
        other = Candidate(2, 80., 86., .5)
        a = self.calc(items=(x for x in (self.candidate, other)))
        b = self.calc(items=(other, self.candidate))
        self.assertEqual(a, b)

    def test_invalid_and_unbounded_configuration_rejected(self):
        for p in ({'distance':-1.}, {'distance':41.}, {'distance':float('nan')},
                  {'deceleration':0.}, {'deceleration':float('inf')}, {'step':0.},
                  {'distance':40.,'step':.0001}, {'distance':True}):
            with self.subTest(p=p), self.assertRaises(ValueError): PreviewPolicy(**p)

    def test_nonmultiple_horizon_endpoint_included(self):
        a = self.calc(preview=PreviewPolicy(5.2, 1.5, 10.))
        near = self.calc(preview=PreviewPolicy(0.))
        cap = evaluate_creep(35.2, 0., 8.33, (self.candidate,), policy=self.policy, creep_speed=1.).v_allowed
        self.assertAlmostEqual(a.v_allowed, min(near.v_allowed, math.sqrt(cap**2+3.*5.2)))

    def test_diagnostic_tick_does_not_move_to_missing_input_frame(self):
        pedestrian = PedestrianPolicy(self.policy, 1., .3, .2, 3., 50., .5, .1, 2, 1.5, .3)
        c = CreepCoordinator(self.policy, pedestrian, creep_speed=1., preview=PreviewPolicy(40.))
        c.evaluate(1, 30., 0., Frame(1, ZoneData(8.33, (self.candidate,), 3.), True),
                   Frame(1, (), True), Frame(1, False, True))
        self.assertEqual(c.last_occlusion_tick, 1)
        c.evaluate(2, 30., 0., None, None, None)
        self.assertNotEqual(c.last_occlusion_tick, 2)

    def test_coordinator_preserves_pedestrian_rule_sensor_and_missing_input(self):
        pedestrian = PedestrianPolicy(self.policy, 1., .3, .2, 3., 50., .5, .1, 2, 1.5, .3)
        for case in ('child', 'rule', 'sensor', 'missing'):
            c = CreepCoordinator(self.policy, pedestrian, creep_speed=1., preview=PreviewPolicy(40.))
            people = (Pedestrian(7, 33., 0., 0., 0., True, 0., 0.),) if case=='child' else ()
            r = c.evaluate(1, 30., 3., Frame(1, ZoneData(8.33, (self.candidate,), 3.), True),
                None if case=='missing' else Frame(1, people, True), Frame(1, case=='rule', True),
                sensor=Frame(1, case=='sensor', True))
            self.assertEqual(r.v_allowed, 0., case)


if __name__ == '__main__': unittest.main()
