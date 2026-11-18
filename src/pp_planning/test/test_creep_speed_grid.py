"""Speed-grid protection boundaries; no vehicle-motion claims."""
from dataclasses import replace
import unittest
from pp_planning.occlusion_core import Candidate
from pp_planning.occlusion_creep import evaluate_creep, CreepCoordinator, PreviewPolicy
from pp_planning.risk_core import RiskPolicy
from pp_planning.risk_integration import Frame, ZoneData
from pp_planning.pedestrian_core import Pedestrian, PedestrianPolicy


class SpeedGrid(unittest.TestCase):
    policy = RiskPolicy(4., 1., 2., 2., 2., 2., 1.)
    side = Candidate(1, 51., 57., .5)

    def test_grid_caps_and_strict_emergency_boundary(self):
        for speed in (1., 1.5, 2., 3.):
            with self.subTest(speed=speed):
                result = evaluate_creep(53.9, speed, 8., (self.side,), policy=self.policy, creep_speed=speed)
                self.assertEqual(result.v_allowed, speed)
                self.assertFalse(result.emergency)
                above = evaluate_creep(53.9, speed+1e-5, 8., (self.side,), policy=self.policy, creep_speed=speed)
                self.assertTrue(above.emergency)
                blocked = evaluate_creep(53.9, speed, 8., (replace(self.side, lateral_gap=0.),), policy=self.policy, creep_speed=speed)
                self.assertEqual(blocked.v_allowed, 0.)
                self.assertTrue(blocked.emergency)

    def test_grid_preserves_limits_and_protective_arbitration(self):
        pedestrian = PedestrianPolicy(self.policy, 1., .3, .2, 3., 50., .5, .1, 2, 1.5, .3)
        for speed in (1., 1.5, 2., 3.):
            for case in ('limit', 'child', 'rule', 'missing', 'sensor'):
                with self.subTest(speed=speed, case=case):
                    core = CreepCoordinator(self.policy, pedestrian, creep_speed=speed, preview=PreviewPolicy(40.))
                    people = (Pedestrian(7, 56., 0., 0., 0., True, 0., 0.),) if case=='child' else ()
                    result = core.evaluate(1, 53.9, speed,
                        Frame(1, ZoneData(.4 if case=='limit' else 8., (self.side,), 3.), True),
                        None if case=='missing' else Frame(1, people, True),
                        Frame(1, case=='rule', True), sensor=Frame(1, case=='sensor', True))
                    self.assertEqual(result.v_allowed, .4 if case=='limit' else 0.)


if __name__ == '__main__': unittest.main()
