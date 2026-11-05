"""Analytic stopping/pass inequalities and compatibility with min-speed arbitration."""

from dataclasses import replace
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pp_planning.occlusion_core import Candidate  # noqa: E402
from pp_planning.risk_core import (RiskPolicy, evaluate_occlusion_risk,
                                   pass_first_possible, stopping_cap)  # noqa: E402
from pp_planning.supervisor_core import Health, Request, decide  # noqa: E402


class RiskCoreTest(unittest.TestCase):
    policy = RiskPolicy(4.0, 1.0, 2.0, 2.0, 2.0, 2.0, 1.0)

    def evaluate(self, items=(), ego_s=0.0, speed=3.0, limit=12.0, policy=None):
        return evaluate_occlusion_risk(ego_s, speed, limit, items, policy=policy or self.policy)

    def test_stopping_equation_has_known_solution(self):
        self.assertEqual(stopping_cap(6.0, 4.0, 1.0), 4.0)

    def test_zero_reaction_time(self):
        self.assertEqual(stopping_cap(8.0, 4.0, 0.0), 8.0)

    def test_zero_distance(self):
        self.assertEqual(stopping_cap(0.0, 4.0, 0.5), 0.0)

    def test_no_occlusions_is_only_a_component_result(self):
        result = self.evaluate()
        self.assertTrue(result.valid)
        self.assertEqual((result.v_allowed, result.reason), (12, 'NO_OCCLUSION_RESTRICTION'))
        self.assertIsNone(result.critical_obstacle_id)

    def test_missing_zone_info_is_not_empty(self):
        result = self.evaluate(None)
        self.assertFalse(result.valid)
        self.assertTrue(result.emergency)
        self.assertEqual(result.v_allowed, 0)

    def test_front_offset_and_margin_are_used(self):
        result = self.evaluate((Candidate(7, 5, 10, 4),))
        self.assertEqual((result.stop_cap, result.v_allowed, result.critical_obstacle_id), (4, 4, 7))
        self.assertTrue(result.stoppable_now)
        self.assertFalse(result.emergency)

    def test_zone_limit_still_caps_request(self):
        result = self.evaluate((Candidate(1, 5, 10, 4),), limit=2)
        self.assertEqual(result.v_allowed, 2)

    def test_nearest_tightest_constraint_and_order(self):
        items = (Candidate(9, 25, 30, 2), Candidate(2, 5, 10, 2))
        result = self.evaluate(items)
        self.assertEqual(result, self.evaluate(tuple(reversed(items))))
        self.assertEqual((result.critical_obstacle_id, result.stop_cap), (2, 4))

    def test_reaction_delay_and_margin_reduce_cap(self):
        items = (Candidate(1, 5, 20, 2),)
        base = self.evaluate(items).v_allowed
        slower = self.evaluate(items, policy=replace(self.policy, reaction_time=1.5)).v_allowed
        more_margin = self.evaluate(items, policy=replace(self.policy, stop_margin=4.0)).v_allowed
        self.assertLess(slower, base)
        self.assertLess(more_margin, base)

    def test_overspeed_requests_emergency_stop(self):
        result = self.evaluate((Candidate(1, 5, 10, 4),), speed=5)
        self.assertFalse(result.stoppable_now)
        self.assertEqual((result.v_allowed, result.emergency, result.reason),
                         (0, True, 'STOPPING_ENVELOPE_EXCEEDED'))

    def test_stationary_with_no_remaining_margin_holds_zero(self):
        result = self.evaluate((Candidate(1, 0, 3, 2),), speed=0)
        self.assertEqual((result.v_allowed, result.emergency), (0, False))

    def test_corridor_overlap_uses_footprint_start(self):
        result = self.evaluate((Candidate(1, 10, 20, 0),))
        self.assertEqual(result.stop_cap, 4)
        self.assertFalse(result.pass_first_now)

    def test_clear_flag_is_a_producer_contract(self):
        result = self.evaluate((Candidate(1, 5, 10, 4, cleared=True),))
        self.assertEqual(result.reason, 'NO_OCCLUSION_RESTRICTION')

    def test_keep_candidate_until_rear_and_margin_pass(self):
        item = (Candidate(1, 5, 10, 4),)
        self.assertEqual(self.evaluate(item, ego_s=12, speed=0).v_allowed, 0)
        self.assertIsNotNone(self.evaluate(item, ego_s=13, speed=0).stop_cap)
        self.assertIsNone(self.evaluate(item, ego_s=13.01, speed=0).stop_cap)

    def test_pass_first_is_strict_and_uses_rear_clearance(self):
        self.assertFalse(pass_first_possible(13, 6.5, 4, 2))
        self.assertTrue(pass_first_possible(13, 8, 4, 2))
        self.assertFalse(pass_first_possible(13, 0, 4, 2))
        self.assertFalse(pass_first_possible(13, 8, 0, 2))

    def test_pass_first_diagnostic_does_not_enable_unsafe_cap(self):
        result = self.evaluate((Candidate(1, 5, 10, 4),), speed=8)
        self.assertTrue(result.pass_first_now)
        self.assertFalse(result.stoppable_now)
        self.assertTrue(result.emergency)
        self.assertEqual(result.v_allowed, 0)
        # At 6m/s neither stopping (needs >6m) nor passing first (needs >6.5m/s) holds.
        self.assertGreater(6 * 1.0 + 6**2 / (2 * 4), 6)
        self.assertFalse(pass_first_possible(13, 6, 4, 2))

    def test_invalid_inputs(self):
        for item in (Candidate(1, 10, 5, 2), Candidate(1, 5, 10, -1),
                     Candidate(1, 5, math.nan, 2), Candidate(-1, 5, 10, 2),
                     Candidate(1, 5, 10, 2, cleared=1), 'bad'):
            with self.subTest(item=item):
                self.assertFalse(self.evaluate((item,)).valid)
        for values in ({'ego_s': -1}, {'speed': math.nan}, {'limit': math.inf}):
            with self.subTest(values=values):
                self.assertFalse(self.evaluate(**values).valid)

    def test_invalid_policy(self):
        for changes in ({'a_brake': 0}, {'reaction_time': -1}, {'pedestrian_speed': 0},
                        {'front_offset': -1}, {'rear_offset': math.nan}, {'stop_margin': -1}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.evaluate(policy=replace(self.policy, **changes))

    def test_lower_arbitrated_speed_preserves_stopping_bound(self):
        result = self.evaluate((Candidate(1, 5, 10, 4),))
        for zone_speed in (0.0, 1.0, 3.0, 4.0, 8.0):
            requests = {'zone': Request(10, zone_speed), 'risk': Request(10, result.v_allowed)}
            output = decide(10, 'proposed', requests, Health(10), 0.1,
                            timeout=0.8, fixed_speed=2.0)
            self.assertLessEqual(output.speed * 1.0 + output.speed**2 / 8, 6 + 1e-9)

    def test_invalid_component_is_not_sent_as_normal_risk(self):
        result = self.evaluate(None)
        requests = {'zone': Request(10, 8.0)}
        if result.valid:
            requests['risk'] = Request(10, result.v_allowed)
        output = decide(10, 'proposed', requests, Health(10), 0.8,
                        timeout=0.8, fixed_speed=2.0)
        self.assertEqual((output.speed, output.emergency), (0, True))


if __name__ == '__main__':
    unittest.main()
