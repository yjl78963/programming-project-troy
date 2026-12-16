"""Virtual route cases and compatibility with the existing Supervisor core."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pp_planning.zone_core import Zone, evaluate_zone  # noqa: E402
from pp_planning.supervisor_core import Health, Request, decide  # noqa: E402


class ZoneCoreTest(unittest.TestCase):
    def evaluate(self, s=0.0, zones=(), **updates):
        policy = dict(default_limit=12.0, decel=2.0, buffer_distance=2.0)
        policy.update(updates)
        return evaluate_zone(s, zones, **policy)

    def test_missing_map_is_invalid(self):
        result = self.evaluate(zones=None)
        self.assertFalse(result.valid)
        self.assertIsNone(result.zone_type)
        self.assertEqual((result.requested_speed, result.reason), (0.0, 'MAP_NOT_RECEIVED'))

    def test_received_empty_map_is_general(self):
        result = self.evaluate()
        self.assertTrue(result.valid)
        self.assertEqual((result.zone_type, result.speed_limit, result.requested_speed), (0, 12, 12))

    def test_far_before_school(self):
        result = self.evaluate(zones=(Zone(1, 100, 200, 8),))
        self.assertEqual((result.zone_type, result.requested_speed), (0, 12))
        self.assertEqual((result.dist_to_next_zone, result.next_speed_limit), (100, 8))

    def test_inside_school(self):
        for limit in (8.0, 0.0):
            with self.subTest(limit=limit):
                result = self.evaluate(30, (Zone(1, 20, 80, limit),))
                self.assertEqual((result.zone_type, result.speed_limit, result.requested_speed),
                                 (1, limit, limit))

    def test_start_boundary_is_included(self):
        result = self.evaluate(20, (Zone(1, 20, 80, 8),))
        self.assertEqual((result.zone_type, result.requested_speed), (1, 8))

    def test_end_boundary_is_excluded(self):
        result = self.evaluate(80, (Zone(1, 20, 80, 8),))
        self.assertEqual((result.zone_type, result.requested_speed), (0, 12))

    def test_map_order_does_not_change_result(self):
        zones = (Zone(1, 20, 80, 8), Zone(2, 120, 160, 6))
        self.assertEqual(self.evaluate(10, zones), self.evaluate(10, tuple(reversed(zones))))

    def test_next_transition_can_be_zone_exit(self):
        result = self.evaluate(30, (Zone(1, 20, 80, 8),))
        self.assertEqual((result.dist_to_next_zone, result.next_speed_limit), (50, 12))

    def test_no_next_transition_is_none(self):
        result = self.evaluate(90, (Zone(1, 20, 80, 8),))
        self.assertIsNone(result.dist_to_next_zone)
        self.assertEqual(result.next_speed_limit, 12)

    def test_preview_braking_formula(self):
        result = self.evaluate(0, (Zone(1, 20, 80, 4),))
        self.assertAlmostEqual(result.requested_speed, math.sqrt(4**2 + 2 * 2 * 18))
        self.assertEqual(result.reason, 'APPROACH_LOWER_LIMIT')

    def test_buffer_reaches_entry_limit_before_boundary(self):
        result = self.evaluate(18, (Zone(1, 20, 80, 4),))
        self.assertEqual(result.requested_speed, 4)

    def test_farther_stricter_zone_also_limits_speed(self):
        result = self.evaluate(0, (Zone(1, 10, 20, 10), Zone(2, 22, 80, 2)))
        self.assertEqual((result.dist_to_next_zone, result.next_speed_limit), (10, 10))
        self.assertAlmostEqual(result.requested_speed, math.sqrt(2**2 + 2 * 2 * 20))

    def test_overlapping_zones_take_lowest_limit_and_school_mode(self):
        result = self.evaluate(30, (Zone(1, 20, 80, 8), Zone(2, 25, 50, 6)))
        self.assertEqual((result.zone_type, result.speed_limit, result.requested_speed), (1, 6, 6))

    def test_ineffective_boundary_is_skipped(self):
        result = self.evaluate(15, (Zone(1, 10, 20, 8), Zone(1, 20, 30, 8)))
        self.assertEqual((result.dist_to_next_zone, result.next_speed_limit), (15, 12))

    def test_invalid_map(self):
        for zone in (Zone(1, -1, 20, 8), Zone(1, 20, 20, 8), Zone(1, 30, 20, 8),
                     Zone(9, 0, 20, 8), Zone(True, 0, 20, 8), Zone(1, 0, math.inf, 8),
                     Zone(1, 0, 20, math.nan), Zone(1, 0, 20, -1), 'bad zone'):
            with self.subTest(zone=zone):
                result = self.evaluate(zones=(zone,))
                self.assertFalse(result.valid)
                self.assertEqual((result.requested_speed, result.reason), (0, 'INVALID_MAP'))

    def test_invalid_position(self):
        for position in (-1, math.nan, math.inf, True):
            with self.subTest(position=position):
                result = self.evaluate(position)
                self.assertFalse(result.valid)
                self.assertEqual(result.reason, 'INVALID_POSITION')

    def test_invalid_configuration(self):
        for update in ({'default_limit': -1}, {'default_limit': math.nan}, {'decel': 0},
                       {'decel': math.inf}, {'buffer_distance': -1}):
            with self.subTest(update=update), self.assertRaises(ValueError):
                self.evaluate(**update)

    def test_request_never_exceeds_current_limit(self):
        zones = (Zone(1, 20, 80, 8), Zone(2, 90, 110, 3))
        for s in (0, 10, 19, 20, 50, 79, 80, 89, 90, 110, 150):
            with self.subTest(s=s):
                result = self.evaluate(s, zones)
                self.assertTrue(0 <= result.requested_speed <= result.speed_limit)

    def test_zone_request_limits_supervisor(self):
        result = self.evaluate(30, (Zone(1, 20, 80, 8),))
        requests = {'zone': Request(10, result.requested_speed), 'risk': Request(10, 10.0)}
        output = decide(10, 'proposed', requests, Health(10), 0.1,
                        timeout=0.8, fixed_speed=2.0)
        self.assertEqual((output.speed, output.emergency), (8, False))

    def test_invalid_zone_is_not_a_normal_request(self):
        result = self.evaluate(zones=None)
        requests = {'risk': Request(10, 4.0)}
        if result.valid:
            requests['zone'] = Request(10, result.requested_speed)
        output = decide(10, 'proposed', requests, Health(10), 0.8,
                        timeout=0.8, fixed_speed=2.0)
        self.assertEqual((output.speed, output.emergency, output.kind), (0, True, 'timeout'))


if __name__ == '__main__':
    unittest.main()
