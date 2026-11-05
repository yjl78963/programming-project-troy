"""Analytic map geometry cases. No CARLA, ROS, image or LiDAR is used."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pp_planning.occlusion_core import Box, evaluate_occlusions  # noqa: E402


class OcclusionCoreTest(unittest.TestCase):
    def evaluate(self, boxes=(), route=((0.0, 0.0), (100.0, 0.0)), ego_s=0.0, **updates):
        policy = dict(ego_half_width=1.0, margin=0.0)
        policy.update(updates)
        return evaluate_occlusions(route, boxes, ego_s, **policy)

    def test_right_roadside_box(self):
        result = self.evaluate((Box(1, 50, -3, 0, 6, 2),))
        self.assertTrue(result.valid)
        p, = result.candidates
        self.assertEqual((p.s_start, p.s_end, p.lateral_gap), (47, 53, 1))
        self.assertFalse(p.cleared)
        self.assertEqual((result.source, result.blocked_ids), ('map', ()))

    def test_left_and_right_are_symmetric(self):
        left = self.evaluate((Box(1, 50, 3, 0, 6, 2),))
        right = self.evaluate((Box(1, 50, -3, 0, 6, 2),))
        self.assertEqual(left, right)

    def test_rotated_and_translated_route(self):
        result = self.evaluate((Box(1, 7, 70, math.pi / 2, 6, 2),),
                               route=((10, 20), (10, 120)))
        p, = result.candidates
        self.assertAlmostEqual(p.s_start, 47)
        self.assertAlmostEqual(p.s_end, 53)
        self.assertAlmostEqual(p.lateral_gap, 1)

    def test_obstacle_rotated_ninety_degrees(self):
        p, = self.evaluate((Box(1, 50, -5, math.pi / 2, 6, 2),)).candidates
        self.assertAlmostEqual(p.s_start, 49)
        self.assertAlmostEqual(p.s_end, 51)
        self.assertAlmostEqual(p.lateral_gap, 1)

    def test_diagonal_box_envelope(self):
        p, = self.evaluate((Box(1, 50, -6, math.pi / 4, 6, 2),)).candidates
        self.assertAlmostEqual(p.s_start, 50 - math.sqrt(8))
        self.assertAlmostEqual(p.s_end, 50 + math.sqrt(8))
        self.assertAlmostEqual(p.lateral_gap, 5 - math.sqrt(8))

    def test_margin_expands_candidate_and_reduces_gap(self):
        p, = self.evaluate((Box(1, 50, -3, 0, 6, 2),), margin=0.25).candidates
        self.assertEqual((p.s_start, p.s_end, p.lateral_gap), (46.75, 53.25, 0.75))

    def test_behind_or_outside_route_is_not_a_forward_candidate(self):
        for box, ego_s in ((Box(1, 50, -3, 0, 6, 2), 60),
                           (Box(1, 110, -3, 0, 6, 2), 0),
                           (Box(1, -10, -3, 0, 6, 2), 0)):
            with self.subTest(box=box, ego_s=ego_s):
                result = self.evaluate((box,), ego_s=ego_s)
                self.assertTrue(result.valid)
                self.assertEqual(result.candidates, ())
                self.assertEqual(result.reason, 'NO_CANDIDATE')

    def test_ego_inside_longitudinal_interval_does_not_clear_it(self):
        p, = self.evaluate((Box(1, 50, -3, 0, 6, 2),), ego_s=50).candidates
        self.assertEqual((p.s_start, p.s_end), (47, 53))
        self.assertFalse(p.cleared)

    def test_corridor_touch_is_reported_as_possible_blockage(self):
        result = self.evaluate((Box(7, 50, -2, 0, 6, 2),))
        self.assertEqual(result.blocked_ids, (7,))
        self.assertEqual(result.candidates[0].lateral_gap, 0)

    def test_missing_obstacle_map_is_invalid(self):
        result = self.evaluate(None)
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, 'OBSTACLES_NOT_RECEIVED')

    def test_received_empty_map_is_valid(self):
        result = self.evaluate(())
        self.assertTrue(result.valid)
        self.assertEqual((result.candidates, result.reason), ((), 'EMPTY_MAP'))

    def test_missing_route_is_invalid_even_with_empty_map(self):
        result = self.evaluate((), route=None)
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, 'ROUTE_NOT_RECEIVED')

    def test_invalid_routes(self):
        for route in ((), ((0, 0),), ((0, 0), (0, 0)),
                      ((0, 0), (math.nan, 0)), ((0, 0), (1,)), 42):
            with self.subTest(route=route):
                result = self.evaluate(route=route)
                self.assertFalse(result.valid)
                self.assertEqual(result.reason, 'INVALID_ROUTE')

    def test_invalid_ego_position(self):
        for s in (-1, 101, math.nan, math.inf, True):
            with self.subTest(s=s):
                self.assertFalse(self.evaluate(ego_s=s).valid)

    def test_invalid_obstacle_invalidates_whole_result(self):
        valid = Box(1, 50, -3, 0, 6, 2)
        for bad in (Box(2, 50, -3, 0, 0, 2), Box(2, 50, -3, 0, 6, -2),
                    Box(2, math.nan, -3, 0, 6, 2), Box(2, 50, -3, math.inf, 6, 2),
                    Box(-1, 50, -3, 0, 6, 2), Box(2**32, 50, -3, 0, 6, 2), 'bad'):
            with self.subTest(bad=bad):
                result = self.evaluate((valid, bad))
                self.assertFalse(result.valid)
                self.assertEqual(result.candidates, ())

    def test_duplicate_input_ids_are_invalid(self):
        result = self.evaluate((Box(1, 30, -3, 0, 6, 2), Box(1, 60, -3, 0, 6, 2)))
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, 'DUPLICATE_OBSTACLE_ID')

    def test_invalid_configuration(self):
        for update in ({'ego_half_width': 0}, {'ego_half_width': -1},
                       {'ego_half_width': math.nan}, {'margin': -1}, {'margin': math.inf}):
            with self.subTest(update=update), self.assertRaises(ValueError):
                self.evaluate(**update)

    def test_adjacent_route_segments_merge(self):
        result = self.evaluate((Box(1, 50, -3, 0, 6, 2),), route=((0, 0), (50, 0), (100, 0)))
        p, = result.candidates
        self.assertEqual((p.s_start, p.s_end, p.lateral_gap), (47, 53, 1))

    def test_bend_can_produce_separate_candidates_for_one_id(self):
        result = self.evaluate((Box(1, 48, 3, 0, 4, 2),), route=((0, 0), (50, 0), (50, 50)))
        self.assertTrue(result.valid)
        self.assertEqual(len(result.candidates), 2)
        a, b = result.candidates
        self.assertEqual((a.s_start, a.s_end), (46, 50))
        self.assertAlmostEqual(b.s_start, 52)
        self.assertAlmostEqual(b.s_end, 54)
        self.assertEqual(result.blocked_ids, (1,))

    def test_input_order_does_not_change_sorted_result(self):
        boxes = (Box(9, 70, -3, 0, 6, 2), Box(2, 30, 3, 0, 6, 2))
        result = self.evaluate(boxes)
        self.assertEqual(result, self.evaluate(tuple(reversed(boxes))))
        self.assertEqual([p.obstacle_id for p in result.candidates], [2, 9])


if __name__ == '__main__':
    unittest.main()
