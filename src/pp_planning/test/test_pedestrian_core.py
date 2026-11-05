"""Synthetic route-coordinate observations; this is not a perception evaluation."""

from dataclasses import replace
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pp_planning.pedestrian_core import Pedestrian, PedestrianPolicy, PedestrianYield  # noqa: E402
from pp_planning.risk_core import RiskPolicy  # noqa: E402
from pp_planning.supervisor_core import Health, Request, decide  # noqa: E402


class PedestrianCoreTest(unittest.TestCase):
    policy = PedestrianPolicy(
        braking=RiskPolicy(4.0, 1.0, 2.0, 2.0, 2.0, 2.0, 1.0),
        ego_half_width=1.0, pedestrian_radius=0.3, lateral_margin=0.2,
        prediction_horizon=3.0, yield_distance=50.0, release_margin=0.5,
        clear_speed=0.1, clear_frames=2, intent_distance=1.5, intent_speed=0.3)

    def setUp(self):
        self.core, self.tick = PedestrianYield(self.policy), 0

    def person(self, track_id=1, s=20.0, lateral=0.0, v_s=0.0, v_lateral=0.0,
               reliable=True, edge=2.0, toward=0.0):
        return Pedestrian(track_id, s, lateral, v_s, v_lateral, reliable, edge, toward)

    def evaluate(self, people=(), tick=None, **updates):
        self.tick = self.tick + 1 if tick is None else tick
        return self.core.evaluate(self.tick, updates.pop('ego_s', 0.0),
            updates.pop('ego_speed', 1.0), updates.pop('speed_limit', 8.0), people, **updates)

    def test_fresh_empty_frame_has_no_visible_restriction(self):
        result = self.evaluate(())
        self.assertTrue(result.valid)
        self.assertEqual((result.v_allowed, result.reason), (8, 'NO_VISIBLE_PEDESTRIAN_RESTRICTION'))

    def test_missing_frame_is_not_empty(self):
        result = self.evaluate(None)
        self.assertFalse(result.valid)
        self.assertEqual((result.v_allowed, result.emergency), (0, True))

    def test_explicit_sensor_degradation_is_distinct(self):
        result = self.evaluate(None, sensor_degraded=True)
        self.assertFalse(result.valid)
        self.assertEqual((result.v_allowed, result.emergency, result.reason), (0, False, 'SENSOR_UNAVAILABLE'))

    def test_unreliable_person_requires_yield(self):
        result = self.evaluate((self.person(lateral=4, v_lateral=1, reliable=False),))
        self.assertEqual((result.v_allowed, result.reason), (0, 'OBSERVATION_UNCERTAIN'))
        self.core = PedestrianYield(self.policy)
        self.assertEqual(self.evaluate((self.person(s=100, reliable=False),)).v_allowed, 0)

    def test_occupied_corridor_stops_supervisor_and_near_person_escalates(self):
        result = self.evaluate((self.person(),))
        output = decide(1, 'proposed', {'zone': Request(1, 8), 'risk': Request(1, result.v_allowed)},
                        Health(1), 0.1, timeout=0.8, fixed_speed=2.0)
        self.assertEqual((output.speed, output.emergency), (0, False))
        result = self.evaluate((self.person(s=3),), ego_speed=2)
        self.assertTrue(result.emergency)

    def test_predicted_corridor_entry_requires_yield(self):
        result = self.evaluate((self.person(lateral=3, v_lateral=-1),))
        self.assertEqual((result.v_allowed, result.entry_time), (0, 1.5))

    def test_outside_prediction_horizon_with_known_context(self):
        result = self.evaluate((self.person(lateral=5, v_lateral=-0.5, edge=4, toward=0.1),))
        self.assertEqual(result.v_allowed, 8)

    def test_agreed_intent_boundaries(self):
        result = self.evaluate((self.person(lateral=6, edge=1.5, toward=0.3),))
        self.assertEqual(result.v_allowed, 0)

    def test_below_intent_threshold_with_known_context(self):
        for edge, toward in ((1.5001, 0.3), (1.5, 0.2999)):
            with self.subTest(edge=edge, toward=toward):
                self.core = PedestrianYield(self.policy)
                self.assertEqual(self.evaluate((self.person(lateral=6, edge=edge, toward=toward),)).v_allowed, 8)

    def test_unknown_road_edge_does_not_mean_no_intent(self):
        result = self.evaluate((self.person(lateral=6, edge=None, toward=None),))
        self.assertEqual((result.v_allowed, result.reason), (0, 'INTENT_UNKNOWN'))

    def test_empty_frame_does_not_clear_previous_person(self):
        self.evaluate((self.person(),))
        result = self.evaluate(())
        self.assertEqual((result.v_allowed, result.held_ids, result.reason), (0, (1,), 'TRACK_NOT_REOBSERVED'))

    def test_release_requires_two_fresh_positive_observations(self):
        self.evaluate((self.person(),))
        clear = (self.person(lateral=3, v_lateral=1, toward=-1),)
        self.assertEqual(self.evaluate(clear).v_allowed, 0)
        self.assertEqual(self.evaluate(clear).v_allowed, 8)

    def test_missing_observation_resets_clear_streak(self):
        self.evaluate((self.person(),))
        clear = (self.person(lateral=3, v_lateral=1, toward=-1),)
        self.evaluate(clear)
        self.evaluate(())
        self.assertEqual(self.evaluate(clear).v_allowed, 0)
        self.assertEqual(self.evaluate(clear).v_allowed, 8)
        self.core = PedestrianYield(self.policy)
        self.evaluate((self.person(),), tick=20)
        self.evaluate(clear, tick=21)
        self.assertEqual(self.evaluate(clear, tick=24).v_allowed, 0)
        self.assertEqual(self.evaluate(clear, tick=25).v_allowed, 8)

    def test_duplicate_and_old_ticks_do_not_count_as_clear_frames(self):
        self.evaluate((self.person(),), tick=10)
        clear = (self.person(lateral=3, v_lateral=1, toward=-1),)
        self.evaluate(clear, tick=11)
        self.assertEqual(self.evaluate(clear, tick=11).v_allowed, 0)
        self.assertFalse(self.evaluate(clear, tick=9).valid)
        self.assertEqual(self.evaluate(clear, tick=12).v_allowed, 8)

    def test_stationary_or_inward_person_does_not_release(self):
        self.evaluate((self.person(),))
        for velocity in (0.0, -1.0):
            for _ in range(3):
                self.assertEqual(self.evaluate((self.person(lateral=3, v_lateral=velocity),)).v_allowed, 0)

    def test_unreliable_clear_position_cannot_release(self):
        self.evaluate((self.person(),))
        for _ in range(3):
            result = self.evaluate((self.person(lateral=3, v_lateral=1, reliable=False),))
            self.assertEqual(result.v_allowed, 0)

    def test_each_held_id_needs_its_own_clear_evidence(self):
        self.evaluate((self.person(1), self.person(2)))
        clear = (self.person(1, lateral=3, v_lateral=1, toward=-1),)
        self.evaluate(clear)
        result = self.evaluate(clear)
        self.assertEqual((result.held_ids, result.critical_track_id, result.v_allowed), ((2,), 2, 0))

    def test_longitudinal_motion_and_interest_range(self):
        self.assertEqual(self.evaluate((self.person(s=-8),)).v_allowed, 8)
        self.assertEqual(self.evaluate((self.person(s=-5, v_s=1),)).v_allowed, 0)
        self.core = PedestrianYield(self.policy)
        self.assertEqual(self.evaluate((self.person(s=100, v_s=-30),)).v_allowed, 0)

    def test_invalid_inputs_are_not_normal_empty_frames(self):
        for people in ((self.person(), self.person()), (self.person(s=math.nan),),
                       (self.person(edge=-1),), (self.person(reliable=1),), ('bad',)):
            with self.subTest(people=people):
                self.assertFalse(self.evaluate(people).valid)
        self.assertFalse(self.evaluate((), ego_speed=math.nan).valid)
        self.assertFalse(self.evaluate((), tick=True).valid)

    def test_invalid_policy(self):
        for change in ({'ego_half_width': 0}, {'prediction_horizon': 0}, {'yield_distance': -1},
                       {'clear_frames': True}, {'clear_frames': 0}, {'intent_distance': -1}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                PedestrianYield(replace(self.policy, **change))


if __name__ == '__main__':
    unittest.main()
