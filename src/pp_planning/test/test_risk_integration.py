"""Synthetic Risk integration. Legal context in these tests is explicitly supplied."""

from dataclasses import replace
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pp_planning.occlusion_core import Candidate  # noqa: E402
from pp_planning.pedestrian_core import Pedestrian, PedestrianPolicy  # noqa: E402
from pp_planning.risk_core import RiskPolicy  # noqa: E402
from pp_planning.risk_integration import Frame, ZoneData, RiskCoordinator  # noqa: E402
from pp_planning.supervisor_core import Health, Request, decide  # noqa: E402


class RiskIntegrationTest(unittest.TestCase):
    braking = RiskPolicy(4.0, 1.0, 2.0, 2.0, 2.0, 2.0, 1.0)
    pedestrian_policy = PedestrianPolicy(braking, 1.0, 0.3, 0.2, 3.0, 50.0, 0.5, 0.1, 2, 1.5, 0.3)

    def setUp(self):
        self.core = RiskCoordinator(self.braking, self.pedestrian_policy)
        self.tick = 0

    def evaluate(self, candidates=(), people=(), *, ego_s=0.0, speed=1.0,
                 limit=8.0, rule=False, tick=None, sensor=None, **changes):
        self.tick = self.tick + 1 if tick is None else tick
        args = dict(tick=self.tick, ego_s=ego_s, ego_speed=speed,
                    zone=Frame(self.tick, ZoneData(limit, candidates, 3.0), True),
                    objects=Frame(self.tick, people, True), rules=Frame(self.tick, rule, True),
                    sensor=Frame(self.tick, sensor, True) if sensor is not None else None)
        args.update(changes)
        return self.core.evaluate(**args)

    @staticmethod
    def person(track_id=7, lateral=0.0, velocity=0.0):
        return Pedestrian(track_id, 20.0, lateral, 0.0, velocity, True, 2.0, -abs(velocity))

    def test_known_empty_inputs_allow_model_free(self):
        result = self.evaluate()
        self.assertEqual((result.inputs_complete, result.request_ready, result.decision,
                          result.v_allowed, result.emergency), (True, True, 'FREE', 8, False))

    def test_occlusion_cap_is_combined_with_zone_limit(self):
        result = self.evaluate((Candidate(91, 5, 10, 4),))
        self.assertEqual((result.v_allowed, result.decision, result.critical_obstacle_id),
                         (4, 'OCCLUSION_STOPPABLE', 91))
        self.assertIsNone(result.critical_track_id)
        self.core = RiskCoordinator(self.braking, self.pedestrian_policy)
        result = self.evaluate((c for c in (Candidate(91, 5, 10, 4),)))
        self.assertEqual(result.v_allowed, 4)

    def test_visible_person_overrides_occlusion_cap(self):
        result = self.evaluate((Candidate(91, 5, 10, 4),), (self.person(),))
        self.assertEqual((result.v_allowed, result.decision, result.critical_track_id),
                         (0, 'PEDESTRIAN_YIELD', 7))
        self.assertEqual(result.critical_obstacle_id, 91)

    def test_emergency_is_not_masked_by_rule_stop(self):
        result = self.evaluate((Candidate(1, 5, 10, 4),), speed=5, rule=True)
        self.assertTrue(result.emergency)
        self.assertIsNone(result.decision)
        self.assertEqual(result.v_allowed, 0)

    def test_rule_stop_is_not_fabricated_as_a_pedestrian(self):
        result = self.evaluate(rule=True)
        self.assertEqual((result.request_ready, result.v_allowed, result.reason), (True, 0, 'RULE_STOP'))
        self.assertIsNone(result.decision)
        self.assertIsNone(result.critical_track_id)

    def test_missing_rule_context_cannot_be_free(self):
        for kwargs in ({'rule': None}, {'rules': None}):
            result = self.evaluate(**kwargs)
            self.assertFalse(result.inputs_complete or result.request_ready)
            self.assertIsNone(result.decision)

    def test_missing_zone_cannot_be_empty_occlusions(self):
        result = self.evaluate(zone=None)
        self.assertFalse(result.request_ready)
        self.assertEqual(result.v_allowed, 0)
        for coverage in (None, 0.0, 2.9):
            result = self.evaluate(zone=Frame(self.tick + 1, ZoneData(8, (), coverage), True))
            self.assertFalse(result.request_ready)
            self.assertEqual(result.reason, 'REAR_COVERAGE_UNCONFIRMED')

    def test_missing_objects_without_sensor_evidence_withholds_request(self):
        result = self.evaluate(objects=None)
        self.assertFalse(result.request_ready)
        self.assertTrue(result.emergency)

    def test_same_tick_sensor_degradation_allows_only_stop_request(self):
        result = self.evaluate(objects=None, sensor=True)
        self.assertEqual((result.inputs_complete, result.request_ready, result.v_allowed,
                          result.emergency, result.decision), (False, True, 0, False, None))

    def test_stale_sensor_evidence_does_not_waive_missing_objects(self):
        result = self.evaluate(objects=None, sensor=Frame(99, True, True))
        self.assertFalse(result.request_ready)
        self.assertEqual(result.reason, 'SENSOR_EVIDENCE_NOT_CURRENT')

    def test_mismatched_or_stale_component_frames_are_rejected(self):
        for field, data in (('zone', ZoneData(8.0, (), 3.0)), ('objects', ()), ('rules', False)):
            for fresh, offset in ((False, 0), (True, 100)):
                tick = self.tick + 1
                result = self.evaluate(**{field: Frame(tick + offset, data, fresh)})
                self.assertFalse(result.request_ready)
                self.assertIsNone(result.decision)

    def test_empty_frame_keeps_previous_yield(self):
        self.evaluate(people=(self.person(),))
        result = self.evaluate()
        self.assertEqual((result.v_allowed, result.decision), (0, 'PEDESTRIAN_YIELD'))

    def test_missing_global_context_resets_clear_streak(self):
        self.evaluate(people=(self.person(),))
        clear = (self.person(lateral=3, velocity=1),)
        self.evaluate(people=clear)
        self.evaluate(people=clear, rule=None)
        self.assertEqual(self.evaluate(people=clear).v_allowed, 0)
        self.assertEqual(self.evaluate(people=clear).decision, 'FREE')

    def test_geometry_is_retained_until_rear_and_margin_pass(self):
        self.evaluate((Candidate(1, 5, 10, 4),))
        result = self.evaluate(ego_s=12, speed=0)
        self.assertIsNotNone(result.critical_obstacle_id)
        self.assertEqual(result.v_allowed, 0)
        self.assertIsNotNone(self.evaluate(ego_s=13, speed=0).critical_obstacle_id)
        self.assertEqual(self.evaluate(ego_s=13.01, speed=0).decision, 'FREE')

    def test_positive_clearance_can_remove_exact_cached_candidate(self):
        self.evaluate((Candidate(1, 5, 10, 4),))
        result = self.evaluate((Candidate(1, 5, 10, 4, cleared=True),))
        self.assertEqual(result.decision, 'FREE')
        self.evaluate((Candidate(2, 10, 20, 0),))
        result = self.evaluate((Candidate(2, 10, 20, 4),))
        self.assertEqual(result.v_allowed, 4)

    def test_sensor_degradation_cannot_count_as_pedestrian_clearance(self):
        self.evaluate(people=(self.person(),))
        clear = (self.person(lateral=3, velocity=1),)
        self.evaluate(people=clear, sensor=True)
        self.assertEqual(self.evaluate(people=clear).v_allowed, 0)
        self.assertEqual(self.evaluate(people=clear).decision, 'FREE')

    def test_invalid_payloads_are_not_sent_as_normal_requests(self):
        for changes in ({'candidates': None}, {'people': ('bad',)}, {'people': None}):
            result = self.evaluate(**changes)
            self.assertFalse(result.request_ready)
            self.assertIsNone(result.decision)

    def test_duplicate_and_old_ticks_do_not_release_yield(self):
        self.evaluate(people=(self.person(),), tick=10)
        clear = (self.person(lateral=3, velocity=1),)
        self.evaluate(people=clear, tick=11)
        self.assertEqual(self.evaluate(people=clear, tick=11).v_allowed, 0)
        self.assertFalse(self.evaluate(people=clear, tick=9).request_ready)
        self.assertEqual(self.evaluate(people=clear, tick=12).decision, 'FREE')

    def test_supervisor_accepts_stop_and_times_out_unknown_risk(self):
        result = self.evaluate(people=(self.person(),))
        requests = {'zone': Request(1, 8), 'risk': Request(1, result.v_allowed, result.emergency)}
        output = decide(1, 'proposed', requests, Health(1), 0.1, timeout=0.8, fixed_speed=2.0)
        self.assertEqual((output.speed, output.emergency), (0, False))
        unknown = self.evaluate(objects=None)
        self.assertFalse(unknown.request_ready)
        output = decide(2, 'proposed', {'zone': Request(2, 8)}, Health(2), 0.8,
                        timeout=0.8, fixed_speed=2.0)
        self.assertEqual((output.speed, output.emergency), (0, True))

    def test_cache_overflow_and_configuration_checks(self):
        self.core = RiskCoordinator(self.braking, self.pedestrian_policy, max_cached_candidates=1)
        self.evaluate((Candidate(1, 5, 10, 4),))
        result = self.evaluate((Candidate(2, 15, 20, 4),))
        self.assertEqual(result.reason, 'CANDIDATE_CACHE_OVERFLOW')
        self.assertFalse(result.request_ready)
        with self.assertRaises(ValueError):
            RiskCoordinator(self.braking, replace(self.pedestrian_policy,
                braking=replace(self.braking, front_offset=3)))


if __name__ == '__main__':
    unittest.main()
