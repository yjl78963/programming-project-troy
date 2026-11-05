"""Virtual health checks plus compatibility with the supervisor core."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'pp_planning'))
from pp_safety.health_core import Sample, evaluate_health  # noqa: E402
from pp_planning.supervisor_core import Health, Request, decide  # noqa: E402


class HealthCoreTest(unittest.TestCase):
    def evaluate(self, **updates):
        args = dict(tick=10, samples={
            'camera_front': Sample(10, 10.0, 0.01),
            'lidar_top': Sample(10, 10.0, 0.01)}, ego_received_at=10.0, now=10.0,
            missing_limit=6, delay_limit=0.3, sensor_timeout=1.0, ego_timeout=1.0,
            required_sensors=('camera_front', 'lidar_top'))
        args.update(updates)
        return evaluate_health(**args)

    def test_current_samples_are_healthy(self):
        report = self.evaluate()
        self.assertTrue(report.all_ok)
        self.assertTrue(all(s.current_tick and s.ticks_since_last == 0 for s in report.sensors))

    def test_five_missing_ticks_are_within_grace(self):
        report = self.evaluate(samples={'camera_front': Sample(5, 10.0, 0.01),
                                        'lidar_top': Sample(10, 10.0, 0.01)})
        camera = report.sensors[0]
        self.assertTrue(camera.ok)
        self.assertFalse(camera.current_tick)
        self.assertEqual((camera.ticks_since_last, camera.reason), (5, 'MISSING_GRACE'))

    def test_six_missing_ticks_are_fault(self):
        report = self.evaluate(samples={'camera_front': Sample(4, 10.0, 0.01),
                                        'lidar_top': Sample(10, 10.0, 0.01)})
        self.assertFalse(report.sensors[0].ok)
        self.assertTrue(report.sensors[1].ok)
        self.assertIn('MISSING_TICKS', report.sensors[0].reason)

    def test_delay_below_limit_is_healthy(self):
        report = self.evaluate(samples={'camera_front': Sample(10, 10.0, 0.299),
                                        'lidar_top': Sample(10, 10.0, 0.01)})
        self.assertTrue(report.all_ok)

    def test_delay_at_limit_is_fault(self):
        report = self.evaluate(samples={'camera_front': Sample(10, 10.0, 0.3),
                                        'lidar_top': Sample(10, 10.0, 0.01)})
        self.assertFalse(report.sensors[0].ok)
        self.assertIn('DELAY_LIMIT', report.sensors[0].reason)

    def test_sensor_wall_timeout_with_unchanged_tick(self):
        report = self.evaluate(samples={'camera_front': Sample(10, 9.0, 0.01),
                                        'lidar_top': Sample(10, 10.0, 0.01)})
        self.assertEqual(report.sensors[0].ticks_since_last, 0)
        self.assertFalse(report.sensors[0].ok)
        self.assertIn('SENSOR_TIMEOUT', report.sensors[0].reason)

    def test_ego_timeout_boundary(self):
        report = self.evaluate(ego_received_at=9.0)
        self.assertFalse(report.ego_state_ok)
        self.assertEqual(report.ego_reason, 'EGO_TIMEOUT')
        self.assertTrue(all(s.ok for s in report.sensors))

    def test_ego_not_received(self):
        report = self.evaluate(ego_received_at=None)
        self.assertFalse(report.ego_state_ok)
        self.assertEqual(report.ego_reason, 'EGO_NOT_RECEIVED')

    def test_never_received_is_not_healthy_zero_counter(self):
        report = self.evaluate(samples={'lidar_top': Sample(10, 10.0, 0.01)})
        camera = report.sensors[0]
        self.assertFalse(camera.ok)
        self.assertEqual((camera.ticks_since_last, camera.reason), (0, 'NOT_RECEIVED'))
        self.assertTrue(math.isnan(camera.delay))

    def test_no_sensor_messages_still_returns_required_names(self):
        report = self.evaluate(samples={})
        self.assertEqual([s.name for s in report.sensors], ['camera_front', 'lidar_top'])
        self.assertFalse(report.all_ok)

    def test_future_sensor_tick_is_not_used(self):
        report = self.evaluate(samples={'camera_front': Sample(11, 10.0, 0.01)})
        self.assertEqual(report.sensors[0].reason, 'INVALID_TICK')
        self.assertFalse(report.sensors[0].ok)

    def test_invalid_sensor_times(self):
        for sample in (Sample(10, 11.0, 0.01), Sample(10, -1.0, 0.01),
                       Sample(10, math.nan, 0.01), Sample(10, 10.0, math.inf),
                       Sample(10, 10.0, -0.01)):
            with self.subTest(sample=sample):
                result = self.evaluate(samples={'camera_front': sample}).sensors[0]
                self.assertFalse(result.ok)
                self.assertEqual(result.reason, 'INVALID_TIME')

    def test_counter_saturates_at_uint32(self):
        report = self.evaluate(tick=2**32 + 10, samples={'camera_front': Sample(0, 10.0, 0.01)})
        self.assertEqual(report.sensors[0].ticks_since_last, 2**32 - 1)
        self.assertFalse(report.sensors[0].ok)

    def test_invalid_tick_and_now(self):
        for update in ({'tick': -1}, {'tick': True}, {'now': math.nan}, {'now': -1.0}):
            with self.subTest(update=update), self.assertRaises(ValueError):
                self.evaluate(**update)

    def test_invalid_policy(self):
        for update in ({'missing_limit': 0}, {'missing_limit': 6.0},
                       {'delay_limit': 0.0}, {'sensor_timeout': math.inf},
                       {'ego_timeout': -1.0}, {'required_sensors': ()},
                       {'required_sensors': ('camera_front', 'camera_front')}):
            with self.subTest(update=update), self.assertRaises(ValueError):
                self.evaluate(**update)

    def test_sensor_order_follows_configuration(self):
        report = self.evaluate(required_sensors=('lidar_top', 'camera_front'))
        self.assertEqual([s.name for s in report.sensors], ['lidar_top', 'camera_front'])

    def test_sensor_recovery(self):
        failed = self.evaluate(samples={'camera_front': Sample(4, 10.0, 0.01)})
        self.assertFalse(failed.all_ok)
        self.assertTrue(self.evaluate().all_ok)

    def test_invalid_ego_time(self):
        for received in (-1.0, 11.0, math.nan, math.inf):
            with self.subTest(received=received):
                report = self.evaluate(ego_received_at=received)
                self.assertFalse(report.ego_state_ok)
                self.assertEqual(report.ego_reason, 'EGO_INVALID_TIME')

    def test_sensor_fault_maps_to_supervisor_soft_stop(self):
        report = self.evaluate(samples={'camera_front': Sample(4, 10.0, 0.01),
                                        'lidar_top': Sample(10, 10.0, 0.01)})
        health = Health(report.tick, sensor_fault=any(not s.ok for s in report.sensors),
                        ego_ok=report.ego_state_ok)
        decision = decide(10, 'proposed', {'zone': Request(10, 8.0)}, health,
                          0.1, timeout=0.8, fixed_speed=2.0)
        self.assertEqual((decision.speed, decision.emergency, decision.kind),
                         (0.0, False, 'sensor_fault'))

    def test_ego_fault_maps_to_supervisor_hard_stop(self):
        report = self.evaluate(ego_received_at=9.0)
        health = Health(report.tick, sensor_fault=any(not s.ok for s in report.sensors),
                        ego_ok=report.ego_state_ok)
        decision = decide(10, 'proposed', {}, health, 0.1, timeout=0.8, fixed_speed=2.0)
        self.assertEqual((decision.speed, decision.emergency, decision.kind),
                         (0.0, True, 'input_invalid'))


if __name__ == '__main__':
    unittest.main()
