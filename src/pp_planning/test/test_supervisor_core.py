"""Agreement checks; no ROS installation or running nodes required."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pp_planning.supervisor_core import Health, Request, decide  # noqa: E402


class SupervisorCoreTest(unittest.TestCase):
    def evaluate(self, **updates):
        args = dict(tick=10, method='proposed',
                    requests={'zone': Request(10, 8.0), 'risk': Request(10, 3.0)},
                    health=Health(10), elapsed=0.1, timeout=0.8, fixed_speed=2.0)
        args.update(updates)
        return decide(**args)

    def test_minimum_speed(self):
        result = self.evaluate()
        self.assertEqual((result.speed, result.source, result.emergency),
                         (3.0, 'risk', False))

    def test_emergency_is_or(self):
        result = self.evaluate(requests={'zone': Request(10, 8.0, True),
                                         'risk': Request(10, 3.0)})
        self.assertEqual((result.speed, result.source, result.emergency),
                         (3.0, 'risk', True))

    def test_wait_for_missing_request(self):
        self.assertIsNone(self.evaluate(requests={'zone': Request(10, 8.0)}))

    def test_request_timeout(self):
        result = self.evaluate(requests={'zone': Request(10, 8.0)}, elapsed=0.8)
        self.assertEqual((result.speed, result.emergency, result.kind),
                         (0.0, True, 'timeout'))
        self.assertIn('risk', result.reason)

    def test_late_complete_input_is_not_accepted(self):
        self.assertEqual(self.evaluate(elapsed=0.81).kind, 'timeout')

    def test_wait_for_missing_health(self):
        self.assertIsNone(self.evaluate(health=None))

    def test_health_timeout(self):
        result = self.evaluate(health=None, elapsed=0.8)
        self.assertTrue(result.emergency)
        self.assertIn('health', result.reason)

    def test_other_tick_request_does_not_match(self):
        for other_tick in (9, 11):
            with self.subTest(tick=other_tick):
                self.assertIsNone(self.evaluate(requests={
                    'zone': Request(10, 8.0), 'risk': Request(other_tick, 1.0)}))

    def test_other_tick_health_does_not_match(self):
        self.assertIsNone(self.evaluate(health=Health(9)))

    def test_aeb_uses_aeb_request(self):
        result = self.evaluate(method='aeb', requests={
            'zone': Request(10, 8.0), 'aeb_baseline': Request(10, 6.0),
            'risk': Request(10, 0.0, True)})
        self.assertEqual((result.speed, result.source, result.emergency),
                         (6.0, 'aeb_baseline', False))

    def test_aeb_waits_for_aeb_request(self):
        self.assertIsNone(self.evaluate(method='aeb'))

    def test_fixed_speed_cap(self):
        result = self.evaluate(method='fixed_slow',
                               requests={'zone': Request(10, 8.0)})
        self.assertEqual((result.speed, result.source), (2.0, 'fixed_slow'))

    def test_zone_limit_overrides_fixed_cap(self):
        result = self.evaluate(method='fixed_slow',
                               requests={'zone': Request(10, 1.0)})
        self.assertEqual((result.speed, result.source), (1.0, 'zone'))

    def test_sensor_fault_does_not_wait_for_risk(self):
        result = self.evaluate(health=Health(10, sensor_fault=True), requests={})
        self.assertEqual((result.speed, result.emergency, result.kind),
                         (0.0, False, 'sensor_fault'))

    def test_sensor_fault_is_not_reclassified_as_timeout(self):
        result = self.evaluate(health=Health(10, sensor_fault=True),
                               requests={}, elapsed=0.81)
        self.assertEqual((result.emergency, result.kind), (False, 'sensor_fault'))

    def test_estop_overrides_sensor_fault(self):
        result = self.evaluate(estop=True, health=Health(10, sensor_fault=True))
        self.assertEqual((result.speed, result.emergency, result.kind),
                         (0.0, True, 'estop'))

    def test_invalid_speed_is_rejected(self):
        for speed in (-1.0, float('nan'), float('inf')):
            with self.subTest(speed=speed):
                result = self.evaluate(requests={
                    'zone': Request(10, 8.0), 'risk': Request(10, speed)})
                self.assertEqual((result.speed, result.emergency, result.kind),
                                 (0.0, True, 'input_invalid'))

    def test_invalid_health_is_not_sensor_soft_stop(self):
        for health in (Health(10, complete=False), Health(10, ego_ok=False)):
            with self.subTest(health=health):
                result = self.evaluate(health=health)
                self.assertEqual((result.emergency, result.kind), (True, 'input_invalid'))

    def test_invalid_method(self):
        with self.assertRaises(ValueError):
            self.evaluate(method='unknown')

    def test_invalid_configuration(self):
        for update in ({'timeout': 0.0}, {'elapsed': -1.0},
                       {'fixed_speed': float('nan')}):
            with self.subTest(update=update), self.assertRaises(ValueError):
                self.evaluate(**update)


if __name__ == '__main__':
    unittest.main()
