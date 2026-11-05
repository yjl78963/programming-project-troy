"""Virtual-time MRM/MRC tests. These do not measure physical stopping."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pp_planning.supervisor_core import Decision, Health, Request, decide  # noqa: E402
from pp_planning.supervisor_state import SupervisorState  # noqa: E402


NORMAL = Decision(5.0, False, 'risk', 'normal', 'MIN_ALLOWED_SPEED')
FAULT = Decision(0.0, False, 'supervisor', 'sensor_fault', 'SENSOR_FAULT')
TIMEOUT = Decision(0.0, True, 'supervisor', 'timeout', 'INPUT_MISSING:risk')
URGENT = Decision(0.0, True, 'aeb_baseline', 'normal', 'PEDESTRIAN')


class SupervisorStateTest(unittest.TestCase):
    def make(self):
        return SupervisorState(v_stop=0.1, t_hold=0.5, max_sample_gap=0.25)

    def stopped(self, machine):
        for stamp in (0.0, 0.25, 0.5):
            output = machine.update(FAULT, speed=0.0, sim_time=stamp)
        self.assertEqual(output.mode, 'MRC')
        return output

    def test_normal_and_waiting(self):
        m = self.make()
        self.assertIsNone(m.update(None, speed=1.0, sim_time=0).target)
        output = m.update(NORMAL, speed=1.0, sim_time=0.1)
        self.assertEqual((output.mode, output.target), ('NORMAL', NORMAL))

    def test_normal_aeb_emergency_does_not_latch_mrm(self):
        m = self.make()
        output = m.update(URGENT, speed=1.0, sim_time=0)
        self.assertTrue(output.target.emergency)
        self.assertFalse(m.latched)
        self.assertEqual(m.update(NORMAL, speed=0, sim_time=0.1).target.speed, 5.0)

    def test_sensor_fault_recovery_does_not_release(self):
        m = self.make()
        for stamp, decision in ((0, FAULT), (0.1, NORMAL), (0.2, None)):
            output = m.update(decision, speed=1.0, sim_time=stamp)
            self.assertEqual((output.mode, output.target.speed,
                              output.target.emergency), ('MRM', 0.0, False))

    def test_estop_false_does_not_release(self):
        m = self.make()
        m.update(None, speed=1.0, sim_time=0, estop=True)
        output = m.update(NORMAL, speed=1.0, sim_time=0.1, estop=False)
        self.assertEqual((output.mode, output.target.speed,
                          output.target.emergency), ('MRM', 0.0, True))

    def test_continuous_stop_hold(self):
        m = self.make()
        self.assertEqual(m.update(FAULT, speed=0, sim_time=0).mode, 'MRM')
        self.assertEqual(m.update(FAULT, speed=0, sim_time=0.25).mode, 'MRM')
        self.assertEqual(m.update(FAULT, speed=-0.05, sim_time=0.5).mode, 'MRC')

    def test_movement_restarts_hold(self):
        m = self.make()
        for stamp, speed in ((0, 0), (0.25, 0), (0.375, 0.2),
                             (0.5, 0), (0.75, 0)):
            self.assertEqual(m.update(FAULT, speed=speed, sim_time=stamp).mode, 'MRM')
        self.assertEqual(m.update(FAULT, speed=0, sim_time=1.0).mode, 'MRC')

    def test_sample_gap_does_not_count_as_continuous_stop(self):
        m = self.make()
        m.update(FAULT, speed=0, sim_time=0)
        self.assertEqual(m.update(FAULT, speed=0, sim_time=0.75).mode, 'MRM')
        m.update(FAULT, speed=0, sim_time=1.0)
        self.assertEqual(m.update(FAULT, speed=0, sim_time=1.25).mode, 'MRC')

    def test_repeated_time_does_not_complete_hold(self):
        m = self.make()
        for _ in range(20):
            self.assertEqual(m.update(FAULT, speed=0, sim_time=0).mode, 'MRM')

    def test_reversed_time_latches_and_restarts_hold(self):
        m = self.make()
        self.stopped(m)
        output = m.update(NORMAL, speed=0, sim_time=0.25, reset=True)
        self.assertEqual(output.mode, 'MRM')
        self.assertTrue(output.target.emergency)
        self.assertFalse(output.reset_accepted)
        self.assertIn('TIME_REVERSED', output.reason)

    def test_invalid_observation_cannot_reset(self):
        for speed, stamp in ((float('nan'), 0.75), (float('inf'), 0.75),
                             (0, float('nan')), (0, -1)):
            with self.subTest(speed=speed, stamp=stamp):
                m = self.make()
                self.stopped(m)
                output = m.update(NORMAL, speed=speed, sim_time=stamp, reset=True)
                self.assertEqual(output.mode, 'MRM')
                self.assertTrue(output.target.emergency)
                self.assertFalse(output.reset_accepted)

    def test_hard_stop_upgrades_and_never_downgrades(self):
        m = self.make()
        m.update(FAULT, speed=1, sim_time=0)
        self.assertTrue(m.update(TIMEOUT, speed=1, sim_time=0.1).target.emergency)
        self.assertTrue(m.update(FAULT, speed=1, sim_time=0.2).target.emergency)

    def test_rolling_after_mrc_returns_to_mrm(self):
        m = self.make()
        self.stopped(m)
        output = m.update(NORMAL, speed=-0.2, sim_time=0.75)
        self.assertEqual((output.mode, output.target.speed), ('MRM', 0.0))

    def test_early_reset_is_rejected_and_not_queued(self):
        m = self.make()
        output = m.update(FAULT, speed=1, sim_time=0, reset=True)
        self.assertFalse(output.reset_accepted)
        for stamp in (0.125, 0.375, 0.625):
            output = m.update(NORMAL, speed=0, sim_time=stamp)
        self.assertEqual((output.mode, output.target.speed), ('MRC', 0.0))
        self.assertTrue(m.latched)

    def test_reset_rejected_while_estop_active(self):
        m = self.make()
        self.stopped(m)
        output = m.update(NORMAL, speed=0, sim_time=0.75, estop=True, reset=True)
        self.assertFalse(output.reset_accepted)
        self.assertTrue(output.target.emergency)
        self.assertIn('ESTOP_ACTIVE', output.reason)

    def test_reset_requires_ready_nonemergency_inputs(self):
        for decision in (None, FAULT, URGENT,
                         Decision(float('nan'), False, 'risk', 'normal', ''),
                         Decision(-1.0, False, 'risk', 'normal', '')):
            with self.subTest(decision=decision):
                m = self.make()
                self.stopped(m)
                output = m.update(decision, speed=0, sim_time=0.75, reset=True)
                self.assertEqual(output.mode, 'MRC')
                self.assertFalse(output.reset_accepted)
                self.assertEqual(output.target.speed, 0.0)

    def test_valid_reset_holds_zero_until_time_advances(self):
        m = self.make()
        self.stopped(m)
        output = m.update(NORMAL, speed=0, sim_time=0.75, reset=True)
        self.assertTrue(output.reset_accepted)
        self.assertEqual((output.mode, output.target.speed), ('NORMAL', 0.0))
        self.assertEqual(m.update(NORMAL, speed=0, sim_time=0.75).target.speed, 0.0)
        self.assertEqual(m.update(NORMAL, speed=0, sim_time=0.875).target.speed, 5.0)

    def test_school_zone_mode_and_reset(self):
        m = self.make()
        self.assertEqual(m.update(NORMAL, speed=0, sim_time=0,
                                  normal_mode='SCHOOL_ZONE').mode, 'SCHOOL_ZONE')
        self.stopped(m)
        output = m.update(NORMAL, speed=0, sim_time=0.75, reset=True,
                          normal_mode='SCHOOL_ZONE')
        self.assertEqual(output.mode, 'SCHOOL_ZONE')

    def test_invalid_parameters_and_mode(self):
        for change in ({'v_stop': -1}, {'t_hold': 0},
                       {'max_sample_gap': float('nan')}):
            args = dict(v_stop=0.1, t_hold=0.5, max_sample_gap=0.25)
            args.update(change)
            with self.subTest(change=change), self.assertRaises(ValueError):
                SupervisorState(**args)
        with self.assertRaises(ValueError):
            self.make().update(NORMAL, speed=0, sim_time=0, normal_mode='BAD')

    def test_invalid_or_unknown_decision_stops(self):
        for decision in (Decision(float('nan'), False, 'risk', 'normal', ''),
                         Decision(5.0, False, 'x', 'unknown', 'UNKNOWN')):
            with self.subTest(decision=decision):
                output = self.make().update(decision, speed=1, sim_time=0)
                self.assertEqual((output.mode, output.target.speed,
                                  output.target.emergency), ('MRM', 0.0, True))

    def test_core_to_state_integration(self):
        m = self.make()
        fault = decide(1, 'proposed', {}, Health(1, sensor_fault=True), 0.1,
                       timeout=0.8, fixed_speed=2.0)
        output = m.update(fault, speed=1, sim_time=0)
        self.assertEqual((output.mode, output.target.emergency), ('MRM', False))
        for tick, stamp in ((2, 0.125), (3, 0.375), (4, 0.625)):
            ready = decide(tick, 'proposed', {'zone': Request(tick, 8.0),
                           'risk': Request(tick, 3.0)}, Health(tick), 0.1,
                           timeout=0.8, fixed_speed=2.0)
            output = m.update(ready, speed=0, sim_time=stamp)
        self.assertEqual((output.mode, output.target.speed), ('MRC', 0.0))
        ready = decide(5, 'proposed', {'zone': Request(5, 8.0),
                       'risk': Request(5, 3.0)}, Health(5), 0.1,
                       timeout=0.8, fixed_speed=2.0)
        output = m.update(ready, speed=0, sim_time=0.75, reset=True)
        self.assertTrue(output.reset_accepted)


if __name__ == '__main__':
    unittest.main()
