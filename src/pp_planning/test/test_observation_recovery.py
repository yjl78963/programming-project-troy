import unittest
from pp_planning.observation_recovery import ObservationRecovery


class RecoveryTests(unittest.TestCase):
    def step(self, gate, tick, hold=False, speed=0., complete=True, emergency=False, stamp=None):
        return gate.update(tick, stamp or 1_000_000_000+tick*50_000_000, speed,
                           hold=hold, complete=complete and not hold, emergency=emergency)

    def test_periodic_one_in_five_hold_recovers_in_50_ticks(self):
        gate = ObservationRecovery()
        for tick in range(1, 50):
            self.assertTrue(self.step(gate, tick, hold=tick % 5 == 1))
        self.assertFalse(self.step(gate, 50))

    def test_ratio_and_current_tail_are_both_required(self):
        gate = ObservationRecovery()
        for tick in range(1, 51):
            self.assertTrue(self.step(gate, tick, hold=tick in (1, 49)))
        self.assertTrue(self.step(gate, 51))
        self.assertFalse(self.step(gate, 52))

    def test_persistent_and_majority_hold_never_recover(self):
        for pattern in (lambda t: True, lambda t: t % 2 == 1):
            gate = ObservationRecovery()
            for tick in range(1, 501):
                self.assertTrue(self.step(gate, tick, hold=pattern(tick)))

    def test_two_clear_then_three_holds_and_single_clear_cannot_recover(self):
        # 20/50 healthy or nearly continuous uncertainty never authorizes motion.
        for pattern in (lambda t:t%5 not in (3,4),lambda t:t%25!=0):
            gate=ObservationRecovery()
            for tick in range(1,1001):
                self.assertTrue(self.step(gate,tick,hold=pattern(tick)))
            self.assertTrue(gate.active)

    def test_moving_or_invalid_speed_cannot_build_history(self):
        for speed in (.11, -.01, float('nan'), float('inf')):
            gate = ObservationRecovery()
            self.step(gate, 1, hold=True)
            for tick in range(2, 70):
                self.assertTrue(self.step(gate, tick, speed=speed))
            self.assertEqual(len(gate.samples), 0)

    def test_duplicate_and_old_evidence_cannot_advance_or_erase(self):
        gate = ObservationRecovery()
        self.step(gate, 1, hold=True)
        self.step(gate, 2)
        before = tuple(gate.samples)
        for tick in (2, 1, 2):
            self.assertTrue(self.step(gate, tick))
        self.assertEqual(tuple(gate.samples), before)

    def test_tick_stamp_and_large_time_gaps_clear_history(self):
        for tick, stamp in ((51, 3_550_000_000), (50, 9_000_000_000)):
            gate = ObservationRecovery()
            for t in range(1, 50):
                self.step(gate, t, hold=t == 1)
            self.assertTrue(self.step(gate, tick, stamp=stamp))
            self.assertEqual(len(gate.samples), 1)

    def test_seconds_are_required_even_with_enough_samples(self):
        gate = ObservationRecovery()
        for tick in range(1, 100):
            self.assertTrue(self.step(gate, tick, hold=tick == 1, stamp=1_000_000_000+tick*1_000_000))

    def test_emergency_and_incomplete_frames_are_not_healthy(self):
        for argument in (dict(emergency=True), dict(complete=False)):
            gate = ObservationRecovery()
            self.step(gate, 1, hold=True)
            for tick in range(2, 80):
                self.assertTrue(self.step(gate, tick, **argument))
            self.assertEqual(gate.healthy, 0)

    def test_new_hold_rearms_after_recovery(self):
        gate = ObservationRecovery()
        for tick in range(1, 51):
            self.step(gate, tick, hold=tick == 1)
        self.assertFalse(gate.active)
        self.assertTrue(self.step(gate, 51, hold=True))
        self.assertEqual(len(gate.samples), 1)

    def test_configuration_rejects_unsafe_or_invalid_values(self):
        for kwargs in (dict(window=1), dict(window=True), dict(ratio=.79), dict(ratio=float('nan')),
                       dict(tail=1), dict(seconds=0), dict(stopped_speed=.2)):
            with self.assertRaises(ValueError):
                ObservationRecovery(**kwargs)


if __name__ == '__main__':
    unittest.main()
