import unittest
from pp_planning.response_grace import ResponseGrace


class ResponseGraceTests(unittest.TestCase):
    def test_one_missing_then_new_valid_frame(self):
        g=ResponseGrace();self.assertEqual(g.missing(1,1_000_000_000),'hold')
        self.assertEqual(g.ready(2,1_050_000_000),'recovered');self.assertEqual(g.count,0)

    def test_ten_missing_frames_hold_eleventh_latches(self):
        g=ResponseGrace()
        for tick in range(1,11):self.assertEqual(g.missing(tick,1_000_000_000+(tick-1)*50_000_000),'hold')
        self.assertEqual(g.count,10)
        self.assertEqual(g.missing(11,1_500_000_000),'expired')

    def test_simulated_half_second_also_bounds_slow_frames(self):
        g=ResponseGrace()
        for tick in range(1,6):self.assertEqual(g.missing(tick,1_000_000_000+(tick-1)*100_000_000),'hold')
        self.assertEqual(g.missing(6,1_500_000_000),'expired')

    def test_exact_time_boundary(self):
        g=ResponseGrace()
        for tick,ns in enumerate((1_000_000_000,1_200_000_000,1_400_000_000,1_499_999_999),1):
            self.assertEqual(g.missing(tick,ns),'hold')
        self.assertEqual(g.missing(5,1_500_000_000),'expired')

    def test_duplicates_do_not_consume_more_ticks(self):
        g=ResponseGrace();g.missing(1,1_000_000_000)
        for _ in range(20):self.assertEqual(g.missing(1,1_000_000_000),'hold')
        self.assertEqual(g.count,1)

    def test_late_same_frame_cannot_clear_budget(self):
        g=ResponseGrace();g.missing(1,1_000_000_000)
        self.assertEqual(g.ready(1,1_000_000_000),'hold');self.assertEqual(g.count,1)

    def test_expiry_is_sticky_until_explicit_reset(self):
        g=ResponseGrace(ticks=1);g.missing(1,1_000_000_000);g.missing(2,1_050_000_000)
        self.assertEqual(g.ready(3,1_100_000_000),'expired')
        g.reset();self.assertEqual(g.ready(3,1_100_000_000),'ready')

    def test_reversed_time_is_invalid(self):
        g=ResponseGrace();g.missing(1,1_000_000_000)
        self.assertEqual(g.missing(2,999_999_999),'invalid')

    def test_nonadvancing_time_is_invalid(self):
        g=ResponseGrace();g.missing(1,1_000_000_000)
        self.assertEqual(g.missing(2,1_000_000_000),'invalid')

    def test_gap_does_not_reset_the_loss_streak(self):
        g=ResponseGrace();g.missing(1,1_000_000_000)
        self.assertEqual(g.missing(3,1_100_000_000),'invalid')
        self.assertEqual(g.ready(4,1_150_000_000),'invalid')

    def test_long_sim_gap_does_not_resume(self):
        g=ResponseGrace();g.missing(1,1_000_000_000)
        self.assertEqual(g.ready(2,1_300_000_000),'invalid')

    def test_healthy_gaps_have_no_missing_budget(self):
        g=ResponseGrace();g.ready(1,1_000_000_000);g.ready(10,1_450_000_000)
        self.assertEqual(g.count,0);self.assertEqual(g.missing(11,1_500_000_000),'hold')

    def test_recovery_cannot_extend_elapsed_budget(self):
        g=ResponseGrace()
        for tick in range(1,5):g.missing(tick,1_000_000_000+(tick-1)*125_000_000)
        self.assertEqual(g.ready(5,1_500_000_001),'expired')

    def test_valid_recovery_at_exact_half_second(self):
        g=ResponseGrace()
        for tick in range(1,11):g.missing(tick,1_000_000_000+(tick-1)*50_000_000)
        self.assertEqual(g.ready(11,1_500_000_000),'recovered')

    def test_separate_missing_runs_restart_after_valid_new_frame(self):
        g=ResponseGrace();g.missing(1,1_000_000_000);g.ready(2,1_050_000_000)
        self.assertEqual(g.missing(3,1_100_000_000),'hold');self.assertEqual(g.count,1)

    def test_policy_cannot_exceed_proposed_budget(self):
        for kwargs in ({'ticks':0},{'ticks':11},{'ticks':True},{'seconds':.5001},{'seconds':float('nan')},{'max_gap':0}):
            with self.assertRaises(ValueError):ResponseGrace(**kwargs)


if __name__=='__main__':unittest.main()
