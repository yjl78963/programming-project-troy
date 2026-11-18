import unittest
from pp_planning.response_grace import ResponseGrace


class RecoveryBudget(unittest.TestCase):
    def test_five_healthy_frames_reset_cumulative_missing_budget(self):
        g=ResponseGrace(recovery_ticks=5);g.missing(1,1_000_000_000)
        for tick in range(2,6):
            self.assertEqual(g.ready(tick,1_000_000_000+(tick-1)*50_000_000),'recovering')
            self.assertEqual(g.count,1)
        self.assertEqual(g.ready(6,1_250_000_000),'recovered');self.assertEqual(g.count,0)
        self.assertEqual(g.missing(7,1_300_000_000),'hold');self.assertEqual(g.count,1)

    def test_repeated_short_losses_eventually_expire(self):
        g=ResponseGrace(recovery_ticks=5)
        for n in range(10):
            tick=2*n+1
            self.assertEqual(g.missing(tick,1_000_000_000+(tick-1)*50_000_000),'hold')
            self.assertEqual(g.ready(tick+1,1_000_000_000+tick*50_000_000),'recovering')
        self.assertEqual(g.missing(21,2_000_000_000),'expired')
        self.assertEqual(g.ready(22,2_050_000_000),'expired')

    def test_duplicate_and_late_same_tick_cannot_complete_recovery(self):
        g=ResponseGrace(recovery_ticks=5);g.missing(1,1_000_000_000);g.ready(2,1_050_000_000)
        for _ in range(10):g.ready(2,1_050_000_000)
        self.assertEqual((g.count,g.healthy_count),(1,1))
        self.assertEqual(g.ready(1,1_000_000_000),'invalid')

    def test_new_loss_breaks_healthy_streak(self):
        g=ResponseGrace(recovery_ticks=5);g.missing(1,1_000_000_000)
        for tick in range(2,6):g.ready(tick,1_000_000_000+(tick-1)*50_000_000)
        self.assertEqual(g.missing(6,1_250_000_000),'hold')
        self.assertEqual((g.count,g.healthy_count),(2,0))

    def test_burst_time_limit_and_healthy_probation_are_distinct(self):
        g=ResponseGrace(recovery_ticks=5)
        for tick in range(1,11):g.missing(tick,1_000_000_000+(tick-1)*50_000_000)
        for tick in range(11,15):self.assertEqual(g.ready(tick,1_000_000_000+(tick-1)*50_000_000),'recovering')
        self.assertEqual(g.ready(15,1_700_000_000),'recovered')
        g.reset();g.missing(1,1_000_000_000)
        g.missing(2,1_250_000_000)
        self.assertEqual(g.missing(3,1_500_000_000),'expired')

    def test_recovery_rejects_tick_stamp_and_time_gaps(self):
        for tick,stamp in ((4,1_150_000_000),(3,1_050_000_000),(3,1_400_000_000)):
            g=ResponseGrace(recovery_ticks=5);g.missing(1,1_000_000_000);g.ready(2,1_050_000_000)
            self.assertEqual(g.ready(tick,stamp),'invalid')

    def test_policy_and_reset(self):
        for value in (0,6,True,1.5):
            with self.assertRaises(ValueError):ResponseGrace(recovery_ticks=value)
        g=ResponseGrace(recovery_ticks=5);g.missing(1,1_000_000_000);g.ready(2,1_050_000_000);g.reset()
        self.assertEqual((g.count,g.healthy_count,g.first_ns,g.last_key),(0,0,None,None))


if __name__=='__main__':unittest.main()
