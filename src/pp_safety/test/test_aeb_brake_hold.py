import unittest
from pp_safety.aeb_brake_hold import BrakeHold


class BrakeTest(unittest.TestCase):
    def setUp(self):self.hold=BrakeHold();self.tick=0
    def step(self,speed=8.,trigger=False,safe=False,tick=None):
        self.tick=self.tick+1 if tick is None else tick
        return self.hold.step(self.tick,1_000_000_000+self.tick*50_000_000,speed,trigger=trigger,safe=safe)
    def test_ttc_trigger_starts_braking(self):self.assertTrue(self.step(trigger=True).active)
    def test_empty_or_missing_is_not_a_release(self):
        self.step(trigger=True)
        for _ in range(15):self.assertTrue(self.step().active)
    def test_three_safe_frames_required(self):
        self.step(trigger=True)
        for count in (1,2):
            r=self.step(safe=True);self.assertTrue(r.active);self.assertEqual(r.safe_count,count)
        self.assertFalse(self.step(safe=True).active)
    def test_unknown_interrupts_safe_streak(self):
        self.step(trigger=True);self.step(safe=True);self.step(safe=True);self.step()
        self.assertTrue(self.step(safe=True).active);self.assertEqual(self.hold.safe_count,1)
    def test_new_ttc_resets_safe_streak(self):
        self.step(trigger=True);self.step(safe=True);self.step(trigger=True)
        self.assertEqual(self.hold.safe_count,0)
    def test_stopped_threshold_is_strict(self):
        self.step(trigger=True);self.assertTrue(self.step(speed=.1).active)
        self.assertFalse(self.step(speed=.099).active)
    def test_reverse_magnitude_and_nonfinite_speed_cannot_release(self):
        self.step(trigger=True)
        for v in (-.1,-.15,float('nan'),float('inf')):self.assertTrue(self.step(speed=v).active)
    def test_rebound_below_stop_magnitude_releases(self):
        self.step(trigger=True)
        self.assertEqual(self.step(speed=-.052).reason,'STOPPED')
    def test_duplicate_does_not_credit_safe_frames(self):
        self.step(trigger=True);r=self.step(safe=True)
        for _ in range(10):self.assertEqual(self.step(safe=True,tick=2),r)
        self.assertEqual(self.hold.safe_count,1)
    def test_changed_duplicate_does_not_release(self):
        self.step(trigger=True);self.step(safe=True)
        self.assertTrue(self.step(speed=0.,safe=True,tick=2).active)
        self.assertEqual(self.hold.safe_count,0)
    def test_gap_restarts_safe_evidence(self):
        self.step(trigger=True);self.step(safe=True);self.step(safe=True,tick=4)
        self.assertEqual(self.hold.safe_count,1)
    def test_rewind_does_not_clear_braking(self):
        self.step(trigger=True);self.step(safe=True)
        self.assertTrue(self.step(safe=True,tick=1).active)
    def test_braking_can_restart_after_safe_release(self):
        self.step(trigger=True)
        for _ in range(3):self.step(safe=True)
        self.assertTrue(self.step(trigger=True).active)


if __name__=='__main__':unittest.main()
