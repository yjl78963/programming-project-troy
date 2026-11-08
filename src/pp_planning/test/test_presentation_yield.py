from dataclasses import replace
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from pp_planning.presentation_yield import TimedObservationYield
from pp_planning.pedestrian_core import Pedestrian
from pp_planning.pedestrian_core import PedestrianPolicy
from pp_planning.risk_core import RiskPolicy


class TimedYieldTests(unittest.TestCase):
    policy=PedestrianPolicy(RiskPolicy(4.,1.,2.,2.,2.,2.,1.),1.,.3,.2,3.,50.,.5,.1,2,1.5,.3)

    def setUp(self):
        self.core=TimedObservationYield(self.policy)
        self.tick=0

    @staticmethod
    def person(identifier=1,lateral=1.,vl=-1.,s=20.,reliable=True):
        return Pedestrian(identifier,s,lateral,0.,vl,reliable,2.,0.)

    def frame(self,people=(),*,stamp=None,ego_s=0.,degraded=False):
        self.tick+=1
        self.core.stamp_ns=100_000_000_000+self.tick*50_000_000 if stamp is None else stamp
        return self.core.evaluate(self.tick,ego_s,0.,8.,people,sensor_degraded=degraded)

    def crossed(self):
        self.frame([self.person()])
        return self.frame([self.person(lateral=-2.,vl=-1.)])

    def test_last_opposite_observation_releases_at_one_sim_second(self):
        self.crossed()
        for _ in range(19):self.assertEqual(self.frame().held_ids,(1,))
        self.assertEqual(self.frame().held_ids,())
        self.assertEqual(self.core.released_ids,(1,))

    def test_visible_clearance_also_requires_one_second(self):
        self.frame([self.person()])
        clear=[self.person(lateral=-2.,vl=-1.)]
        for _ in range(20):self.assertEqual(self.frame(clear).held_ids,(1,))
        self.assertEqual(self.frame(clear).held_ids,())

    def test_same_side_does_not_release(self):
        self.frame([self.person()]);self.frame([self.person(lateral=3.,vl=1.)])
        for _ in range(30):self.assertEqual(self.frame().held_ids,(1,))

    def test_no_observed_crossing_does_not_release(self):
        self.frame([self.person()])
        for _ in range(30):self.assertEqual(self.frame().held_ids,(1,))

    def test_last_seen_behind_releases(self):
        self.frame([self.person(s=10.)])
        for _ in range(20):self.assertEqual(self.frame(ego_s=20.).held_ids,(1,))
        self.assertEqual(self.frame(ego_s=20.).held_ids,())

    def test_one_id_does_not_clear_other_id(self):
        self.frame([self.person(),self.person(2)])
        self.frame([self.person(lateral=-2.,vl=-1.)])
        for _ in range(20):result=self.frame()
        self.assertEqual(result.held_ids,(2,));self.assertEqual(result.v_allowed,0.)

    def test_missing_input_resets_streak(self):
        self.crossed()
        for _ in range(15):self.frame()
        self.frame(None)
        for _ in range(20):self.assertEqual(self.frame().held_ids,(1,))
        self.assertEqual(self.frame().held_ids,())

    def test_degraded_sensor_resets_streak(self):
        self.crossed()
        for _ in range(15):self.frame()
        self.frame(None,degraded=True)
        for _ in range(20):self.assertEqual(self.frame().held_ids,(1,))

    def test_uncertain_observation_invalidates_last_positive_position(self):
        self.crossed();self.frame([self.person(lateral=-2.,vl=-1.,reliable=False)])
        for _ in range(30):self.assertEqual(self.frame().held_ids,(1,))

    def test_clock_pause_and_duplicate_ticks_do_not_accumulate(self):
        self.crossed();stamp=self.core.stamp_ns
        for _ in range(30):self.assertEqual(self.frame(stamp=stamp).held_ids,(1,))
        tick=self.tick
        for _ in range(30):
            self.core.stamp_ns+=50_000_000
            self.assertEqual(self.core.evaluate(tick,0.,0.,8.,()).held_ids,(1,))

    def test_clock_rewind_and_tick_gap_reset_streak(self):
        self.crossed()
        for _ in range(15):self.frame()
        self.tick+=2
        self.frame()
        for _ in range(10):self.assertEqual(self.frame().held_ids,(1,))
        self.frame(stamp=90_000_000_000)
        self.assertEqual(self.core.held.keys(),{1})

    def test_route_change_removes_clearance_evidence(self):
        self.crossed();self.core.invalidate_context()
        for _ in range(30):self.assertEqual(self.frame().held_ids,(1,))

    def test_return_toward_path_cannot_release(self):
        self.crossed();self.frame([self.person(lateral=-2.,vl=1.)])
        for _ in range(30):self.assertEqual(self.frame().held_ids,(1,))

    def test_reentry_after_release_requires_yield_again(self):
        self.crossed()
        for _ in range(20):self.frame()
        result=self.frame([self.person(lateral=0.,vl=0.)])
        self.assertEqual(result.held_ids,(1,))


if __name__=='__main__':unittest.main()
