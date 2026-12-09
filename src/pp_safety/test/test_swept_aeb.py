import math
import unittest
from pp_safety.aeb_core import Policy
from pp_safety.swept_aeb_core import SweptPerson,evaluate_swept

class SweptAebTests(unittest.TestCase):
    def test_turning_into_stationary_person_brakes(self):
        # Ego circular centre at t=1; no straight-line collision with y~2.
        v,w=8.,.5
        person=SweptPerson(1,v/w*math.sin(w),v/w*(1-math.cos(w)),0.,0.)
        result=evaluate_swept(v,w,[person],8.,Policy())
        self.assertTrue(result.emergency);self.assertEqual(result.critical_track_id,1)

    def test_both_turn_directions_and_moving_people(self):
        for sign in (-1.,1.):
            result=evaluate_swept(8.,sign*.3,[SweptPerson(1,7.,sign*1.,0.,0.)],8.,Policy())
            self.assertTrue(result.emergency)

    def test_clear_horizon_returns_lower_bound_not_exact_future_ttc(self):
        result=evaluate_swept(8.,.2,[SweptPerson(1,30.,20.,0.,0.)],8.,Policy())
        self.assertFalse(result.emergency);self.assertGreater(result.min_ttc,1.5)

    def test_unknown_object_never_enables_free_request(self):
        result=evaluate_swept(4.,.2,[SweptPerson(1,20.,0.,None,None,False)],8.,Policy())
        self.assertFalse(result.request_ready)

    def test_invalid_model_bounds_and_duplicate_ids_rejected(self):
        for rate in (.5001,float('nan')):
            with self.assertRaises(ValueError):evaluate_swept(4.,rate,[],8.,Policy())
        with self.assertRaises(ValueError):
            evaluate_swept(4.,.2,[SweptPerson(1,0.,0.,0.,0.)]*2,8.,Policy())

    def test_interval_inflation_contains_fine_time_collision(self):
        for w in (-.5,.15,.5):
            for t in (.0125,.2375,.9875,1.4875):
                v=8.
                x=v/w*math.sin(w*t);y=v/w*(1-math.cos(w*t))
                self.assertTrue(evaluate_swept(v,w,[SweptPerson(1,x,y,0.,0.)],8.,Policy()).emergency)

if __name__=='__main__':unittest.main()
