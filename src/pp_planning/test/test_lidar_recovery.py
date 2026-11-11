import unittest
import numpy as np
from pp_planning.lidar_occluder_core import LidarOccluders


def rear(start=52.,width=1.2):
    return np.array([(start,y,z) for y in np.linspace(-2.2,-2.2+width,4) for z in (.3,1.8)])


def sparse(gap=2.):
    return np.array([(47.+x,y,z) for x in (0.,gap,2*gap,3*gap)
                     for y in (-2.,-2.2) for z in (.3,1.8)])


class RecoveryTest(unittest.TestCase):
    def setUp(self):self.core=LidarOccluders(recovery=True);self.tick=0
    def step(self,points=None,ego=30.,tick=None):
        self.tick=self.tick+1 if tick is None else tick
        return self.core.update(self.tick,10_000_000_000+self.tick*50_000_000,
            ((0.,0.),(150.,0.)),rear() if points is None else points,ego,0.)
    def confirmed(self,points=None):
        for _ in range(5):r=self.step(points)
        return r
    def test_rear_face_is_provisional_immediately_then_confirmed(self):
        r=self.step();self.assertEqual(len(r['provisional_candidates']),1);c=r['provisional_candidates'][0]
        self.assertFalse(r['candidates'])
        for _ in range(4):r=self.step()
        self.assertEqual(r['candidates'],(c,));self.assertEqual(c.s_end,58.)
    def test_sparse_two_metre_longitudinal_gaps_connect(self):
        r=self.confirmed(sparse());self.assertEqual(len(r['candidates']),1)
    def test_more_than_two_metre_longitudinal_gaps_do_not_connect(self):
        r=self.confirmed(sparse(2.01));self.assertFalse(r['candidates']);self.assertFalse(r['provisional_candidates'])
    def test_lateral_gap_over_half_metre_does_not_connect(self):
        p=np.array([(52.,y,z) for y in (-2.2,-1.59,-.98) for z in (.3,1.8)])
        self.assertFalse(self.confirmed(p)['candidates'])
    def test_narrow_short_person_shape_does_not_pass_rear_rule(self):
        self.assertFalse(self.confirmed(rear(width=.4))['candidates'])
    def test_insufficient_height_and_points_do_not_form_candidate(self):
        p=rear();p[:,2]=.8
        self.assertFalse(self.confirmed(p)['candidates'])
    def test_near_edge_not_variable_far_edge_controls_stationarity(self):
        for length in (2.,3.,4.,5.,6.):
            r=self.step(np.vstack((rear(),rear(52.+length))))
        self.assertTrue(r['candidates']);self.assertEqual(r['candidates'][0].s_start,52.)
    def test_extent_grows_but_does_not_shrink_after_confirmation(self):
        old=self.confirmed()['candidates'][0]
        points=np.vstack((rear(52.),rear(54.),rear(56.),rear(58.),rear(60.)))
        c=self.step(points)['candidates'][0];self.assertEqual(c.obstacle_id,old.obstacle_id)
        self.assertGreaterEqual(c.s_end,60.)
        self.assertEqual(self.step()['candidates'][0].s_end,c.s_end)
    def test_moving_rear_face_is_provisional_not_stationary(self):
        for n in range(8):r=self.step(rear(52.+.15*n))
        self.assertFalse(r['candidates']);self.assertTrue(r['provisional_candidates'])
    def test_missing_tick_restarts_confirmation(self):
        self.step();self.step();r=self.step(tick=4)
        self.assertFalse(r['candidates']);self.assertTrue(r['provisional_candidates'])
    def test_confirmed_identity_retained_after_near_edge_leaves_forward_roi(self):
        old=self.confirmed(sparse())['candidates'][0]
        for ego in (48.,49.,50.,51.,52.,53.,55.):self.assertIn(old,self.step(sparse(),ego=ego)['candidates'])
    def test_default_retains_old_rear_face_rejection(self):
        self.core=LidarOccluders();self.assertFalse(self.confirmed()['candidates'])
    def test_low_moving_returns_do_not_extend_or_reset_parked_vehicle(self):
        van=np.vstack([rear(s) for s in (52.,54.,56.)])
        old=self.confirmed(van)['candidates'][0]
        # Same two-metre graph connection as the recorded child emerging at
        # the far end, but no vehicle-height support at that position.
        for y in (-1.6,-1.3,-1.,-.7):
            child=np.array([(57.8,y+dy,z) for dy in (0.,.2) for z in (.35,1.0)])
            result=self.step(np.vstack((van,child)))
            self.assertEqual(result['candidates'],(old,))
    def test_outer_surface_disappearing_does_not_move_corridor_facing_edge(self):
        old=self.confirmed()['candidates'][0]
        for far in (-2.0,-1.8,-1.6,-1.3):
            points=np.array([(s,y,z) for s in (52.,54.,56.)
                for y in np.linspace(far,-1.,5) for z in (.3,1.8)])
            self.assertIn(old,self.step(points)['candidates'])


if __name__=='__main__':unittest.main()
