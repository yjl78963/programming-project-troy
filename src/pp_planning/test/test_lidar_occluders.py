import unittest
import numpy as np
from pp_planning.lidar_occluder_core import LidarOccluders


def vehicle(dx=0.,dy=0.,length=6.,height=2.):
    return np.array([(47.+x+dx,-2.+y+dy,z) for x in np.arange(0,length+.01,.25)
                     for y in (0.,-.2) for z in (.3,height)])


class LidarTest(unittest.TestCase):
    def setUp(self):self.model=LidarOccluders();self.tick=0

    def step(self,points=None,tick=None,route=((0.,0.),(100.,0.)),ego=30.):
        self.tick=self.tick+1 if tick is None else tick
        return self.model.update(self.tick,100_000_000_000+self.tick*50_000_000,
            route,vehicle() if points is None else points,ego,0.)

    def test_five_stationary_frames_match_map_geometry_within_one_metre(self):
        for _ in range(4):self.assertFalse(self.step()['ready'])
        r=self.step();self.assertTrue(r['ready']);c=r['candidates'][0]
        self.assertLessEqual(abs(c.s_start-47.),1.);self.assertLessEqual(abs(c.s_end-53.),1.)
        self.assertLessEqual(abs(c.lateral_gap-1.),1.)

    def test_ground_and_roof_out_of_range_removed(self):
        p=np.vstack((vehicle(),vehicle()+[0,0,4.],vehicle()*[1,1,0]))
        for _ in range(5):r=self.step(p)
        self.assertEqual(len(r['candidates']),1)

    def test_short_person_sized_cluster_is_not_vehicle(self):
        for _ in range(5):r=self.step(vehicle(length=.5))
        self.assertTrue(r['ready']);self.assertFalse(r['candidates'])

    def test_low_cluster_is_not_vehicle(self):
        for _ in range(5):r=self.step(vehicle(height=1.))
        self.assertFalse(r['candidates'])

    def test_motion_over_point_three_is_unconfirmed(self):
        for i in range(8):r=self.step(vehicle(dx=i*.15))
        self.assertFalse(r['ready']);self.assertFalse(r['candidates'])

    def test_duplicate_does_not_count(self):
        self.step()
        with self.assertRaises(ValueError):self.step(tick=1)
        self.assertEqual(self.model.frames,1)

    def test_missing_tick_resets_five_frame_evidence(self):
        self.step();self.step();self.step(tick=4)
        self.assertEqual(self.model.frames,1)

    def test_empty_or_nonfinite_cloud_is_unknown(self):
        for p in (np.empty((0,3)),np.full((3,3),np.nan)):
            with self.assertRaises(ValueError):self.step(p)

    def test_outside_road_band_is_not_candidate(self):
        for _ in range(5):r=self.step(vehicle(dy=-10.))
        self.assertTrue(r['ready']);self.assertFalse(r['candidates'])

    def test_behind_and_beyond_sixty_are_not_candidates(self):
        for _ in range(5):r=self.step(np.vstack((vehicle(dx=-30.),vehicle(dx=60.))))
        self.assertFalse(r['candidates'])

    def test_longitudinal_grid_does_not_connect_separated_cars(self):
        for _ in range(5):r=self.step(np.vstack((vehicle(),vehicle(dx=12.))))
        self.assertEqual(len(r['candidates']),2)

    def test_rotated_route_has_same_candidates(self):
        p=vehicle();p[:,:2]=np.column_stack((-p[:,1],p[:,0]))
        for _ in range(5):r=self.step(p,route=((0.,0.),(0.,100.)))
        self.assertAlmostEqual(r['candidates'][0].s_start,47.)

    def test_bounds_and_identity_stable_to_small_sensor_jitter(self):
        for _ in range(5):r=self.step()
        old=r['candidates'][0]
        for dx in (.02,-.02,.03):self.assertEqual(self.step(vehicle(dx=dx))['candidates'][0],old)

    def test_different_road_width_and_side(self):
        self.model=LidarOccluders(lane_width=4.,left_lanes=1)
        for _ in range(5):r=self.step(vehicle(dy=7.5))
        self.assertEqual(len(r['candidates']),1)

    def test_malformed_route_rejected(self):
        with self.assertRaises(ValueError):self.step(route=((0.,0.),(0.,0.)))

    def test_front_ROI_clipping_does_not_move_stationary_vehicle(self):
        for _ in range(5):r=self.step()
        old=r['candidates'][0]
        for s in (48.,49.,50.,51.,52.,53.,55.):
            self.assertIn(old,self.step(ego=s)['candidates'])
        self.assertFalse(self.step(ego=56.01)['candidates'])


class OffsetGeometryTest(unittest.TestCase):
    def test_gap_tracks_actual_driving_line_not_lane_centre(self):
        outputs=[]
        for offset in (0.,.5,-.5):
            model=LidarOccluders(ego_lateral_offset=offset)
            for tick in range(1,6):
                result=model.update(tick,100_000_000_000+tick*50_000_000,((0.,0.),(100.,0.)),vehicle(),30.,0.)
            outputs.append(result['candidates'][0].lateral_gap)
        self.assertEqual(outputs,[1.,1.5,.5])

if __name__=='__main__':unittest.main()
