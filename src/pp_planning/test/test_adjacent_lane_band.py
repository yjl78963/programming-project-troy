import unittest
import numpy as np
from pp_planning.lidar_occluder_core import LidarOccluders


class AdjacentLaneTests(unittest.TestCase):
    def exercise(self, points, *, enabled=True, motion=0., right=1):
        model=LidarOccluders(left_lanes=0,right_lanes=right,recovery=True,adjacent_lane_band=enabled)
        for tick in range(1,7):
            shifted=points+np.array([motion*tick,0.,0.])
            result=model.update(tick,10**11+tick*50_000_000,((0.,0.),(100.,0.)),shifted,30.,0.)
        return result

    def surface(self,height=2.):
        # Rear surface of a 1.99m wide van in the right adjacent lane.
        return np.array([(52.+dx,y,z) for dx in (0.,.1)
            for y in np.arange(-4.45,-2.5,.2) for z in (.3,height)])

    def test_sensor_rear_surface_survives_adjacent_lane_roi(self):
        self.assertFalse(self.exercise(self.surface(),enabled=False)['candidates'])
        result=self.exercise(self.surface())
        self.assertTrue(result['candidates'])
        self.assertGreater(result['candidates'][0].lateral_gap,0.)

    def test_moving_low_and_pole_sized_objects_still_fail(self):
        self.assertFalse(self.exercise(self.surface(),motion=.2)['candidates'])
        self.assertFalse(self.exercise(self.surface(height=1.))['candidates'])
        pole=np.array([(52.,-3.5,z) for z in np.arange(.3,2.4,.1)])
        self.assertFalse(self.exercise(pole)['candidates'])

    def test_no_right_lane_or_ego_corridor_never_gains_new_band(self):
        self.assertFalse(self.exercise(self.surface(),right=0)['candidates'])
        self.assertFalse(self.exercise(self.surface()+[0.,3.5,0.])['candidates'])
