import unittest
import numpy as np
from pp_planning.lidar_occluder_core import exclude_ego_body,LidarOccluders


class MaskTest(unittest.TestCase):
    def test_inclusive_body_bounds_removed_and_outside_kept(self):
        points=np.array([(-2.6,-1.2,.3),(2.6,1.2,2.5),(2.6001,0.,1.),(0.,1.2001,1.)])
        remaining,count=exclude_ego_body(points)
        self.assertEqual(count,2);self.assertEqual(len(remaining),2)
    def test_all_heights_inside_body_are_removed(self):
        points=np.array([(1.,0.,-2.),(1.,0.,10.)]);remaining,count=exclude_ego_body(points)
        self.assertEqual(count,2);self.assertEqual(remaining.shape,(0,3))
    def test_nonfinite_points_are_not_misclassified_as_valid_self_cloud(self):
        points=np.array([(1.,0.,float('nan'))]);remaining,count=exclude_ego_body(points)
        self.assertEqual(count,0);self.assertEqual(len(remaining),1)
    def test_body_only_valid_cloud_can_produce_known_empty_roi(self):
        points,count=exclude_ego_body(np.array([(1.,0.,1.)]));self.assertEqual(count,1)
        core=LidarOccluders(recovery=True)
        r=core.update(1,1_000_000_000,((0.,0.),(100.,0.)),points,30.,0.,filtered_empty=True)
        self.assertFalse(r['candidates']);self.assertFalse(r['provisional_candidates'])
    def test_raw_empty_cloud_stays_invalid(self):
        with self.assertRaises(ValueError):LidarOccluders().update(1,1,((0.,0.),(100.,0.)),np.empty((0,3)),30.,0.)
    def test_close_van_survives_mask_while_ego_points_are_removed(self):
        core=LidarOccluders(recovery=True)
        van=np.array([(s,y,z) for s in np.arange(52.,58.01,.25) for y in (-1.28,-1.7,-2.1) for z in (.3,1.8)])
        body=np.array([(x,y,z) for x in np.arange(.1,2.51,.2) for y in (-1.,0.,1.) for z in (.3,1.8)])
        for tick,ego_s in enumerate((30.,30.,30.,30.,30.,50.,51.,52.,52.74,53.5),1):
            base_van=van-np.array([ego_s,0.,0.]);points,count=exclude_ego_body(np.vstack((base_van,body)))
            r=core.update(tick,1_000_000_000+tick*50_000_000,((0.,0.),(100.,0.)),points+[ego_s,0.,0.],ego_s,0.)
            self.assertEqual(count,len(body));c=(*r['candidates'],*r['provisional_candidates'])[0]
            self.assertGreater(c.lateral_gap,.2);self.assertLess(c.lateral_gap,.5)
            self.assertEqual(c.s_start,52.);self.assertEqual(c.s_end,58.)


if __name__=='__main__':unittest.main()
