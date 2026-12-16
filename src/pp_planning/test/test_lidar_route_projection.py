"""Route-coordinate contract at internal vertices and route ends."""
import math
import unittest
import numpy as np
from pp_planning.lidar_occluder_core import LidarOccluders, project_points


def scalar_projection(route, point):
    """Independent finite-segment oracle, following bridge.Route.project."""
    offset = 0.
    choices = []
    for index, (a, b) in enumerate(zip(route, route[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        raw = ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/length
        finite = max(0., min(length, raw))
        distance = (point[0]-a[0]-finite*dx/length)**2+(point[1]-a[1]-finite*dy/length)**2
        along = raw if (index == 0 and raw < 0 or index == len(route)-2 and raw > length) else finite
        choices.append((distance, index, offset+along,
                        (-(point[0]-a[0])*dy+(point[1]-a[1])*dx)/length))
        offset += length
    _, _, along, lateral = min(choices)
    return along, lateral


class RouteProjectionTests(unittest.TestCase):
    def test_first_segment_does_not_extend_past_internal_corner(self):
        along, lateral = project_points([(0,0),(10,0),(10,10)], [[11,-1,0]])
        np.testing.assert_array_equal(along, [10.])
        np.testing.assert_array_equal(lateral, [-1.])

    def test_last_segment_does_not_extend_before_internal_corner(self):
        # Before the last segment origin, nearest finite-segment selection applies.
        route = [(0,0),(10,0),(15,5)]
        point = [9.,-2.,0.]
        expected = scalar_projection(route, point)
        actual = project_points(route, [point])
        self.assertAlmostEqual(actual[0][0], expected[0])
        self.assertAlmostEqual(actual[1][0], expected[1])

    def test_extension_before_start_and_after_end_is_preserved(self):
        along, _ = project_points([(0,0),(10,0),(10,10)], [[-3,0,0],[10,13,0]])
        np.testing.assert_array_equal(along, [-3.,23.])

    def test_single_segment_extends_both_ends(self):
        along, _ = project_points([(0,0),(10,0)], [[-3,1,0],[13,-1,0]])
        np.testing.assert_array_equal(along, [-3.,13.])

    def test_random_points_match_finite_segment_oracle(self):
        route = [(0,0),(8,0),(14,6),(14,18),(22,20)]
        points = np.random.default_rng(17).uniform([-5,-5,0],[30,27,2],(300,3))
        actual = np.column_stack(project_points(route, points))
        np.testing.assert_allclose(actual, [scalar_projection(route,p) for p in points], atol=1e-12)

    def test_rotating_and_translating_does_not_change_projection(self):
        route=np.array([(0,0),(10,0),(10,10)], dtype=float)
        points=np.array([[11,-1,0],[-3,0,0],[10,13,0]], dtype=float)
        expected=project_points(route,points)
        angle=.73
        rotation=np.array([[math.cos(angle),-math.sin(angle)],[math.sin(angle),math.cos(angle)]])
        points[:,:2]=points[:,:2]@rotation.T+[25,-7]
        actual=project_points(route@rotation.T+[25,-7],points)
        np.testing.assert_allclose(actual,expected,atol=1e-12)

    def test_obstacle_beyond_route_end_still_blocks_corridor(self):
        model=LidarOccluders()
        points=np.array([(x,y,z) for x in np.arange(104.,110.01,.25)
                         for y in (-1.,-1.2) for z in (.4,2.)])
        for tick in range(1,6):
            result=model.update(tick,100_000_000_000+tick*50_000_000,
                                [(0,0),(100,0)],points,98.,0.)
        self.assertTrue(result['ready'])
        self.assertTrue(any(c.s_start>100. and c.lateral_gap==0. for c in result['candidates']))


if __name__=='__main__':
    unittest.main()
