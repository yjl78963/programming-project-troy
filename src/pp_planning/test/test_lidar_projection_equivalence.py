"""Check bounded batching against the exact pre-batch arithmetic and tie order."""
import unittest
import numpy as np
from pp_planning.lidar_occluder_core import project_points

def reference(route,points):
    route=np.asarray(route,dtype=float);points=np.asarray(points,dtype=float)
    delta=np.diff(route,axis=0);lengths=np.linalg.norm(delta,axis=1)
    best=np.full(len(points),np.inf);along=np.zeros(len(points));lateral=along.copy();offset=0.
    for index,(origin,d,length) in enumerate(zip(route[:-1],delta,lengths)):
        tangent=d/length;dx,dy=points[:,0]-origin[0],points[:,1]-origin[1]
        raw=dx*tangent[0]+dy*tangent[1];clipped=np.clip(raw,0,length)
        distance=(dx-clipped*tangent[0])**2+(dy-clipped*tangent[1])**2
        select=distance<best
        projected=clipped
        if index==0:projected[raw<0]=raw[raw<0]
        if index==len(lengths)-1:projected[raw>length]=raw[raw>length]
        best[select]=distance[select];along[select]=offset+projected[select]
        lateral[select]=(-dx*tangent[1]+dy*tangent[0])[select]
        offset+=length
    return along,lateral

class ProjectionEquivalence(unittest.TestCase):
    def test_exact_random_curves_and_reversals(self):
        rng=np.random.default_rng(317)
        for _ in range(60):
            route=np.cumsum(rng.normal(size=(rng.integers(2,160),2)),axis=0)
            points=rng.uniform(-30,30,(rng.integers(1,120),3))
            for actual,expected in zip(project_points(route,points),reference(route,points)):
                np.testing.assert_array_equal(actual,expected)

    def test_ties_and_both_block_boundaries(self):
        route=np.column_stack((np.arange(0.,301.),np.zeros(301)))
        points=np.array([(x,y,0.) for x in np.linspace(-2,303,4201) for y in (-1.,0.,1.)])
        for actual,expected in zip(project_points(route,points),reference(route,points)):
            np.testing.assert_array_equal(actual,expected)

    def test_empty_and_nonfinite_queries_keep_legacy_results(self):
        route=[(0,0),(10,0),(10,10)]
        self.assertEqual(len(project_points(route,np.empty((0,3)))[0]),0)
        points=np.array([[np.nan,0,0],[0,np.inf,0],[3,1,np.nan]])
        with np.errstate(invalid='ignore'):
            for actual,expected in zip(project_points(route,points),reference(route,points)):
                np.testing.assert_array_equal(actual,expected)


    def test_native_and_fallback_are_identical_for_strided_buffers(self):
        import pp_planning.lidar_occluder_core as core
        native=core._native_projection
        if native is None:self.skipTest('native extension not built')
        route=np.column_stack((np.arange(0.,60.,.5),np.sin(np.arange(0.,60.,.5))))[::2]
        points=np.arange(3000.,dtype=float).reshape(1000,3)[::-3]/20.
        expected=core.project_points(route,points)
        try:
            core._native_projection=None
            actual=core.project_points(route,points)
        finally:core._native_projection=native
        for a,b in zip(actual,expected):np.testing.assert_array_equal(a,b)

    def test_native_rejects_invalid_buffers_and_readonly_outputs(self):
        import pp_planning.lidar_occluder_core as core
        native=core._native_projection
        if native is None:self.skipTest('native extension not built')
        route=np.array([[0.,0.],[10.,0.]])
        points=np.zeros((3,3));tangents=np.array([[1.,0.]]);lengths=np.array([10.])
        readonly=np.zeros(3);readonly.flags.writeable=False
        with self.assertRaises((ValueError,BufferError)):
            native.project(route,points,tangents,lengths,readonly,np.zeros(3))
        with self.assertRaises(ValueError):
            native.project(route,points.astype(np.float32),tangents,lengths,np.zeros(3),np.zeros(3))

if __name__=='__main__':unittest.main()
