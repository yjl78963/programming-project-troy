"""Compare ordered batch geometry and final decisions against the checkpoint."""
import ast
from dataclasses import replace
import math
from pathlib import Path
import random
import subprocess
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pp_tracking import fusion_distance_core as core
import test_fusion_distance_core as geometry

REFERENCE = 'c611edc4a2dc479e865e565b41ca955c14170bdb'


def reference_fuse():
    root = Path(__file__).resolve().parents[3]
    raw = subprocess.check_output(['git', 'show', REFERENCE +
        ':src/pp_tracking/pp_tracking/fusion_distance_core.py'], cwd=root, text=True)
    function = next(n for n in ast.parse(raw).body
                    if isinstance(n, ast.FunctionDef) and n.name == 'fuse')
    namespace = dict(vars(core))
    exec(compile(ast.Module(body=[function], type_ignores=[]), '<checkpoint>', 'exec'), namespace)
    return namespace['fuse']


class BatchProjectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.original = staticmethod(reference_fuse())

    def args(self, **changes):
        f = geometry.FusionDistanceTest()
        args = dict(detections=(f.box,), points=f.points, camera=f.camera,
                    lidar_to_base=f.lidar, base_to_optical=f.optical,
                    ground=f.ground, policy=f.policy)
        args.update(changes)
        return args

    def compare(self, **changes):
        args = self.args(**changes)
        def outcome(fn):
            try:
                result=fn(**args)
                # The checkpoint has no added support-shape diagnostics. Preserve
                # exact equivalence for every pre-existing decision/number.
                result=replace(result,estimates=tuple(replace(e,support_center_base=None,
                    support_extent_base=None) for e in result.estimates))
                return ('result',result)
            except (TypeError, ValueError, OverflowError) as error:
                return ('error', type(error).__name__, str(error))
        expected = outcome(self.original)
        self.assertEqual(outcome(core.fuse), expected)
        return expected

    def test_new_support_center_and_extent_match_scalar_and_batch(self):
        args=self.args()
        batched=core.fuse(**args)
        with patch.object(core,'_can_batch_project',return_value=False):scalar=core.fuse(**args)
        self.assertEqual(batched,scalar)
        estimate=batched.estimates[0]
        self.assertIsNotNone(estimate.support_center_base)
        self.assertEqual(len(estimate.support_extent_base),3)
        self.assertTrue(all(v>=0 for v in estimate.support_extent_base))

    def test_exact_projected_coordinates_and_signed_zero_duplicates(self):
        f = geometry.FusionDistanceTest()
        self.assertTrue(core._can_batch_project(f.points, f.camera, f.lidar,
                                               f.optical, f.ground, f.policy))
        rng = random.Random(20261128)
        for angle in (0., .1, -.7):
            c, s = math.cos(angle), math.sin(angle)
            mount = replace(f.lidar, rotation=((c,-s,0.),(s,c,0.),(0.,0.,1.)),
                            translation=(.5, -.2, .1))
            q = math.sqrt(.5)
            plane = replace(f.ground, normal=(0., q, q), offset=-.1)
            cloud = tuple(tuple(rng.uniform(-30.,30.) for _ in range(3)) for _ in range(2000))
            cloud += ((10., -0., 1.), (10., 0., 1.), (float('nan'),0.,1.), (1e308,1e308,1e308))
            inputs = (cloud, f.camera, mount, f.optical, plane, f.policy)
            scalar = list(core._project_scalar_cloud(*inputs))
            batch = list(core._project_float_cloud(*inputs))
            # float.hex also checks the zero sign and every retained bit.
            def exact(rows):
                return [(u.hex(), v.hex(), d.hex(), tuple(x.hex() for x in p), r.hex())
                        for u,v,d,p,r in rows]
            self.assertEqual(exact(batch), exact(scalar))
            self.compare(points=cloud, lidar_to_base=mount, ground=plane)

    def test_arbitrary_rotations_match_projected_float_bits(self):
        f = geometry.FusionDistanceTest()
        rng = random.Random(20261128)
        for _ in range(1000):
            a, b = (rng.uniform(-math.pi, math.pi) for _ in range(2))
            ca, sa, cb, sb = math.cos(a), math.sin(a), math.cos(b), math.sin(b)
            rotation = ((ca*cb,-sa,ca*sb),(sa*cb,ca,sa*sb),(-sb,0.,cb))
            mount = replace(f.lidar, rotation=rotation,
                            translation=tuple(rng.uniform(-3.,3.) for _ in range(3)))
            optical = replace(f.optical, rotation=rotation,
                              translation=tuple(rng.uniform(-3.,3.) for _ in range(3)))
            cloud = tuple(tuple(rng.uniform(-25.,25.) for _ in range(3)) for _ in range(100))
            inputs = (cloud, f.camera, mount, optical, f.ground, f.policy)
            def exact(rows):
                return [(u.hex(),v.hex(),d.hex(),tuple(q.hex() for q in p),r.hex())
                        for u,v,d,p,r in rows]
            self.assertEqual(exact(core._project_float_cloud(*inputs)),
                             exact(core._project_scalar_cloud(*inputs)))
            self.compare(points=cloud,lidar_to_base=mount,base_to_optical=optical)

    def test_nextafter_range_height_depth_pixel_and_clustering_gates(self):
        f = geometry.FusionDistanceTest()
        neighbors = lambda v: (math.nextafter(v,-math.inf),v,math.nextafter(v,math.inf))
        cloud = list(f.points)
        for z in neighbors(.2) + neighbors(3.):
            cloud.append((10.,0.,z))
        for x in neighbors(.05) + neighbors(10.) + neighbors(10.75):
            cloud.append((x,0.,1.))
        for y in neighbors(1.) + neighbors(-1.):
            cloud.append((10.,y,1.))
        for maximum in neighbors(math.hypot(*f.points[0])):
            self.compare(points=cloud, policy=replace(f.policy,max_range=maximum))
        for boundary in neighbors(310.):
            self.compare(points=cloud, detections=(replace(f.box,xmin=boundary,xmax=330.),))
        self.compare(points=cloud, detections=(f.box,f.box))
        self.compare(points=cloud, policy=replace(f.policy,cluster_gap=.75,max_depth_span=.5))

    def test_numeric_fallback_extremes_and_numpy_unavailable(self):
        f = geometry.FusionDistanceTest()
        for points in ((), ((1,2,3),), ((True,0.,1.),), ((None,0.,1.),),
                       (([1.],0.,1.),), ((10**1000,0,1),),
                       ((float('inf'),0.,1.), (float('nan'),0.,1.)),
                       ((1e308,1e308,1e308),)):
            self.compare(points=points)
        integer_mount = replace(f.lidar, rotation=((1,0,0),(0,1,0),(0,0,1)),
                                translation=(10**308,0,0))
        self.compare(points=((10**308,0,1),), lidar_to_base=integer_mount)
        self.compare(lidar_to_base=replace(f.lidar,translation=(1e308,1e308,1e308)))
        self.compare(camera=replace(f.camera,fx=1e308))
        class CustomTransform(core.Transform):
            def apply(self, point):
                return point[0], point[1], 2.
        self.compare(lidar_to_base=CustomTransform(**vars(f.lidar)))
        with patch.object(core,'np',None):
            self.compare()
        with patch.object(core.sys,'version_info',(3,12)):
            self.compare()

    def test_seeded_results_partial_overlap_and_metadata_rejection(self):
        f = geometry.FusionDistanceTest()
        rng = random.Random(28112026)
        for _ in range(300):
            cloud = list(f.points) + [tuple(rng.uniform(-20.,20.) for _ in range(3))
                                      for _ in range(100)]
            cloud += cloud[:3]
            boxes = rng.choice(((f.box,), (f.box,f.box),
                                (f.box,replace(f.box,xmin=400.,xmax=440.))))
            self.compare(points=cloud,detections=boxes)
        for change in (dict(points=((1.,2.),)), dict(detections=None),
                       dict(camera=replace(f.camera,fx=0.)),
                       dict(ground=replace(f.ground,normal=(0.,0.,-1.))),
                       dict(base_to_optical=replace(f.optical,target='map'))):
            self.compare(**change)


if __name__ == '__main__':
    unittest.main()
