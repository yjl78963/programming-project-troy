"""Empty detections must preserve geometry validation and legacy numeric outcomes."""
import ast
from dataclasses import replace
from pathlib import Path
import random
import subprocess
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pp_tracking import fusion_distance_core as core
import test_fusion_distance_core as geometry


REFERENCE = '5a14c2929341990a2ef3e48ac2508d6375c1ef71'


def reference_fuse():
    root = Path(__file__).resolve().parents[3]
    raw = subprocess.check_output(['git','show',REFERENCE+
        ':src/pp_tracking/pp_tracking/fusion_distance_core.py'],cwd=root,text=True)
    tree = ast.parse(raw)
    function = next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='fuse')
    namespace = dict(vars(core))
    exec(compile(ast.Module(body=[function],type_ignores=[]),'<baseline-fuse>','exec'),namespace)
    return namespace['fuse']


class EmptyDetectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.original = staticmethod(reference_fuse())

    def args(self, **changes):
        f=geometry.FusionDistanceTest()
        args=dict(detections=(),points=f.points,camera=f.camera,lidar_to_base=f.lidar,
                  base_to_optical=f.optical,ground=f.ground,policy=f.policy)
        args.update(changes)
        return args

    def compare(self, **changes):
        args=self.args(**changes)
        def outcome(function):
            try:return ('result',function(**args))
            except (TypeError,ValueError,OverflowError) as error:
                return ('error',type(error).__name__,str(error))
        expected=outcome(self.original)
        self.assertEqual(outcome(core.fuse),expected)
        return expected

    def test_received_empty_missing_and_unresolved_stay_distinct(self):
        self.assertEqual(core.fuse(**self.args()),core.Result(True,True,(),'COMPLETE'))
        for name in ('detections','points','camera','lidar_to_base','base_to_optical','ground'):
            with self.subTest(name=name):
                result=core.fuse(**self.args(**{name:None}))
                self.assertFalse(result.valid or result.complete)
                self.compare(**{name:None})
        f=geometry.FusionDistanceTest()
        unresolved=core.fuse(**self.args(detections=(f.box,),points=()))
        self.assertTrue(unresolved.valid)
        self.assertFalse(unresolved.complete)

    def test_empty_boxes_still_validate_camera_tf_ground_policy_and_layout(self):
        f=geometry.FusionDistanceTest()
        changes=[dict(camera=replace(f.camera,fx=0.)),
                 dict(camera=replace(f.camera,distortion=(.1,)*5)),
                 dict(lidar_to_base=replace(f.lidar,target='map')),
                 dict(base_to_optical=replace(f.optical,translation=(float('nan'),0.,0.))),
                 dict(ground=replace(f.ground,normal=(0.,0.,-1.))),
                 dict(policy=replace(f.policy,min_points=0)),
                 dict(points=((1.,2.),)),dict(points=(None,))]
        for change in changes:
            with self.subTest(change=change):
                outcome=self.compare(**change)
                self.assertTrue(outcome[0]=='error' or not outcome[1].valid)

    def test_non_float_and_extreme_numeric_failures_match_baseline(self):
        for points in (((1,2,3),),((True,0.,1.),),((None,0.,1.),),
                       (([1.],0.,1.),),((10**1000,0,1),),
                       ((float('nan'),float('inf'),-float('inf')),),
                       ((1e308,1e308,1e308),)):
            with self.subTest(points=points):self.compare(points=points)
        f=geometry.FusionDistanceTest()
        mount=replace(f.lidar,rotation=((1,0,0),(0,1,0),(0,0,1)),
                      translation=(10**308,0,0))
        result=self.compare(points=((10**308,0,1),),lidar_to_base=mount)
        self.assertEqual(result[:2],('error','OverflowError'))
        self.compare(points=((1e308,0.,1.),),lidar_to_base=mount)

    def test_seeded_float_clouds_with_duplicates_and_sloped_ground_match_baseline(self):
        rng=random.Random(20261127)
        f=geometry.FusionDistanceTest()
        for _ in range(100):
            points=[tuple(rng.uniform(-100.,100.) for _ in range(3)) for _ in range(40)]
            points+=points[:4]+[(float('nan'),0.,1.),(float('inf'),0.,1.)]
            ground=replace(f.ground,offset=rng.choice((0.,.1,-.1)))
            self.compare(points=points,ground=ground,
                         lidar_to_base=replace(f.lidar,translation=(.5,0.,.2)))


if __name__=='__main__':unittest.main()
