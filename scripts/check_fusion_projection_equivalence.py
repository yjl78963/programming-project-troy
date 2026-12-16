#!/usr/bin/env python3
"""Compare all Fusion support results against the pinned pre-optimization function."""
import argparse
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import random
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/pp_tracking/test'))
from test_fusion_distance_core import FusionDistanceTest
from pp_tracking.fusion_distance_core import fuse
from profile_current_fusion import reference_fuse, REFERENCE_COMMIT


def run():
    rng=random.Random(20261118)
    original=reference_fuse()
    fixture=FusionDistanceTest()
    cases=0
    boundaries=(0.,.2,3.,3.000001,-10.,float('inf'),float('nan'),None,True,[1.])
    for index in range(1000):
        points=list(fixture.points)
        for _ in range(rng.randrange(1,35)):
            points.append((rng.uniform(-60.,60.),rng.uniform(-30.,30.),rng.uniform(-3.,6.)))
        points+=points[:rng.randrange(1,4)]
        for value in boundaries:points.append((10.,0.,value))
        rng.shuffle(points)
        camera=replace(fixture.camera,fx=rng.choice((50.,100.,200.)))
        boxes=rng.choice(((),(fixture.box,),(fixture.box,fixture.box),
            (replace(fixture.box,xmin=310.,xmax=330.,ymin=220.,ymax=245.),)))
        policy=replace(fixture.policy,min_range=rng.choice((.5,10.)),
            max_range=rng.choice((10.,50.)),min_height=rng.choice((.2,1.)),
            max_height=rng.choice((1.,3.)),min_depth=rng.choice((.05,10.)))
        ground=replace(fixture.ground,offset=rng.choice((0.,.1,-.1)))
        angle=rng.choice((0.,.1,-.1));c,s=math.cos(angle),math.sin(angle)
        lidar=replace(fixture.lidar,rotation=((c,-s,0.),(s,c,0.),(0.,0.,1.)),
            translation=(rng.choice((0.,.5)),0.,rng.choice((0.,.2))))
        args=dict(detections=boxes,points=points,camera=camera,lidar_to_base=lidar,
            base_to_optical=fixture.optical,ground=ground,policy=policy)
        def outcome(function):
            try:return ('result',function(**args))
            except (ValueError,TypeError,OverflowError) as error:
                return ('error',type(error).__name__,str(error))
        expected=outcome(original);actual=outcome(fuse)
        if actual!=expected:raise AssertionError((index,actual,expected))
        cases+=1
    root=Path(__file__).resolve().parents[1]
    return dict(status='passed',cases=cases,reference_commit=REFERENCE_COMMIT,seed=20261118,
        scope='Support-result equivalence on seeded synthetic geometry, duplicates, exact gates and invalid coordinates',
        source_sha256={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest()
            for p in (Path(__file__).resolve(),root/'src/pp_tracking/pp_tracking/fusion_distance_core.py')})


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    result=run();a.output.write_text(json.dumps(result,indent=2)+'\n')
    print('FUSION_PROJECTION_EQUIVALENCE_PASS',result['cases'])
