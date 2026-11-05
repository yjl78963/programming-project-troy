#!/usr/bin/env python3
"""Synthetic AEB geometry and Supervisor method-selection checks; no ROS or dynamics."""
import argparse
from dataclasses import asdict, replace
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
for name in ('pp_safety','pp_planning'):
    sys.path.insert(0,str(ROOT/'src'/name))
from pp_safety.aeb_core import Person, Policy, evaluate
from pp_planning.supervisor_core import Request, Health, decide


def check(people=(), limit=12.0, **kwargs):
    return evaluate(people, limit, frame_id='base_link', **kwargs)
def person(identifier=1, x=7.3, y=0.0, vx=-5.0, vy=0.0, **kwargs):
    return Person(identifier,x,y,vx,vy,**kwargs)


class AebTests(unittest.TestCase):
    def test_received_empty(self):
        r=check()
        self.assertTrue(r.request_ready and r.inputs_complete)
        self.assertEqual((r.speed,r.emergency,r.min_ttc),(12.0,False,None))
    def test_missing_is_unavailable(self):
        r=check(None)
        self.assertFalse(r.request_ready)
        self.assertIsNone(r.speed)
    def test_one_second_contact(self):
        r=check((person(),))
        self.assertAlmostEqual(r.min_ttc,1.0)
        self.assertEqual((r.speed,r.emergency,r.critical_track_id),(0.0,True,1))
    def test_threshold_inclusive_and_both_sides(self):
        p=Policy()
        for delta,expected in ((-.0001,True),(0.0,True),(.0001,False)):
            x=p.front_offset+p.pedestrian_radius+5*(p.ttc_threshold+delta)
            with self.subTest(delta=delta):
                self.assertEqual(check((person(x=x),),policy=p).emergency,expected)
    def test_far_contact_does_not_preemptively_slow(self):
        r=check((person(x=20.0),))
        self.assertGreater(r.min_ttc,1.5)
        self.assertEqual(r.speed,12.0)
    def test_moving_away(self):
        self.assertIsNone(check((person(x=10.0,vx=2.0),)).min_ttc)
    def test_same_speed_ahead(self):
        r=check((person(x=10.0,vx=0.0),))
        self.assertEqual((r.speed,r.min_ttc),(12.0,None))
    def test_lateral_outside(self):
        self.assertFalse(check((person(y=2.0),)).emergency)
    def test_crossing_inside_collision_window(self):
        self.assertTrue(check((person(x=8.0,y=3.0,vy=-2.0),)).emergency)
    def test_crossing_after_vehicle_passes(self):
        r=check((person(x=8.0,y=10.0,vy=-2.0),))
        self.assertIsNone(r.min_ttc)
    def test_overlap_is_zero(self):
        r=check((person(x=0.0,vx=0.0),))
        self.assertEqual((r.min_ttc,r.speed,r.emergency),(0.0,0.0,True))
    def test_passed_stationary_person(self):
        self.assertIsNone(check((person(x=-5.0),)).min_ttc)
    def test_touching_lateral_boundary(self):
        p=Policy()
        edge=p.ego_half_width+p.pedestrian_radius+p.lateral_margin
        self.assertTrue(check((person(y=edge),),policy=p).emergency)
        self.assertFalse(check((person(y=edge+.001),),policy=p).emergency)
    def test_earliest_person_and_stable_tie(self):
        a,b=person(2,x=8.0),person(1)
        for items in ((a,b),(b,a)):
            self.assertEqual(check(items).critical_track_id,1)
        self.assertEqual(check((person(2),person(1))).critical_track_id,1)
    def test_uncertain_velocity_not_zero(self):
        r=check((person(vx=None),))
        self.assertFalse(r.request_ready)
        self.assertIsNone(r.speed)
    def test_not_observed_or_not_reliable(self):
        for item in (person(observed=False),person(reliable=False)):
            with self.subTest(item=item): self.assertFalse(check((item,)).request_ready)
    def test_known_urgent_person_not_masked(self):
        r=check((person(),person(2,vx=None)))
        self.assertTrue(r.request_ready and r.emergency)
        self.assertFalse(r.inputs_complete)
        self.assertEqual(r.speed,0.0)
        for items in ((person(vx=None),person()),(person(),person(vx=None))):
            with self.subTest(items=items):
                r=check(items)
                self.assertTrue(r.request_ready and r.emergency)
                self.assertFalse(r.inputs_complete)
    def test_nonurgent_with_unknown_cannot_be_clear(self):
        r=check((person(x=20),person(2,vx=None)))
        self.assertFalse(r.request_ready)
    def test_bad_metadata_and_numbers(self):
        invalid=((person(),person()),(replace(person(),track_id=-1),),
                 (person(x=float('nan')),),(person(vy=float('inf')),),(person(x=10**400),),('invalid',))
        for items in invalid:
            # Duplicate known urgent observations can only preserve a brake request.
            with self.subTest(items=items):
                r=check(items)
                self.assertFalse(r.inputs_complete)
                self.assertTrue(not r.request_ready or (r.speed==0.0 and r.emergency))
    def test_frame_limit_and_capacity(self):
        self.assertFalse(evaluate((),12,frame_id='map').request_ready)
        for limit in (-1,float('nan')):
            self.assertFalse(check(limit=limit).request_ready)
        self.assertFalse(check(tuple(person(i) for i in range(65))).request_ready)
    def test_numerical_overflow_not_clear(self):
        self.assertFalse(check((person(x=1e308,vx=-1e-308),)).request_ready)
    def test_invalid_policy(self):
        for p in (Policy(ttc_threshold=0),Policy(ego_half_width=0),Policy(pedestrian_radius=-1),
                  Policy(front_offset=0,rear_offset=0),Policy(ttc_threshold=float('nan'))):
            with self.subTest(policy=p),self.assertRaises(ValueError): check(policy=p)
    def test_zero_limit_stays_zero_without_emergency(self):
        r=check(limit=0.0)
        self.assertEqual((r.speed,r.emergency),(0.0,False))
    def test_supervisor_method_separation(self):
        r=check((person(),))
        requests={'zone':Request(10,12.0),'risk':Request(10,8.0),
                  r.source:Request(10,r.speed,r.emergency)}
        kwargs=dict(timeout=.8,fixed_speed=2.0)
        baseline=decide(10,'aeb',requests,Health(10),.01,**kwargs)
        proposed=decide(10,'proposed',requests,Health(10),.01,**kwargs)
        self.assertEqual((baseline.speed,baseline.emergency,baseline.source),(0.0,True,'aeb_baseline'))
        self.assertEqual((proposed.speed,proposed.emergency),(8.0,False))
    def test_missing_request_uses_supervisor_deadline(self):
        r=check(None)
        self.assertFalse(r.request_ready)
        requests={'zone':Request(10,12.0)}
        kwargs=dict(timeout=.8,fixed_speed=2.0)
        self.assertIsNone(decide(10,'aeb',requests,Health(10),.1,**kwargs))
        stop=decide(10,'aeb',requests,Health(10),.8,**kwargs)
        self.assertEqual((stop.speed,stop.emergency,stop.kind),(0.0,True,'timeout'))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day9')
    args=parser.parse_args()
    args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='aeb_core_',dir=args.output_root))
    result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(AebTests))
    report=dict(status='passed' if result.wasSuccessful() else 'failed',tests_run=result.testsRun,
        failures=len(result.failures),errors=len(result.errors),scope='Synthetic straight constant-relative-motion AEB core',
        actual_braking_performance_verified=False,ros_node_implemented_in_this_stage=False)
    if result.wasSuccessful():
        report['example']=asdict(check((person(),)))
        print('SYNTHETIC_AEB: TTC=1.000s speed=0.000m/s emergency=True',flush=True)
    (out/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print('RESULT_DIR='+str(out),flush=True)
    print('AEB_CORE_CHECK_PASS' if result.wasSuccessful() else 'AEB_CORE_CHECK_FAIL',flush=True)
    return 0 if result.wasSuccessful() else 1


if __name__=='__main__':
    raise SystemExit(main())
