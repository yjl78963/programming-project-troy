#!/usr/bin/env python3
"""Hand-calculated run-metric fixtures. Does not execute the three algorithms."""
import argparse
import csv
from dataclasses import replace
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/pp_eval'))
from pp_eval.driving_metrics_core import Collision, Policy, Run, Sample, compare, evaluate

P = Policy(max_sample_gap_s=1.0)
T = 1_000_000_000_000


def fixture(method='aeb', period_ns=500_000_000):
    speeds = (4.0, 2.0, 0.0, 0.0, 0.0)
    samples = tuple(Sample(i+1, T+i*period_ns, speed,
                    -2/(period_ns/1e9) if i < 2 else 0.0,
                    (3.0, 2.5, 2.0)[i-2] if i >= 2 else None, (i+1)*10_000_000)
                    for i, speed in enumerate(speeds))
    return Run('synthetic_'+method, method, 'synthetic_stop', 'fixture_conditions_v1', 7,
               'synthetic', 'gate_start', 'gate_finish', samples,
               completed=True, collisions=(), collision_log_complete=True)


def change_sample(run, index, **kwargs):
    samples = list(run.samples)
    samples[index] = replace(samples[index], **kwargs)
    return replace(run, samples=tuple(samples))


class DrivingMetricTests(unittest.TestCase):
    def test_hand_calculated_values(self):
        m = evaluate(fixture(), P)['metrics']
        self.assertEqual(m, dict(recorded_duration_s=2.0, traversal_time_s=2.0,
            collision_event_count=0, collision_observed=False, sampled_stop_clearance_m=2.0,
            sampled_max_decel_mps2=4.0, sampled_max_abs_jerk_mps3=8.0,
            processing_mean_ms=30.0, processing_p95_ms=50.0))
    def test_three_method_time_arithmetic(self):
        r = compare([fixture('proposed',600_000_000), fixture(), fixture('fixed_slow',750_000_000)], P)
        self.assertEqual(r['scope'], 'synthetic_arithmetic_only')
        self.assertFalse(r['closed_loop_provenance_verified'])
        for row, expected in zip(r['rows'], (20.0,0.0,50.0)):
            self.assertAlmostEqual(row['traversal_increase_vs_aeb_pct'],expected)
    def test_unfinished_is_not_fast_completion(self):
        r = replace(fixture(), completed=False)
        self.assertIsNone(evaluate(r,P)['metrics']['traversal_time_s'])
        result = compare([fixture('proposed'),r,fixture('fixed_slow')],P)
        self.assertTrue(all(row['traversal_increase_vs_aeb_pct'] is None for row in result['rows']))
    def test_missing_collision_log_is_unknown(self):
        r = evaluate(replace(fixture(),collisions=None,collision_log_complete=False),P)
        self.assertIsNone(r['metrics']['collision_event_count'])
        self.assertIsNone(r['metrics']['collision_observed'])
    def test_empty_partial_collision_log_is_unknown(self):
        m = evaluate(replace(fixture(),collision_log_complete=False),P)['metrics']
        self.assertIsNone(m['collision_event_count'])
        self.assertIsNone(m['collision_observed'])
    def test_collision_positive_survives_partial_log(self):
        run=replace(fixture(),collisions=(Collision('event1',T+1_000_000_000),),collision_log_complete=False)
        m=evaluate(run,P)['metrics']
        self.assertTrue(m['collision_observed'])
        self.assertIsNone(m['collision_event_count'])
    def test_collision_count_and_validation(self):
        run=replace(fixture(),collisions=(Collision('a',T),Collision('b',T)))
        self.assertEqual(evaluate(run,P)['metrics']['collision_event_count'],2)
        for events in ((Collision('a',T),Collision('a',T)),(Collision('x',T-1),)):
            with self.subTest(events=events),self.assertRaises(ValueError):
                evaluate(replace(run,collisions=events),P)
        with self.assertRaises(ValueError):
            evaluate(replace(run,collisions=None),P)
    def test_stop_hold_not_one_slow_sample(self):
        run=fixture()
        for i in (2,4):
            run=change_sample(run,i,speed_mps=1.0)
        self.assertIsNone(evaluate(run,P)['metrics']['sampled_stop_clearance_m'])
    def test_missing_stop_clearance_blocks_minimum(self):
        r=evaluate(change_sample(fixture(),3,front_clearance_m=None),P)
        self.assertIsNone(r['metrics']['sampled_stop_clearance_m'])
        self.assertEqual(r['coverage']['missing_stop_clearance_samples'],1)
    def test_signed_clearance_not_clamped_safe(self):
        self.assertEqual(evaluate(change_sample(fixture(),4,front_clearance_m=-.2),P)
                         ['metrics']['sampled_stop_clearance_m'],-.2)
    def test_partial_processing_blocks_mean_and_percentile(self):
        r=evaluate(change_sample(fixture(),0,processing_ns=None),P)
        self.assertIsNone(r['metrics']['processing_mean_ms'])
        self.assertIsNone(r['metrics']['processing_p95_ms'])
        self.assertEqual(r['coverage']['missing_processing_samples'],1)
    def test_p95_nearest_rank_and_large_epoch(self):
        base=fixture()
        samples=tuple(Sample(i,10**21+i*50_000_000,1.0,0.0,processing_ns=i*1_000_000)
                      for i in range(1,21))
        m=evaluate(replace(base,samples=samples),P)['metrics']
        self.assertEqual(m['processing_p95_ms'],19.0)
        self.assertAlmostEqual(m['traversal_time_s'],.95)
    def test_time_rewind_duplicate_tick_and_gap_rejected(self):
        for run in (change_sample(fixture(),1,stamp_ns=T),change_sample(fixture(),1,tick=1),
                    change_sample(fixture(),1,tick=3)):
            with self.subTest(run=run),self.assertRaises(ValueError): evaluate(run,P)
        with self.assertRaises(ValueError): evaluate(fixture())
    def test_conditions_and_reused_run_id_rejected(self):
        runs=[fixture('proposed'),fixture(),fixture('fixed_slow')]
        for field,value in [('scenario_id','other'),('condition_id','other'),('seed',8),
                            ('origin','carla'),('start_gate','other'),('finish_gate','other'),
                            ('run_id',runs[0].run_id),('method','proposed')]:
            with self.subTest(field=field),self.assertRaises(ValueError):
                compare([runs[0],runs[1],replace(runs[2],**{field:value})],P)
        with self.assertRaises(ValueError): compare(runs[:2],P)
    def test_invalid_values_rejected(self):
        for fields in ({'speed_mps':float('nan')},{'speed_mps':-1},{'speed_mps':True},
                       {'accel_mps2':float('inf')},{'front_clearance_m':float('nan')},
                       {'processing_ns':-1},{'processing_ns':1.0},{'processing_ns':10**400}):
            with self.subTest(fields=fields),self.assertRaises(ValueError):
                evaluate(change_sample(fixture(),0,**fields),P)
        for fields in ({'seed':True},{'completed':1},{'origin':'unknown'},{'condition_id':''}):
            with self.subTest(fields=fields),self.assertRaises(ValueError):
                evaluate(replace(fixture(),**fields),P)
    def test_numeric_overflow_rejected(self):
        for value in (1e308,10**308):
            run=change_sample(change_sample(fixture(),0,accel_mps2=-value),1,accel_mps2=value)
            with self.subTest(value=value),self.assertRaises(ValueError): evaluate(run,P)
    def test_hold_boundary_and_short_hold(self):
        run=change_sample(fixture(),4,speed_mps=1.0)
        self.assertEqual(evaluate(run,P)['metrics']['sampled_stop_clearance_m'],2.5)
        self.assertIsNone(evaluate(run,replace(P,stop_hold_s=.5001))['metrics']['sampled_stop_clearance_m'])
        run=change_sample(change_sample(fixture(),2,speed_mps=1.0),4,speed_mps=1.0)
        self.assertIsNone(evaluate(run,replace(P,stop_hold_s=1e-15))['metrics']['sampled_stop_clearance_m'])
    def test_invalid_policy_rejected(self):
        for p in (Policy(stop_hold_s=0),Policy(max_sample_gap_s=0),Policy(v_stop_mps=-1),
                  Policy(max_sample_gap_s=float('inf')),Policy(max_sample_gap_s=1e308)):
            with self.subTest(policy=p),self.assertRaises(ValueError): evaluate(fixture(),p)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day9')
    args=parser.parse_args()
    args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='driving_metrics_',dir=args.output_root))
    result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(DrivingMetricTests))
    report=dict(status='passed' if result.wasSuccessful() else 'failed',tests_run=result.testsRun,
                failures=len(result.failures),errors=len(result.errors),
                scope='hand-calculated synthetic numbers; algorithms were NOT executed',
                actual_driving_performance_evaluated=False)
    if result.wasSuccessful():
        demo=compare([fixture('proposed',600_000_000),fixture(),fixture('fixed_slow',750_000_000)],P)
        report['example']=demo
        with (out/'metrics.csv').open('w',newline='') as stream:
            keys=['run_id','method','origin','scenario_id','condition_id','seed','completed','scope']
            keys+=list(demo['rows'][0]['metrics'])+['traversal_increase_vs_aeb_pct']
            writer=csv.DictWriter(stream,fieldnames=keys)
            writer.writeheader()
            for row in demo['rows']:
                writer.writerow(dict(run_id=row['run_id'],method=row['method'],origin=row['origin'],
                                     scenario_id=demo['scenario_id'],condition_id=demo['condition_id'],
                                     seed=demo['seed'],completed=row['completed'],scope=demo['scope'],**row['metrics'],
                                     traversal_increase_vs_aeb_pct=row['traversal_increase_vs_aeb_pct']))
        print('SYNTHETIC_METRICS: AEB duration=2.000s clearance=2.000m mean=30.000ms p95=50.000ms',flush=True)
        print('SYNTHETIC_TIME_ARITHMETIC: proposed=+20.000% fixed_slow=+50.000%; NOT algorithm results',flush=True)
    (out/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print('RESULT_DIR='+str(out),flush=True)
    print('DRIVING_METRICS_CORE_CHECK_PASS' if result.wasSuccessful() else 'DRIVING_METRICS_CORE_CHECK_FAIL',flush=True)
    return 0 if result.wasSuccessful() else 1


if __name__=='__main__':
    raise SystemExit(main())
