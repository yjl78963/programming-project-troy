"""S3 motion audit fixtures, independent of ROS and CARLA."""
from copy import deepcopy
import json
import unittest

from analyze_s3_motion import DEFAULT_GATES,audit,compare,normalize


def fixture(modern=True,count=121):
    rows=[]
    for i in range(count):
        r=dict(tick=str(i+1),route_s=str(i),risk_reason='OCCLUSION_CREEP_BOUND',mode_reason='READY')
        if modern:
            r.update(stamp_ns=str(1_000_000_000+i*50_000_000),speed='1.0',accel='-1.5',
                     target_speed='1.0',emergency='False',risk_emergency='False',risk_request_count='1')
        else:
            r.update(ego_speed='1.0',target_v='1.0',target_em='0',risk_em='0',latency_ms='-99')
        rows.append(r)
    return rows


class S3AuditTests(unittest.TestCase):
    def report(self,raw=None,dt=None):
        rows,clock=normalize(fixture() if raw is None else raw,dt)
        return audit(rows,clock)

    def test_measured_gate_time_uses_interpolation(self):
        report=self.report()
        self.assertAlmostEqual(report['stages']['creep']['interpolated_duration_s'],.405)
        self.assertEqual(report['stages']['approach']['max_measured_deceleration_mps2'],1.5)
        self.assertTrue(all(report['checks'].values()))
        self.assertIsNone(report['scenario_passed'])
        self.assertIsNone(report['collision_log_complete'])
        self.assertIsNone(report['route_finished'])
        self.assertIsNone(report['traversal_increase_vs_unoccluded_pct'])

    def test_legacy_time_requires_explicit_dt(self):
        unknown=self.report(fixture(False))
        declared=self.report(fixture(False),.05)
        self.assertEqual(unknown['clock_source'],'time_unavailable')
        self.assertIsNone(unknown['stages']['creep']['interpolated_duration_s'])
        self.assertAlmostEqual(declared['stages']['creep']['interpolated_duration_s'],.405)
        self.assertIsNone(declared['checks']['approach_measured_deceleration_le_3'])
        self.assertIsNone(declared['whole_pipeline_processing_ms'])

    def test_unfinished_segment_never_extrapolated_or_passed(self):
        report=self.report(fixture(count=56))
        self.assertFalse(report['stages']['creep']['gate_interval_complete'])
        self.assertIsNone(report['stages']['creep']['interpolated_duration_s'])
        self.assertIsNone(report['checks']['creep_stop_entries_zero'])

    def test_stop_entry_abrupt_stop_and_deceleration_are_separate(self):
        raw=fixture(False)
        raw[56]['ego_speed']='.9';raw[57]['ego_speed']='.02'
        report=self.report(raw,.05);creep=report['stages']['creep']
        self.assertEqual(creep['stop_entry_ticks'],[58])
        self.assertEqual(creep['abrupt_one_tick_stop_events'][0]['tick'],58)
        self.assertAlmostEqual(creep['max_speed_difference_deceleration_mps2'],17.6)
        self.assertIsNone(creep['max_measured_deceleration_mps2'])
        self.assertFalse(report['checks']['creep_stop_entries_zero'])

    def test_missing_risk_emergency_is_unknown(self):
        raw=fixture();raw[40]['risk_emergency']=''
        report=self.report(raw)
        self.assertIsNone(report['stages']['approach']['envelope_emergency_count'])
        self.assertIsNone(report['checks']['approach_envelope_emergency_zero'])
        self.assertEqual(report['stages']['approach']['risk_emergency_missing_ticks'],[41])

    def test_emergency_without_reason_is_not_claimed_envelope_free(self):
        raw=fixture();raw[40].update(risk_emergency='True',risk_reason='')
        report=self.report(raw)
        self.assertIsNone(report['stages']['approach']['envelope_emergency_count'])
        self.assertIsNone(report['checks']['approach_envelope_emergency_zero'])

    def test_envelope_and_other_emergencies_not_conflated(self):
        raw=fixture()
        raw[40].update(risk_emergency='True',risk_reason='STOPPING_ENVELOPE_EXCEEDED')
        raw[41].update(risk_emergency='True',risk_reason='PEDESTRIAN_YIELD')
        report=self.report(raw)
        self.assertEqual(report['stages']['approach']['envelope_emergency_count'],1)
        self.assertFalse(report['checks']['approach_envelope_emergency_zero'])

    def test_duplicate_risk_requests_not_treated_as_zero_emergency(self):
        raw=fixture();raw[40].update(risk_emergency='False',risk_request_count='2')
        self.assertIsNone(self.report(raw)['checks']['approach_envelope_emergency_zero'])

    def test_tick_duplicates_gaps_time_rewind_and_nonfinite_rejected(self):
        base=fixture()
        for field,value in (('tick','40'),('tick','42'),('stamp_ns','1'),('speed','nan'),('route_s','inf'),
                            ('risk_emergency','maybe')):
            raw=deepcopy(base);raw[40][field]=value
            with self.subTest(field=field,value=value),self.assertRaises(ValueError):
                self.report(raw)

    def test_comparison_is_descriptive_and_requires_same_gates_and_clock(self):
        before=self.report();before['label']='before'
        after=deepcopy(before);after['label']='after'
        result=compare(before,after)
        self.assertFalse(result['same_conditions_verified'])
        self.assertFalse(result['causal_improvement_verified'])
        self.assertEqual(result['deltas']['creep']['interpolated_duration_s'],0.)
        after['clock_source']='declared_tick_period'
        with self.assertRaises(ValueError):
            compare(before,after)

    def test_declared_dt_mismatch_prevents_comparison(self):
        before=self.report(fixture(False),.05)
        after=self.report(fixture(False),.1)
        with self.assertRaises(ValueError):
            compare(before,after)

    def test_invalid_dt_and_negative_stop_policy_rejected(self):
        for dt in (0.,float('nan'),1.):
            with self.subTest(dt=dt),self.assertRaises(ValueError):
                normalize(fixture(False),dt)
        normalized,clock=normalize(fixture())
        with self.assertRaises(ValueError):
            audit(normalized,clock,stop_speed=-1.)


if __name__=='__main__':
    unittest.main(verbosity=2)
