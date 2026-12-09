"""S1 evidence regressions; none constitute CARLA driving validation."""
from copy import deepcopy
import csv
import json
from pathlib import Path
import tempfile
import unittest
from analyze_s1_stop import analyze, audit_capture, prepare
from final_validation_core import sha

SCENARIO=dict(id='S1',zones=[dict(type='SCHOOL_ZONE',s_start=100.,s_end=170.,speed_limit=8.33)])


def raw():
    result=[]
    for i,s in enumerate((99.,100.,120.,150.,170.,190.,202.)):
        publication=dict(event='ZONE_PUBLISHED',zone_source='CURRENT_CALCULATION',
            distance_to_route_end_m=str(215.-s),candidates='[]')
        result.append(dict(tick=str(i+1),stamp_ns=str(100_000_000_000+i*50_000_000),
            route_s=str(s),speed='8.',target_count='1',target_speed='8.33',source='zone',
            zone_request_count='1',zone_target_speed='8.33',zone_reason='lidar:ZONE_LIMIT',
            zone_info_count='1',zone_speed_limit='8.33',zone_candidates_json='[]',
            diagnostic_values_json=json.dumps({'/planning/occluder_status':[dict(values=publication)]})))
    return result


class S1StopTests(unittest.TestCase):
    def test_school_and_reacceleration_are_observed_separately(self):
        rr=raw();rr[-1]['speed']='10.'
        report=analyze(prepare(rr),[],SCENARIO)
        self.assertTrue(report['school']['sampled_speed_limit_respected'])
        self.assertTrue(report['after_school']['acceleration_above_school_limit_observed'])
        self.assertFalse(report['route_finished_observed'])
        self.assertIsNone(report['scenario_passed'])

    def test_blocked_candidate_is_not_proof_of_physical_obstacle(self):
        rr=raw()
        for row in rr[-2:]:
            row.update(zone_reason='LIDAR_CORRIDOR_BLOCKED',zone_target_speed='0.',
                       target_speed='0.',speed='0.05',
                       zone_candidates_json=json.dumps([dict(id=9,s_start=205.,s_end=211.,lateral_gap=0.,cleared=False)]))
        report=analyze(prepare(rr),[],SCENARIO)
        self.assertEqual(report['corridor_blocked'][0]['samples'],2)
        self.assertEqual(report['candidate_ids'],[9])
        self.assertEqual(report['first_low_speed_after_block']['tick'],6)
        self.assertIsNone(report['physical_blockage_confirmed'])
        self.assertIsNone(report['projection_cause_confirmed'])

    def test_missing_or_duplicate_zone_requests_are_not_filled(self):
        rr=raw();rr[-2].update(zone_request_count='0',zone_reason='')
        rr[-1].update(zone_request_count='2',zone_reason='LIDAR_CORRIDOR_BLOCKED')
        report=analyze(prepare(rr),[],SCENARIO)
        self.assertEqual(report['zone_reasons']['MISSING_OR_DUPLICATE_ZONE_REQUEST'],2)
        self.assertFalse(report['corridor_blocked'])

    def test_compute_completion_does_not_replace_publication(self):
        rr=raw()
        values=json.loads(rr[-1]['diagnostic_values_json'])
        values['/planning/occluder_status'].append(dict(values=dict(
            event='COMPUTE_COMPLETED',zone_source='late_different_value')))
        rr[-1]['diagnostic_values_json']=json.dumps(values)
        rows=prepare(rr)
        self.assertEqual(rows[-1]['publication']['zone_source'],'CURRENT_CALCULATION')
        values['/planning/occluder_status'].append(values['/planning/occluder_status'][0])
        rr[-1]['diagnostic_values_json']=json.dumps(values)
        self.assertIsNone(prepare(rr)[-1]['publication'])

    def test_partial_school_coverage_is_unknown_and_overspeed_is_retained(self):
        rr=raw()[:3];rr[-1]['speed']='9.'
        report=analyze(prepare(rr),[],SCENARIO)
        self.assertIsNone(report['school']['sampled_speed_limit_respected'])
        self.assertEqual(report['school']['over_limit_ticks'],[3])
        self.assertIsNone(report['after_school']['acceleration_above_school_limit_observed'])

    def test_sequence_and_nonfinite_guards(self):
        for mutate in (lambda r:r[2].update(tick='1'),
                       lambda r:r[2].update(stamp_ns=r[1]['stamp_ns']),
                       lambda r:r[2].update(speed='nan')):
            rr=raw();mutate(rr)
            with self.assertRaises(ValueError):prepare(rr)

    def test_event_stamp_and_scenario_guards(self):
        rows=prepare(raw())
        with self.assertRaisesRegex(ValueError,'STAMP_MISMATCH'):
            analyze(rows,[dict(tick=1,stamp_ns=1,event='route_finished')],SCENARIO)
        with self.assertRaisesRegex(ValueError,'NOT_S1'):
            analyze(rows,[],dict(SCENARIO,id='S2'))

    def test_capture_binding_rejects_mismatched_run_or_modified_csv(self):
        import yaml
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);evaluation=root/'evaluation';evaluation.mkdir()
            (root/'scenario.yaml').write_text(yaml.safe_dump(SCENARIO))
            manifest=dict(run_id='r',head='fixture',parameters_verified=False,scenario_sha256=sha(root/'scenario.yaml'))
            (root/'capture.json').write_text(json.dumps(manifest))
            with (evaluation/'ticks.csv').open('w') as stream:
                writer=csv.DictWriter(stream,fieldnames=list(raw()[0]));writer.writeheader();writer.writerows(raw())
            (evaluation/'events.json').write_text(json.dumps(dict(events=[])))
            summary=dict(run_id='r',outputs_sha256={name:sha(evaluation/name) for name in ('ticks.csv','events.json')})
            (evaluation/'summary.json').write_text(json.dumps(summary))
            self.assertEqual(audit_capture(root,evaluation)['rows'],7)
            (evaluation/'ticks.csv').write_text('changed')
            with self.assertRaisesRegex(ValueError,'EVALUATION_HASH_MISMATCH'):audit_capture(root,evaluation)
            summary['run_id']='other';(evaluation/'summary.json').write_text(json.dumps(summary))
            with self.assertRaisesRegex(ValueError,'RUN_ID_MISMATCH'):audit_capture(root,evaluation)


if __name__=='__main__':
    unittest.main()
