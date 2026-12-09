"""Batch preparation, source/condition binding, and conservative comparisons."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from final_scenario_review import samples
from run_final_matrix import prepare,load_batch,execute,review_batch,scenes
from compare_final_captures import compare_data
from test_final_scenario_review import raw

def evidence(method,duration_scale=1):
    rows=samples(raw())
    for r in rows:r.update(route_s=r['route_s']*2,stamp_ns=round(r['stamp_ns']*duration_scale))
    scenario=dict(id='S3',zones=[dict(type='SCHOOL_ZONE',s_start=10.,s_end=90.,speed_limit=8.33)])
    manifest=dict(origin='carla',method=method,run_id=method,scenario_sha256='scene',model_sha256='model',
        source_sha256={'source':'same'},capture_settings={'half':False},live_condition_parameters={'conf':.7},parameters_verified=True,status='captured_requires_scenario_review')
    summary=dict(route_finished=True,geometry_metadata=dict(map='Town10',server_version='0.9.15',
        weather={'rain':0.},physics={'mass':1000.},fixed_delta_seconds=.05,ego_type_id='vehicle.fixture'))
    return manifest,summary,scenario,rows,dict(events=[],faults=[])

class MatrixTests(unittest.TestCase):
    def test_all_required_scenes_and_exact_comparison_conditions(self):
        self.assertEqual(len(scenes('smoke')),16)
        with tempfile.TemporaryDirectory() as directory:
            output=Path(directory)/'batch'
            with patch('subprocess.Popen',side_effect=AssertionError('started CARLA')):
                result=prepare(output,'comparison',[1,2],2)
            self.assertEqual(len(result['entries']),192)
            for scene in {r['scenario_sha256'] for r in result['entries']}:
                methods=[r['method'] for r in result['entries'] if r['scenario_sha256']==scene and r['repeat']==1]
                self.assertEqual(methods,['proposed','aeb','fixed_slow'])
            self.assertFalse((output/'captures').exists())
            (output/result['entries'][0]['scenario']).write_text('changed')
            with self.assertRaisesRegex(ValueError,'SCENARIO_CHANGED'):load_batch(output)

    def test_grid_is_explicit_and_entry_speed_not_assumed(self):
        self.assertEqual(len(scenes('grid')),30)
        with tempfile.TemporaryDirectory() as directory:
            result=prepare(Path(directory)/'grid','grid',[1],1)
            self.assertEqual(len(result['entries']),90)
            self.assertTrue(all(r['actual_trigger_speed_mps'] is None and r['preclassified_unavoidable'] is None for r in result['entries']))

    def test_missing_runs_remain_not_run(self):
        with tempfile.TemporaryDirectory() as directory:
            batch=Path(directory)/'batch';prepare(batch,'smoke',[1],1)
            result=review_batch(batch,Path(directory)/'review')
            self.assertEqual(result['complete_record_count'],0)
            self.assertTrue(all(r['status']=='not_run' for r in result['runs']))
            self.assertIsNone(result['scenario_passed'])

    def test_changed_source_cannot_resume_or_start(self):
        with tempfile.TemporaryDirectory() as directory:
            batch=Path(directory)/'batch';prepare(batch,'smoke',[1],1)
            with patch('run_final_matrix.source_hashes',return_value={}):
                with self.assertRaisesRegex(ValueError,'SOURCE_CHANGED'):execute(batch,'/no-carla')

    def test_same_recorded_conditions_enable_S3_comparison(self):
        result=compare_data(evidence('proposed',1.1),evidence('aeb'),evidence('fixed_slow',2.))
        self.assertTrue(result['conditions_comparable'])
        self.assertTrue(result['S3_at_most_20percent'])
        self.assertAlmostEqual(result['school_time_increase_vs_AEB'],.1)

    def test_changed_physics_seed_or_missing_metadata_withholds_ratio(self):
        for mutate in (lambda r:r[1]['geometry_metadata']['physics'].update(mass=1200.),
                       lambda r:r[0].update(scenario_sha256='different_seed'),
                       lambda r:r[1]['geometry_metadata'].pop('weather'),
                       lambda r:r[0]['capture_settings'].update(half=True)):
            proposed=evidence('proposed');mutate(proposed)
            result=compare_data(proposed,evidence('aeb'))
            self.assertFalse(result['conditions_comparable'])
            self.assertIsNone(result['S3_at_most_20percent'])

    def test_unfinished_baseline_never_gets_20percent_pass(self):
        baseline=evidence('aeb');baseline[1]['route_finished']=False
        result=compare_data(evidence('proposed'),baseline)
        self.assertIsNone(result['S3_at_most_20percent'])

    def test_method_labels_and_invalid_plan_rejected(self):
        with self.assertRaisesRegex(ValueError,'METHOD_MISMATCH'):
            compare_data(evidence('aeb'),evidence('proposed'))
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ValueError):prepare(Path(directory)/'batch','smoke',[1,1],1)

if __name__=='__main__':unittest.main()
