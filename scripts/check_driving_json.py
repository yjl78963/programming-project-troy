#!/usr/bin/env python3
"""JSON roundtrip, unknown-value preservation and actual CLI checks on synthetic data."""
import argparse
import csv
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/pp_eval'))
from pp_eval import driving_json as io
from check_driving_metrics import fixture, P


def document():
    return dict(schema_version=1, units=dict(io.UNITS), policy=asdict(P),
                runs=[asdict(fixture('proposed',600_000_000)), asdict(fixture()),
                      asdict(fixture('fixed_slow',750_000_000))])


class JsonTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='driving_json_test_')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.path = self.root/'input.json'

    def save(self, data=None):
        self.path.write_text(json.dumps(document() if data is None else data, allow_nan=False), encoding='utf-8')
        return self.path

    def reject(self, data):
        with self.assertRaises(ValueError):
            io.load(self.save(data))

    def test_file_values_and_hash(self):
        path = self.save()
        raw = path.read_bytes()
        out, report = io.write_report(path, self.root/'out')
        self.assertEqual(report['input_sha256'], hashlib.sha256(raw).hexdigest())
        self.assertEqual((out/'input_snapshot.json').read_bytes(), raw)
        self.assertEqual(path.read_bytes(), raw)
        row = next(r for r in report['comparison']['rows'] if r['method']=='aeb')
        self.assertEqual(row['metrics']['traversal_time_s'],2.0)
        self.assertEqual(row['metrics']['processing_p95_ms'],50.0)
        self.assertFalse(report['comparison']['closed_loop_provenance_verified'])
        self.assertIn('| proposed | 예 | 2.400 |',(out/'report.md').read_text())

    def test_units_mismatch(self):
        for field,value in [('speed_mps','km/h'),('processing_ns','ms')]:
            data=document(); data['units'][field]=value
            with self.subTest(field=field): self.reject(data)

    def test_schema_version_is_exact_integer(self):
        for value in (True,1.0,2,'1'):
            data=document(); data['schema_version']=value
            with self.subTest(value=value): self.reject(data)

    def test_missing_required_fields(self):
        for where,key in [('root','units'),('run','completed'),('sample','front_clearance_m')]:
            data=document()
            target={'root':data,'run':data['runs'][0],'sample':data['runs'][0]['samples'][0]}[where]
            del target[key]
            with self.subTest(where=where): self.reject(data)

    def test_unknown_fields_and_provenance_claim(self):
        for where,key in [('root','closed_loop_provenance_verified'),('run','speed'),('sample','speed_kmh')]:
            data=document()
            target={'root':data,'run':data['runs'][0],'sample':data['runs'][0]['samples'][0]}[where]
            target[key]=True
            with self.subTest(where=where): self.reject(data)

    def test_duplicate_keys_at_any_depth(self):
        for raw in ('{"schema_version":1,"schema_version":1}', '{"nested":{"x":1,"x":2}}'):
            self.path.write_text(raw)
            with self.subTest(raw=raw),self.assertRaisesRegex(ValueError,'DUPLICATE_JSON_KEY'):
                io.load(self.path)

    def test_nonfinite_literals_and_overflow(self):
        for value in ('NaN','Infinity','-Infinity','1e999'):
            self.path.write_text('{"value":'+value+'}')
            with self.subTest(value=value),self.assertRaisesRegex(ValueError,'NONFINITE_JSON'):
                io.load(self.path)

    def test_null_values_survive_json_and_csv(self):
        data=document(); run=data['runs'][1]
        run.update(collisions=None,collision_log_complete=False,completed=False)
        run['samples'][3].update(front_clearance_m=None,processing_ns=None)
        out, report=io.write_report(self.save(data),self.root/'out')
        row=report['comparison']['rows'][1]
        for key in ('traversal_time_s','collision_event_count','sampled_stop_clearance_m','processing_p95_ms'):
            self.assertIsNone(row['metrics'][key])
        with (out/'metrics.csv').open() as stream:
            saved=list(csv.DictReader(stream))[1]
        self.assertEqual(saved['collision_event_count'],'')
        self.assertEqual(saved['traversal_increase_vs_aeb_pct'],'')
        self.assertIn('미확인',(out/'report.md').read_text())

    def test_complete_empty_log_is_zero(self):
        report,_=io.load(self.save())
        self.assertEqual(report['rows'][1]['metrics']['collision_event_count'],0)
        self.assertFalse(report['rows'][1]['metrics']['collision_observed'])

    def test_invalid_collision_declarations(self):
        for events in (None,[dict(event_id='a',stamp_ns=1_000_000_000_000)]*2):
            data=document(); data['runs'][0]['collisions']=events
            with self.subTest(events=events): self.reject(data)

    def test_conditions_and_method_set(self):
        for field,value in [('condition_id','other'),('method','aeb'),('run_id','synthetic_aeb')]:
            data=document(); data['runs'][0][field]=value
            with self.subTest(field=field): self.reject(data)
        data=document(); data['runs'].pop(); self.reject(data)

    def test_no_numeric_or_boolean_coercion(self):
        for where,key,value in [('sample','tick','1'),('sample','speed_mps',True),('run','completed','true')]:
            data=document(); run=data['runs'][0]
            (run if where=='run' else run['samples'][0])[key]=value
            with self.subTest(key=key): self.reject(data)

    def test_tick_and_time_integrity(self):
        for key,value in [('tick',1),('stamp_ns',1_000_000_000_000)]:
            data=document(); data['runs'][0]['samples'][1][key]=value
            with self.subTest(key=key): self.reject(data)

    def test_bom_preserves_exact_input_hash(self):
        path=self.save(); raw=b'\xef\xbb\xbf'+path.read_bytes(); path.write_bytes(raw)
        out,report=io.write_report(path,self.root/'out')
        self.assertEqual((out/'input_snapshot.json').read_bytes(),raw)
        self.assertEqual(report['input_sha256'],hashlib.sha256(raw).hexdigest())

    def test_malformed_encoding_and_size(self):
        for raw in (b'\xff',b'{ broken'):
            self.path.write_bytes(raw)
            with self.subTest(raw=raw),self.assertRaises(ValueError): io.load(self.path)
        self.save()
        with patch.object(io,'MAX_BYTES',4),self.assertRaisesRegex(ValueError,'INPUT_EXCEEDS'):
            io.load(self.path)

    def test_unique_outputs_and_source_hashes(self):
        path=self.save()
        first,report=io.write_report(path,self.root/'out')
        original=(first/'summary.json').read_bytes()
        second,_=io.write_report(path,self.root/'out')
        self.assertNotEqual(first,second)
        self.assertEqual((first/'summary.json').read_bytes(),original)
        for name,digest in report['source_sha256'].items():
            self.assertEqual(digest,hashlib.sha256((ROOT/'src/pp_eval/pp_eval'/name).read_bytes()).hexdigest())

    def test_external_origin_does_not_verify_provenance(self):
        data=document()
        for run in data['runs']: run['origin']='carla'
        report,_=io.load(self.save(data))
        self.assertEqual(report['scope'],'declared_run_metrics_only')
        self.assertFalse(report['closed_loop_provenance_verified'])

    def test_actual_cli_success_and_rejection(self):
        path=self.save(); raw=path.read_bytes()
        command=[sys.executable,str(ROOT/'scripts/evaluate_driving_json.py'),'--input',str(path)]
        result=subprocess.run(command+['--output-root',str(self.root/'valid')],text=True,capture_output=True)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        self.assertIn('DRIVING_JSON_EVALUATION_COMPLETE',result.stdout)
        out=next((self.root/'valid').glob('driving_report_*'))
        self.assertEqual({p.name for p in out.iterdir()},
                         {'summary.json','metrics.csv','report.md','input_snapshot.json'})
        self.assertEqual(path.read_bytes(),raw)
        self.path.write_text('{"duplicate":1,"duplicate":2}')
        result=subprocess.run(command+['--output-root',str(self.root/'invalid')],text=True,capture_output=True)
        self.assertEqual(result.returncode,2)
        self.assertIn('DRIVING_JSON_EVALUATION_ERROR',result.stdout)
        self.assertNotIn('DRIVING_JSON_EVALUATION_COMPLETE',result.stdout)
        self.assertFalse((self.root/'invalid').exists())


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day9')
    args=parser.parse_args(); args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='driving_json_',dir=args.output_root))
    result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(JsonTests))
    report=dict(status='failed',tests_run=result.testsRun,failures=len(result.failures),errors=len(result.errors),
                scope='synthetic JSON file and CLI checks; no algorithm or vehicle execution')
    if result.wasSuccessful():
        path=out/'example_input.json'
        path.write_text(json.dumps(document(),ensure_ascii=False,indent=2,allow_nan=False)+'\n')
        command=[sys.executable,str(ROOT/'scripts/evaluate_driving_json.py'),'--input',str(path),
                 '--output-root',str(out/'evaluations')]
        completed=subprocess.run(command,text=True,capture_output=True)
        print(completed.stdout,end='',flush=True)
        if completed.stderr: print(completed.stderr,file=sys.stderr,end='',flush=True)
        report.update(status='passed' if completed.returncode==0 else 'failed',cli_exit_code=completed.returncode)
        print('INPUT_JSON='+str(path),flush=True)
    (out/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print('RESULT_DIR='+str(out),flush=True)
    print('DRIVING_JSON_CHECK_PASS' if report['status']=='passed' else 'DRIVING_JSON_CHECK_FAIL',flush=True)
    return 0 if report['status']=='passed' else 1


if __name__=='__main__':
    raise SystemExit(main())
