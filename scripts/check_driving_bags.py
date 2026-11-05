#!/usr/bin/env python3
"""Construct sqlite3 bags, convert and evaluate them; no CARLA/algorithm execution."""
import argparse
from copy import deepcopy
from dataclasses import asdict
import gc
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/pp_eval'))
from pp_eval import driving_bag as bagio
from pp_eval import driving_metrics_core as core
from pp_msgs.msg import EgoState, SimEvent
from rosgraph_msgs.msg import Clock
from rclpy.serialization import serialize_message
import rosbag2_py
import yaml

P=core.Policy()
T=1_000_000_000_000


def metadata(method='aeb',complete=False):
    return dict(run_id='synthetic_'+method,method=method,scenario_id='synthetic_stop',
                condition_id='fixture_conditions_v2',seed=7,origin='synthetic',
                start_gate='scenario_start',finish_gate='route_finished',collision_log_complete=complete)


def write_bag(path,*,period=50_000_000,sample_count=21,omit=(),finished=True,collision=False,
              duplicate=None,mutate=None,orphan=False,wrong_type=False):
    writer=rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('',''))
    for topic,name in bagio.TYPES.items():
        if (topic,None) not in omit:
            if wrong_type and topic==bagio.EGO: name='rosgraph_msgs/msg/Clock'
            writer.create_topic(rosbag2_py.TopicMetadata(name=topic,type=name,serialization_format='cdr'))
    for index in range(sample_count):
        tick=index+1; ns=T+index*period
        ego=EgoState(tick=tick,speed=max(0.0,2.0-.2*index),
                     accel=-.2/(period/1e9) if index<10 else 0.0)
        ego.header.frame_id='map'
        ego.header.stamp.sec,ego.header.stamp.nanosec=divmod(ns,1_000_000_000)
        ego.pose.orientation.w=1.0
        rows=[(bagio.CLOCK,Clock(clock=deepcopy(ego.header.stamp))),(bagio.EGO,ego)]
        names=(['scenario_start'] if tick==1 else [])+(['route_finished'] if tick==sample_count and finished else [])
        if collision and tick==12: names.append('collision')
        for name in names:
            rows.append((bagio.EVENTS,SimEvent(header=deepcopy(ego.header),tick=tick,event=name,
                                              actor_id=9 if name=='collision' else 0,value=1.0)))
        for topic,message in rows:
            if (topic,None) in omit or (topic,tick) in omit: continue
            if mutate: mutate(topic,message,tick)
            raw=serialize_message(message)
            writer.write(topic,raw,ns+5_000_000_000_000)
            if duplicate==topic and tick==(12 if topic==bagio.EGO or collision else 1):
                writer.write(topic,raw,ns+5_000_000_000_001)
    if orphan:
        event=SimEvent(header=deepcopy(ego.header),tick=99,event='collision',actor_id=9,value=1.0)
        writer.write(bagio.EVENTS,serialize_message(event),T+99*period+5_000_000_000_000)
    del writer
    gc.collect()


class BagTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(prefix='driving_bag_test_')
        self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)

    def bag(self,name='run',**kwargs):
        path=self.root/name; write_bag(path,**kwargs); return path

    def test_stamp_time_not_record_receipt_time(self):
        path=self.bag()
        before={p.name:bagio.sha(p) for p in path.iterdir() if p.is_file()}
        run,evidence=bagio.read_run(path,metadata(),P)
        m=core.evaluate(run,P)['metrics']
        self.assertEqual(m['traversal_time_s'],1.0)
        self.assertEqual(evidence['selected_topic_counts'],{bagio.EGO:21,bagio.CLOCK:21,bagio.EVENTS:2})
        self.assertEqual(before,{p.name:bagio.sha(p) for p in path.iterdir() if p.is_file()})
        self.assertEqual(evidence['file_sha256'],before)

    def test_unprovided_metrics_are_unknown(self):
        run,_=bagio.read_run(self.bag(),metadata(),P)
        m=core.evaluate(run,P)['metrics']
        for name in ('sampled_stop_clearance_m','processing_mean_ms','processing_p95_ms','collision_event_count'):
            self.assertIsNone(m[name])
        self.assertTrue(all(s.front_clearance_m is None and s.processing_ns is None for s in run.samples))

    def test_collision_completeness_and_positive_record(self):
        path=self.bag()
        run,_=bagio.read_run(path,metadata(complete=True),P)
        self.assertEqual(core.evaluate(run,P)['metrics']['collision_event_count'],0)
        run,_=bagio.read_run(self.bag('collision',collision=True),metadata(),P)
        self.assertTrue(core.evaluate(run,P)['metrics']['collision_observed'])
        self.assertIsNone(core.evaluate(run,P)['metrics']['collision_event_count'])

    def test_no_finish_is_not_completion(self):
        run,_=bagio.read_run(self.bag(finished=False),metadata(),P)
        self.assertFalse(run.completed)
        self.assertIsNone(core.evaluate(run,P)['metrics']['traversal_time_s'])

    def test_missing_required_topic(self):
        for index,topic in enumerate(bagio.TYPES):
            with self.subTest(topic=topic),self.assertRaisesRegex(ValueError,'MISSING_OR_WRONG_TOPIC_TYPE'):
                bagio.read_run(self.bag(str(index),omit=((topic,None),)),metadata(),P)

    def test_missing_clock_sample(self):
        with self.assertRaisesRegex(ValueError,'EGO_CLOCK_STAMP_MISSING'):
            bagio.read_run(self.bag(omit=((bagio.CLOCK,12),)),metadata(),P)

    def test_duplicate_ego_and_gap(self):
        for index,options in enumerate((dict(duplicate=bagio.EGO),dict(omit=((bagio.EGO,12),)))):
            with self.subTest(options=options),self.assertRaisesRegex(ValueError,'EGO_GAP'):
                bagio.read_run(self.bag(str(index),**options),metadata(),P)

    def test_wrong_frame(self):
        def mutate(topic,msg,tick):
            if topic==bagio.EGO and tick==12: msg.header.frame_id='base_link'
        with self.assertRaisesRegex(ValueError,'INVALID_HEADER'):
            bagio.read_run(self.bag(mutate=mutate),metadata(),P)

    def test_event_stamp_and_orphan_rejected(self):
        def mutate(topic,msg,tick):
            if topic==bagio.EVENTS: msg.header.stamp.nanosec+=1
        for index,options in enumerate((dict(mutate=mutate),dict(orphan=True))):
            with self.subTest(options=options),self.assertRaisesRegex(ValueError,'ORPHAN_OR_MISMATCHED_EVENT'):
                bagio.read_run(self.bag(str(index),**options),metadata(),P)

    def test_clock_rewind(self):
        def mutate(topic,msg,tick):
            if topic==bagio.CLOCK and tick==12: msg.clock.sec=1
        with self.assertRaisesRegex(ValueError,'CLOCK_NOT_READY_OR_REWIND'):
            bagio.read_run(self.bag(mutate=mutate),metadata(),P)

    def test_missing_or_duplicate_start(self):
        for index,options in enumerate((dict(omit=((bagio.EVENTS,1),)),dict(duplicate=bagio.EVENTS))):
            with self.subTest(options=options),self.assertRaisesRegex(ValueError,'MISSING_START_OR_MULTIPLE_SESSIONS'):
                bagio.read_run(self.bag(str(index),**options),metadata(),P)

    def test_duplicate_collision(self):
        with self.assertRaisesRegex(ValueError,'INVALID_DUPLICATE_OR_OUTSIDE_COLLISION'):
            bagio.read_run(self.bag(collision=True,duplicate=bagio.EVENTS),metadata(),P)

    def test_wrong_type_and_scan_limit(self):
        with self.assertRaisesRegex(ValueError,'MISSING_OR_WRONG_TOPIC_TYPE'):
            bagio.read_run(self.bag(wrong_type=True),metadata(),P)
        with self.assertRaisesRegex(ValueError,'SCAN_LIMIT_REACHED'):
            bagio.read_run(self.bag('limit'),metadata(),P,max_messages=1)

    def test_outside_data_path_rejected(self):
        path=self.bag(); meta=path/'metadata.yaml'
        data=yaml.safe_load(meta.read_text())
        data['rosbag2_bagfile_information']['relative_file_paths']=['../outside.db3']
        meta.write_text(yaml.safe_dump(data))
        with self.assertRaisesRegex(ValueError,'MISSING_DUPLICATE_OR_OUTSIDE_BAG_FILE'):
            bagio.read_run(path,metadata(),P)

    def test_same_bag_cannot_be_three_methods(self):
        path=self.bag()
        data=dict(schema_version=1,policy=asdict(P),runs=[dict(metadata(m),bag_path=str(path))
                    for m in ('proposed','aeb','fixed_slow')])
        manifest=self.root/'manifest.json'; manifest.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError,'SAME_BAG_REUSED'):
            bagio.convert(manifest,self.root/'out')
        self.assertFalse((self.root/'out').exists())

    def test_cli_failure_marker(self):
        manifest=self.root/'bad.json'; manifest.write_text('{"x":1,"x":2}')
        result=subprocess.run([sys.executable,str(ROOT/'scripts/convert_driving_bags.py'),
                    '--manifest',str(manifest),'--output-root',str(self.root/'out')],text=True,capture_output=True)
        self.assertEqual(result.returncode,2)
        self.assertIn('DRIVING_BAG_CONVERSION_ERROR',result.stdout)
        self.assertFalse((self.root/'out').exists())

    def test_missing_storage_plugin_is_explicit(self):
        path=self.bag(); meta=path/'metadata.yaml'
        data=yaml.safe_load(meta.read_text())
        data['rosbag2_bagfile_information']['storage_identifier']='mcap'
        meta.write_text(yaml.safe_dump(data))
        with patch.object(rosbag2_py,'get_registered_readers',return_value={'sqlite3'}):
            with self.assertRaisesRegex(ValueError,'STORAGE_PLUGIN_MISSING:mcap'):
                bagio.read_run(path,metadata(),P)

    def test_manifest_cannot_override_completion(self):
        data=dict(schema_version=1,policy=asdict(P),runs=[dict(metadata(m),bag_path='missing',completed=True)
                    for m in ('proposed','aeb','fixed_slow')])
        manifest=self.root/'manifest.json'; manifest.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError,'INVALID_FIELDS'):
            bagio.convert(manifest,self.root/'out')

    def test_output_cannot_modify_source_bag(self):
        runs=[]
        for method in ('proposed','aeb','fixed_slow'):
            runs.append(dict(metadata(method),bag_path=str(self.bag(method))))
        manifest=self.root/'manifest.json'
        manifest.write_text(json.dumps(dict(schema_version=1,policy=asdict(P),runs=runs)))
        output=self.root/'aeb/reports'
        with self.assertRaisesRegex(ValueError,'OUTPUT_INSIDE_SOURCE_BAG'):
            bagio.convert(manifest,output)
        self.assertFalse(output.exists())


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day10')
    args=parser.parse_args(); args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='driving_bag_check_',dir=args.output_root))
    result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(BagTests))
    report=dict(status='failed',tests_run=result.testsRun,failures=len(result.failures),errors=len(result.errors),
                scope='synthetic sqlite3 bags; CARLA and driving algorithms were NOT executed')
    if result.wasSuccessful():
        runs=[]
        for method,count in [('proposed',25),('aeb',21),('fixed_slow',31)]:
            path=out/method; write_bag(path,sample_count=count)
            runs.append(dict(metadata(method),bag_path=str(path)))
        manifest=out/'example_manifest.json'
        manifest.write_text(json.dumps(dict(schema_version=1,policy=asdict(P),runs=runs),indent=2)+'\n')
        command=[sys.executable,str(ROOT/'scripts/convert_driving_bags.py'),'--manifest',str(manifest),
                 '--output-root',str(out/'conversions'),'--plots']
        completed=subprocess.run(command,text=True,capture_output=True)
        print(completed.stdout,end='',flush=True)
        if completed.stderr: print(completed.stderr,file=sys.stderr,end='',flush=True)
        report.update(status='passed' if completed.returncode==0 else 'failed',cli_exit_code=completed.returncode)
        print('MANIFEST='+str(manifest),flush=True)
    (out/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print('RESULT_DIR='+str(out),flush=True)
    print('DRIVING_BAG_CHECK_PASS' if report['status']=='passed' else 'DRIVING_BAG_CHECK_FAIL',flush=True)
    return 0 if report['status']=='passed' else 1


if __name__=='__main__':
    raise SystemExit(main())
