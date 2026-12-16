"""Preflight provenance/output guards; fixtures are not CDR replay or CARLA results."""
import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
import sqlite3
import importlib.util
from unittest.mock import patch

import yaml
import replay_uncertain_policy as replay


class PreflightTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name);bag=self.root/'bag';bag.mkdir()
        (bag/'input_0.db3').write_bytes(b'preflight-only fixture; no ROS CDR')
        h=replay.digest(bag/'input_0.db3')
        topics=[dict(topic_metadata=dict(name=t,type='fixture/msg/Only'),message_count=1) for t in replay.REQUIRED]
        meta=dict(rosbag2_bagfile_information=dict(relative_file_paths=['input_0.db3'],topics_with_message_count=topics))
        (bag/'metadata.yaml').write_text(yaml.safe_dump(meta))
        capture=self.root/'capture.json';capture.write_text(json.dumps(dict(bag_files_sha256={'input_0.db3':h},head='a'*40)))
        self.profile=dict(schema='troy.policy-replay-profile.v1',qualification='declared_profile_not_original_condition_verified',
            nodes={n:dict(use_sim_time=True) for n in ('fusion_tracker','zone_manager','risk_evaluator','health_monitor','supervisor')})
        runtime=self.root/'runtime.json';runtime.write_text(json.dumps(self.profile))
        self.args=argparse.Namespace(bag=bag,capture=capture,runtime=runtime,rules=False,allow_declared_profile=True,
                                    source_root=replay.ROOT)
    def test_declared_profile_is_never_original_condition_verified(self):
        result=replay.preflight(self.args)
        self.assertFalse(result['original_runtime_verified']);self.assertFalse(result['C3_inference_recomputed'])
        self.assertNotIn('/perception/objects',result['inputs']);self.assertNotIn('/planning/speed_requests',result['inputs'])
        self.assertFalse(any(t.startswith('/sim/gt') for t in result['inputs']))
    def test_declared_profile_requires_explicit_separate_scope(self):
        self.args.allow_declared_profile=False
        with self.assertRaisesRegex(ValueError,'ORIGINAL_RUNTIME_UNVERIFIED'):replay.preflight(self.args)
    def test_wrong_original_file_hash_is_rejected(self):
        (self.args.bag/'input_0.db3').write_bytes(b'changed')
        with self.assertRaisesRegex(ValueError,'BAG_HASH_MISMATCH'):replay.preflight(self.args)
    def test_missing_metadata_or_file_does_not_prepare_success(self):
        (self.args.bag/'metadata.yaml').unlink()
        with self.assertRaisesRegex(ValueError,'METADATA_REQUIRED'):replay.preflight(self.args)
    def test_metadata_must_enumerate_all_split_files(self):
        (self.args.bag/'extra_1.db3').write_bytes(b'extra')
        with self.assertRaisesRegex(ValueError,'FILE_SET_MISMATCH'):replay.preflight(self.args)
    def test_rules_require_original_rule_detections(self):
        self.args.rules=True
        with self.assertRaisesRegex(ValueError,'/perception/rule_detections'):replay.preflight(self.args)
    def test_rules_cannot_be_silently_removed_from_original_condition(self):
        value=json.loads(self.args.capture.read_text());value['launch_command']=['rule_stops:=true']
        self.args.capture.write_text(json.dumps(value))
        with self.assertRaisesRegex(ValueError,'ORIGINAL_RULES_REQUIRED'):replay.preflight(self.args)
        self.args.base_risk_only=True
        self.assertFalse(replay.preflight(self.args)['original_runtime_verified'])
    def test_verified_label_alone_does_not_validate_runtime(self):
        self.profile['qualification']='same_run_parameter_dump_and_launch_verified'
        self.args.runtime.write_text(json.dumps(self.profile))
        with self.assertRaisesRegex(ValueError,'NOT_BOUND_TO_BAG'):replay.preflight(self.args)
    def test_mean_percentiles_max_and_empty_are_explicit(self):
        self.assertEqual(replay.stats([1.,2.,3.]),dict(count=3,mean=2.,p50=2.,p95=2.9,maximum=3.))
        self.assertIsNone(replay.stats([])['p95'])
        self.assertEqual(replay.stats([36.8]),dict(count=1,mean=36.8,p50=36.8,p95=36.8,maximum=36.8))


class ReplayEvidenceTest(unittest.TestCase):
    @unittest.skipUnless(importlib.util.find_spec('rclpy'),'ROS CDR runtime required')
    def test_estop_and_reset_cdr_are_preserved_in_causal_log_order(self):
        from rclpy.serialization import serialize_message,deserialize_message
        from std_msgs.msg import Bool
        import replay_recorded_recovery as source
        with tempfile.TemporaryDirectory() as tmp:
            messages=[('/system/estop','std_msgs/msg/Bool',serialize_message(Bool(data=True)),123),
                      ('/system/reset','std_msgs/msg/Bool',serialize_message(Bool(data=False)),124)]
            with patch.object(source,'records',return_value=iter(messages)):
                db,counts,types=source.index_recording([],replay.INPUTS,Path(tmp)/'index.sqlite')
            try:
                rows=list(db.execute('select topic,stamp_ns,log_ns,data from inputs order by log_ns,id'))
                self.assertEqual([(r[0],r[1],r[2]) for r in rows],
                                 [('/system/estop',0,123),('/system/reset',0,124)])
                self.assertTrue(deserialize_message(rows[0][3],Bool).data)
                self.assertFalse(deserialize_message(rows[1][3],Bool).data)
            finally:db.close()
    def rows(self,step=50_000_001):
        return [dict(tick=i,stamp_ns=10**12+i*step) for i in range(30)]
    def test_real_simulator_rounding_does_not_make_a_safe_tail_impossible(self):
        rows=self.rows()
        self.assertTrue(replay.stable_move_tail(rows,{r['tick'] for r in rows}))
    def test_tail_needs_a_full_second_of_continuous_allowed_requests(self):
        rows=self.rows()
        allowed={r['tick'] for r in rows}
        self.assertFalse(replay.stable_move_tail(rows[-20:],allowed))
        self.assertFalse(replay.stable_move_tail(rows,allowed-{rows[-5]['tick']}))
        self.assertFalse(replay.stable_move_tail(rows[:23]+rows[24:],allowed))
        self.assertFalse(replay.stable_move_tail([],set()))
    def test_tail_cannot_cross_a_clock_discontinuity(self):
        rows=self.rows();rows[-5]['stamp_ns']-=1_000_000_000
        self.assertFalse(replay.stable_move_tail(rows,{r['tick'] for r in rows}))
    def test_cached_input_is_read_only_and_bound_to_the_same_original(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);path=root/'input.sqlite';out=root/'out';out.mkdir()
            db=sqlite3.connect(path)
            db.execute('create table inputs(topic text,kind text)')
            db.execute('insert into inputs values(?,?)',('/ego/state','pp_msgs/msg/EgoState'))
            db.commit();db.close()
            plan=dict(bag_sha256={'original.mcap':'a'*64})
            manifest=dict(schema='troy.policy-input-index.v1',bag_sha256=plan['bag_sha256'],
                index_sha256=replay.digest(path),counts={'/ego/state':1},
                types={'/ego/state':'pp_msgs/msg/EgoState'},inputs=sorted(replay.INPUTS))
            replay.write(path.with_suffix('.manifest.json'),manifest)
            db,counts,types=replay.input_index(argparse.Namespace(input_index=path),out,plan)
            try:
                with self.assertRaises(sqlite3.OperationalError):db.execute('delete from inputs')
            finally:db.close()
            with self.assertRaisesRegex(ValueError,'PROVENANCE_MISMATCH'):
                replay.input_index(argparse.Namespace(input_index=path),out,dict(bag_sha256={'other.mcap':'b'*64}))
            db=sqlite3.connect(path);db.execute('insert into inputs values(?,?)',('/planning/risk','pp_msgs/msg/RiskState'))
            db.commit();db.close()
            manifest['index_sha256']=replay.digest(path);replay.write(path.with_suffix('.manifest.json'),manifest)
            with self.assertRaisesRegex(ValueError,'TOPIC_REJECTED'):
                replay.input_index(argparse.Namespace(input_index=path),out,plan)


if __name__=='__main__':unittest.main()
