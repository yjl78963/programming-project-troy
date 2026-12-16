"""Preflight provenance/output guards; fixtures are not CDR replay or CARLA results."""
import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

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


if __name__=='__main__':unittest.main()
