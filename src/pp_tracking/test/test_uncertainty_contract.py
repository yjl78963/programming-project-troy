from dataclasses import replace
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from pp_tracking.uncertainty_contract import load_contract,geometry_sha
import test_presentation_range as fixtures


class ContractTest(unittest.TestCase):
    def test_default_has_no_metric_authorization(self):self.assertIsNone(load_contract(''))
    def contract(self,root):
        evidence=[]
        for i in range(2):
            p=root/('synthetic_validation_'+str(i)+'.txt');p.write_text('synthetic metric bound fixture '+str(i))
            evidence.append(dict(path=p.name,description='synthetic fixture only',sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
        f=fixtures.RangeTests();f.setUp();inputs=f.inputs()
        geometry=geometry_sha(inputs['camera'],inputs['lidar_to_base'],inputs['base_to_optical'],inputs['ground'].data)
        value=dict(schema='troy.uncertainty-bound-contract.v1',scope='synthetic fixtures only',geometry_sha256=geometry,
                   max_position_error_m=.75,max_object_speed_mps=5.,evidence_files=evidence)
        path=root/'contract.json';path.write_text(json.dumps(value));return path,value,inputs
    def test_evidence_hash_and_geometry_are_both_bound(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);path,value,inputs=self.contract(root)
            contract=load_contract(path);self.assertEqual(len(contract['contract_sha256']),64)
            changed=geometry_sha(replace(inputs['camera'],fx=500.),inputs['lidar_to_base'],inputs['base_to_optical'],inputs['ground'].data)
            self.assertNotEqual(changed,contract['geometry_sha256'])
            (root/value['evidence_files'][0]['path']).write_text('changed')
            with self.assertRaises(ValueError):load_contract(path)
    def test_self_references_and_unmeasured_small_bounds_are_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path,value,_=self.contract(Path(folder));value['max_position_error_m']=.01;path.write_text(json.dumps(value))
            with self.assertRaises(ValueError):load_contract(path)
    def test_only_one_evidence_file_cannot_authorize_metric_bound(self):
        with tempfile.TemporaryDirectory() as folder:
            path,value,_=self.contract(Path(folder));value['evidence_files']=value['evidence_files'][:1];path.write_text(json.dumps(value))
            with self.assertRaises(ValueError):load_contract(path)


if __name__=='__main__':unittest.main()
