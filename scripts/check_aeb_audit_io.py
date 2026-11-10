#!/usr/bin/env python3
"""Small serialized ROS recordings: exporter integrity and causal pairing checks."""
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import sqlite3
import tempfile
import unittest
import zipfile
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/pp_safety'))

from rclpy.serialization import serialize_message
from pp_msgs.msg import EgoState, SpeedRequest, TargetSpeed
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from audit_aeb_attitude import audit, messages
from export_aeb_audit_input import export


class AuditIO(unittest.TestCase):
    def setUp(self):
        self.root=Path(tempfile.mkdtemp(prefix='aeb_audit_io_'))
        self.bag=self.root/'source';self.bag.mkdir();self.path=self.bag/'source.db3'
        self.records=[]
        specs=[(.03,0.),(0.,.06),(.03,.06),(.01,.01),(.03,0.),(0.,0.),(.03,0.),(.03,0.)]
        for tick,(pitch,yaw) in enumerate(specs,1):
            e=EgoState(tick=tick,speed=3.)
            e.header.frame_id='map';e.header.stamp.sec=100;e.header.stamp.nanosec=tick*50_000_000
            e.pose.orientation.y=math.sin(pitch/2);e.pose.orientation.w=math.cos(pitch/2);e.yaw_rate=yaw
            if tick==6:e.pose.orientation.w=2.
            if tick!=5:self.records.append(('/ego/state','pp_msgs/msg/EgoState',serialize_message(e),tick*100))
            d=DiagnosticArray();d.header=e.header
            if tick==7:d.header.stamp.sec=0;d.header.stamp.nanosec=0
            if tick==8:d.header.stamp.nanosec+=1
            d.status=[DiagnosticStatus(name='aeb_baseline',message='PLANAR_CONSTANT_HEADING_MODEL_EXCEEDED',values=[KeyValue(key='tick',value=str(tick))])]
            self.records.append(('/planning/aeb_status','diagnostic_msgs/msg/DiagnosticArray',serialize_message(d),tick*100+1))
            self.records.append(('/control/target_speed','pp_msgs/msg/TargetSpeed',serialize_message(TargetSpeed(tick=tick,speed=0.,emergency=True)),tick*100+2))
        self.records.append(('/ego/camera/front/image_raw','sensor_msgs/msg/Image',b'unneeded-image'*20000,999))
        self.write_sqlite(self.path,self.records)
        self.sha=hashlib.sha256(self.path.read_bytes()).hexdigest()

    @staticmethod
    def write_sqlite(path,records):
        with sqlite3.connect(path) as db:
            db.executescript('CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT,type TEXT); CREATE TABLE messages(timestamp INTEGER,topic_id INTEGER,data BLOB);')
            ids={}
            for name,kind,data,timestamp in records:
                key=name,kind
                if key not in ids:ids[key]=len(ids)+1;db.execute('INSERT INTO topics VALUES(?,?,?)',(ids[key],name,kind))
                db.execute('INSERT INTO messages VALUES(?,?,?)',(timestamp,ids[key],data))

    def analyze(self,bag=None,start=None,end=None):return audit(bag or self.bag,start,end,.02,.05)

    def test_eight_record_pairing_classifications(self):
        result=self.analyze();self.assertEqual(result['status'],'audited')
        self.assertEqual(result['classifications'],dict(TILT_ONLY=1,YAW_ONLY=1,TILT_AND_YAW=1,WITHIN_LIMITS=1,EGO_NOT_RECORDED=1,INVALID_EGO_QUATERNION_OR_RATE=1,AEB_STATUS_HEADER_NOT_VERIFIED=1,EGO_AEB_STAMP_MISMATCH=1))
        self.assertEqual(result['all_AEB_status_reasons_in_range']['PLANAR_CONSTANT_HEADING_MODEL_EXCEEDED'],8)

    def test_missing_or_mismatched_stamp_does_not_support_tilt(self):
        for tick in (7,8):self.assertFalse(self.analyze(start=tick,end=tick)['tilt_exceeded_on_paired_rejection_ticks'])

    def test_range_outside_recorded_frames_is_inconclusive(self):
        self.assertEqual(self.analyze(start=721140,end=721180)['status'],'inconclusive')

    def test_export_preserves_exact_selected_bytes_and_timestamps(self):
        out=self.root/'export';out.mkdir();r=export(self.bag,out)
        expected=list(messages(self.bag));actual=list(messages(Path(r['exported_bag'])))
        self.assertEqual(sorted(expected),sorted(actual))
        self.assertNotIn('/ego/camera/front/image_raw',r['message_counts'])
        self.assertEqual(self.analyze(Path(r['exported_bag']))['classifications'],self.analyze()['classifications'])
        self.assertEqual(self.sha,hashlib.sha256(self.path.read_bytes()).hexdigest())
        with zipfile.ZipFile(r['package_zip']) as z:self.assertIsNone(z.testzip());self.assertIn('bag/metadata.yaml',z.namelist())

    def test_missing_required_topic_does_not_create_ready_package(self):
        p=self.root/'ego_only.db3';self.write_sqlite(p,[r for r in self.records if r[0]=='/ego/state'])
        out=self.root/'missing';out.mkdir()
        with self.assertRaisesRegex(ValueError,'REQUIRED_TOPICS_NOT_RECORDED'):export(p,out)
        self.assertFalse((out/'aeb_audit_input.zip').exists())

    def test_conflicting_ego_rejected(self):
        e=EgoState(tick=1,speed=7.);e.header.frame_id='map';e.header.stamp.sec=100;e.header.stamp.nanosec=50_000_000;e.pose.orientation.w=1.
        with sqlite3.connect(self.path) as db:db.execute('INSERT INTO messages VALUES(?,?,?)',(9999,1,serialize_message(e)))
        with self.assertRaisesRegex(ValueError,'CONFLICTING_EGO_MESSAGES'):self.analyze()

    def test_mcap_export_preserves_cdr(self):
        from mcap.writer import Writer, CompressionType
        path=self.root/'source.mcap'
        with path.open('wb') as stream:
            writer=Writer(stream,compression=CompressionType.NONE);writer.start(profile='ros2')
            channels={}
            for name,kind,data,timestamp in self.records:
                if name not in channels:
                    schema=writer.register_schema(name=kind,encoding='ros2msg',data=b'fixture schema; serialized bytes are actual ROS messages')
                    channels[name]=writer.register_channel(topic=name,message_encoding='cdr',schema_id=schema)
                writer.add_message(channel_id=channels[name],log_time=timestamp,publish_time=timestamp,data=data)
            writer.finish()
        before=hashlib.sha256(path.read_bytes()).hexdigest();out=self.root/'mcap_export';out.mkdir()
        result=export(path,out)
        self.assertEqual(sorted(messages(path)),sorted(messages(Path(result['exported_bag']))))
        self.assertEqual(self.analyze(Path(result['exported_bag']))['classifications'],self.analyze()['classifications'])
        self.assertEqual(before,hashlib.sha256(path.read_bytes()).hexdigest())

    def test_missing_path_is_clear_error(self):
        with self.assertRaisesRegex(FileNotFoundError,'BAG_PATH_NOT_FOUND'):list(messages(self.root/'absent'))


if __name__=='__main__':unittest.main()
