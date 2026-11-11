#!/usr/bin/env python3
"""Transport/provenance regression fixtures, not actual CARLA replay evidence."""
import hashlib,json,sqlite3,sys,tempfile,unittest
from pathlib import Path
from copy import deepcopy
import yaml
from rclpy.serialization import serialize_message
from pp_msgs.msg import EgoState,ActorArray,Actor
from sensor_msgs.msg import PointCloud2
from replay_recorded_recovery import ROOT,index_recording,ns,digest
from replay_sensor_inputs import merge_sensor_bags,verified_sensor_context,capture_identity,visible_window


class SensorInputs(unittest.TestCase):
    def setUp(self):
        self.root=Path(tempfile.mkdtemp(prefix='sensor_input_fixture_'))
        self.ego=EgoState(tick=273056,speed=7.7);self.ego.header.stamp.sec=1393;self.ego.header.stamp.nanosec=100
        self.ego.header.frame_id='map';self.ego.pose.orientation.w=1.
        self.cloud=PointCloud2();self.cloud.header.stamp=deepcopy(self.ego.header.stamp);self.cloud.header.frame_id='lidar_top'
        self.primary=self.write('primary',[('/ego/state','pp_msgs/msg/EgoState',self.ego)])
        self.db,self.counts,self.types=index_recording([self.primary],{'/ego/state','/ego/lidar/points'},self.root/'index.db3')
        self.hashes={str(self.primary):digest(self.primary)}
    def tearDown(self):self.db.close()
    def write(self,name,entries):
        d=self.root/name;d.mkdir();p=d/'input.db3'
        with sqlite3.connect(p) as db:
            db.executescript('create table topics(id integer primary key,name text,type text);create table messages(id integer primary key,topic_id integer,data blob,timestamp integer);')
            topics={}
            for i,(topic,kind,msg) in enumerate(entries,1):
                if topic not in topics:
                    topics[topic]=len(topics)+1;db.execute('insert into topics values(?,?,?)',(topics[topic],topic,kind))
                db.execute('insert into messages values(?,?,?,?)',(i,topics[topic],serialize_message(msg),1000+i))
        return p
    def merge(self,p):return merge_sensor_bags(self.db,[p],self.hashes,self.root/'alignment.json')
    def test_exact_ego_witness_joins_original_CDR_and_records_alignment(self):
        p=self.write('raw',[('/ego/state','pp_msgs/msg/EgoState',self.ego),('/ego/lidar/points','sensor_msgs/msg/PointCloud2',self.cloud)])
        counts,types,hashes,proof=self.merge(p)
        self.assertEqual(counts['/ego/lidar/points'],1);self.assertEqual(proof[0]['identical_ego_witnesses'],1)
        packet=self.db.execute("select data from inputs where topic='/ego/lidar/points'").fetchone()[0]
        with sqlite3.connect(p) as source:
            original=source.execute("select m.data from messages m join topics t on t.id=m.topic_id where t.name='/ego/lidar/points'").fetchone()[0]
        self.assertEqual(bytes(packet),bytes(original));self.assertEqual(len(json.loads((self.root/'alignment.json').read_text())),1)
    def test_same_tick_wrong_stamp_rejected(self):
        e=deepcopy(self.ego);e.header.stamp.nanosec+=1
        with self.assertRaisesRegex(ValueError,'TICK_STAMP_MISMATCH'):self.merge(self.write('wrong',[('/ego/state','pp_msgs/msg/EgoState',e)]))
    def test_same_tick_stamp_wrong_ego_position_rejected(self):
        e=deepcopy(self.ego);e.pose.position.x=1.
        with self.assertRaisesRegex(ValueError,'CONTENT_MISMATCH'):self.merge(self.write('wrong',[('/ego/state','pp_msgs/msg/EgoState',e)]))
    def test_sensor_only_without_ego_witness_rejected(self):
        with self.assertRaisesRegex(ValueError,'NO_IDENTICAL_EGO_WITNESS'):self.merge(self.write('raw',[('/ego/lidar/points','sensor_msgs/msg/PointCloud2',self.cloud)]))
    def test_unmatched_cloud_stamp_is_not_retimed_into_target(self):
        c=deepcopy(self.cloud);c.header.stamp.nanosec+=1
        counts,types,hashes,proof=self.merge(self.write('raw',[('/ego/state','pp_msgs/msg/EgoState',self.ego),('/ego/lidar/points','sensor_msgs/msg/PointCloud2',c)]))
        self.assertNotIn('/ego/lidar/points',counts);self.assertEqual(proof[0]['nonmatching_sensor_stamps_skipped'],1)
    def test_identical_sensor_duplicates_are_deduplicated(self):
        p=self.write('raw',[('/ego/state','pp_msgs/msg/EgoState',self.ego),('/ego/lidar/points','sensor_msgs/msg/PointCloud2',self.cloud)])
        self.merge(p);counts,types,hashes,proof=self.merge(p);self.assertEqual(counts['/ego/lidar/points'],1);self.assertEqual(proof[0]['identical_messages_deduplicated'],1)
    def test_conflicting_sensor_frame_rejected(self):
        p=self.write('raw',[('/ego/state','pp_msgs/msg/EgoState',self.ego),('/ego/lidar/points','sensor_msgs/msg/PointCloud2',self.cloud)]);self.merge(p)
        c=deepcopy(self.cloud);c.header.frame_id='wrong'
        with self.assertRaisesRegex(ValueError,'CONFLICTING_SENSOR_FRAME'):self.merge(self.write('wrong',[('/ego/state','pp_msgs/msg/EgoState',self.ego),('/ego/lidar/points','sensor_msgs/msg/PointCloud2',c)]))
    def evidence(self):
        config=ROOT/'src/pp_bringup/config/sensors.yaml';params=self.root/'bridge.params.yaml';params.write_bytes(config.read_bytes())
        note=self.root/'fixture_capture.json';note.write_text('{"scope":"synthetic provenance fixture, not old audit evidence"}')
        p=self.root/'evidence.json'
        d=dict(schema='troy.verified-sensor-context.v1',run_id='synthetic-fixture',bound_bag_sha256=list(self.hashes.values()),
            sensor_parameters=dict(path=params.name,sha256=digest(params)),
            configuration=dict(commit='fe5c7f71044b6075a42b0c3632b164a4b0fbe182',path='src/pp_bringup/config/sensors.yaml',sha256=digest(config)),
            recording_evidence=[dict(path=note.name,sha256=digest(note),description='Explicit synthetic fixture only')])
        p.write_text(json.dumps(d));return p,d
    def test_bound_sensor_parameters_reconstruct_expected_constant_geometry(self):
        p,d=self.evidence();ctx,proof=verified_sensor_context(p,self.hashes,ROOT)
        self.assertEqual(ctx['/ego/camera/front/camera_info'].width,1280)
        self.assertAlmostEqual(ctx['/ego/camera/front/camera_info'].k[0],640.)
        tf=ctx['/tf_static'].transforms;self.assertEqual([t.child_frame_id for t in tf],['camera_front','lidar_top','camera_front_optical'])
        self.assertEqual(tf[1].transform.translation.z,2.);self.assertFalse(proof['sensor_measurements_created'])
    def test_ros_parameter_dump_with_absolute_node_name_is_supported(self):
        p,d=self.evidence();params=self.root/d['sensor_parameters']['path'];v=yaml.safe_load(params.read_text())
        params.write_text(yaml.safe_dump({'/carla_bridge':v['carla_bridge']}));d['sensor_parameters']['sha256']=digest(params);p.write_text(json.dumps(d))
        ctx,proof=verified_sensor_context(p,self.hashes,ROOT);self.assertEqual(ctx['/ego/camera/front/camera_info'].height,720)
    def test_context_cannot_be_applied_to_another_bag(self):
        p,d=self.evidence()
        with self.assertRaisesRegex(ValueError,'NOT_BOUND'):verified_sensor_context(p,{'other':'0'*64},ROOT)
    def test_sensor_evidence_rejects_parameter_changes(self):
        p,d=self.evidence();params=self.root/d['sensor_parameters']['path'];v=yaml.safe_load(params.read_text());v['carla_bridge']['ros__parameters']['lidar_top']['z']=3.
        params.write_text(yaml.safe_dump(v));d['sensor_parameters']['sha256']=digest(params);p.write_text(json.dumps(d))
        with self.assertRaisesRegex(ValueError,'DIFFER_FROM_PINNED'):verified_sensor_context(p,self.hashes,ROOT)
    def test_parameters_without_same_run_evidence_are_rejected(self):
        p,d=self.evidence();d['recording_evidence']=[];p.write_text(json.dumps(d))
        with self.assertRaisesRegex(ValueError,'CONTEMPORANEOUS'):verified_sensor_context(p,self.hashes,ROOT)
    def test_changed_evidence_file_rejected(self):
        p,d=self.evidence();(self.root/d['recording_evidence'][0]['path']).write_text('changed')
        with self.assertRaisesRegex(ValueError,'HASH_MISMATCH'):verified_sensor_context(p,self.hashes,ROOT)
    def test_capture_manifest_retains_new_run_identity_and_version(self):
        p=self.root/'capture.json';p.write_text(json.dumps(dict(schema='troy.aeb14.capture.v1',status='recorded_pending_replay',
            run_id='NEW_RUN',bag_files_sha256={'input.db3':digest(self.primary)},control_commit='control',trial_commit='trial',
            recording_started_at_utc='time1',recording_finished_at_utc='time2')))
        m=capture_identity(p,self.hashes);self.assertEqual(m['run_id'],'NEW_RUN');self.assertFalse(m['original_audit_verdict_updated'])
        with self.assertRaisesRegex(ValueError,'BAG_HASH_MISMATCH'):capture_identity(p,{'wrong':'0'*64})
    def test_visible_window_uses_recorded_single_walker_only_for_evaluation(self):
        entries=[]
        for tick,pixels in [(10,0),(11,3),(12,0),(13,4),(14,0)]:
            m=ActorArray(tick=tick,actors=[Actor(carla_id=20,type='walker',visible_pixels=pixels)])
            entries.append(('/sim/gt/actors','pp_msgs/msg/ActorArray',m))
        p=self.write('visibility',entries);first,last,proof=visible_window([p])
        self.assertEqual((first,last),(11,13));self.assertEqual(proof['visible_ticks'],2)
    def test_ambiguous_multiple_walkers_require_manual_window(self):
        m=ActorArray(tick=11,actors=[Actor(carla_id=i,type='walker',visible_pixels=3) for i in (20,21)])
        p=self.write('visibility',[('/sim/gt/actors','pp_msgs/msg/ActorArray',m)])
        with self.assertRaisesRegex(ValueError,'EXPLICIT_VISIBLE_WINDOW_REQUIRED'):visible_window([p])
if __name__=='__main__':unittest.main()
