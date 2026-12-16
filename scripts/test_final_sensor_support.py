"""Conditional raw geometry and real serialized synthetic sensor bag audit tests."""
from copy import deepcopy
from dataclasses import replace
import gc
import json
from pathlib import Path
import subprocess
import tempfile
import unittest

import audit_fusion_support_bag as A
from pp_tracking.fusion_distance_core import Camera, Transform, Plane, Policy, Detection
from pp_tracking.fusion_tracking_core import PositionPolicy


class GeometryTests(unittest.TestCase):
    def setUp(self):
        identity=((1.,0.,0.),(0.,1.,0.),(0.,0.,1.))
        self.camera=Camera(1280,720,1000.,1000.,640.,360.,(0.,)*5)
        self.lidar=Transform('lidar_top','base_link',identity,(0.,0.,0.))
        self.optical=Transform('base_link','camera_front_optical',((0.,-1.,0.),(0.,0.,-1.),(1.,0.,0.)),(0.,1.5,0.))
        self.ego=Transform('base_link','map',identity,(100.,20.,0.))
        self.box=Detection('person',.9,625.,370.,655.,510.)
        self.points=[(9.9,0.,1.),(10.,0.,1.),(10.1,0.,1.)]
        self.distance=Policy(.5,50.,.2,3.,3,.75,.5,.05)
        self.position=PositionPolicy(.5,50.,.01)
    def audit(self,boxes=None,points=None):
        return A.audit_geometry([self.box] if boxes is None else boxes,self.points if points is None else points,
            self.camera,self.lidar,self.optical,self.ego,Plane((0.,0.,1.),0.),self.distance,self.position,2.)
    def test_supported_position_and_conditional_depth(self):
        result,points=self.audit();box=result['boxes'][0]
        self.assertEqual(box['reason'],'POSITION_SUPPORTED_CONDITIONAL_MODEL')
        self.assertAlmostEqual(box['ground_ray']['ground_depth_optical'],10.)
        self.assertEqual(box['conditional_position']['position'],(110.,20.,0.))
        self.assertEqual(len(points),3)
    def test_continuous_wide_cluster_distinguished_from_multiple_clusters(self):
        result,_=self.audit(points=[(x,0.,1.) for x in (9.9,10.2,10.6)])
        box=result['boxes'][0];self.assertEqual(box['reason'],'DEPTH_SPREAD_TOO_LARGE')
        self.assertEqual(box['exclusive_points'],3);self.assertEqual(len(box['clusters']),1)
        self.assertAlmostEqual(box['clusters'][0]['span'],.7)
        result,_=self.audit(points=self.points+[(x,0.,1.) for x in (13.,13.1,13.2)])
        self.assertEqual(result['boxes'][0]['reason'],'AMBIGUOUS_DEPTH')
        self.assertEqual(len(result['boxes'][0]['clusters']),2)
    def test_ground_depth_disagreement_not_insufficient_points(self):
        result,_=self.audit(points=[(x,0.,1.) for x in (13.9,14.,14.1)])
        box=result['boxes'][0];self.assertEqual(box['reason'],'LIDAR_DEPTH_DISAGREEMENT')
        self.assertEqual(box['depth_residual'],-4.)
        result,_=self.audit(points=self.points[:2])
        self.assertEqual(result['boxes'][0]['reason'],'INSUFFICIENT_POINTS')
    def test_shared_points_and_duplicates_cannot_create_exclusive_support(self):
        result,_=self.audit(boxes=[self.box,self.box])
        self.assertEqual(result['boxes'][0]['shared_points'],3)
        self.assertEqual(result['boxes'][0]['exclusive_points'],0)
        self.assertEqual(result['boxes'][0]['reason'],'OVERLAPPING_BOXES')
        result,_=self.audit(points=[self.points[0]]*10)
        self.assertEqual(result['boxes'][0]['exclusive_points'],1)
        self.assertEqual(result['boxes'][0]['reason'],'INSUFFICIENT_POINTS')
    def test_truncated_supported_depth_is_not_certified_position(self):
        result,_=self.audit(boxes=[replace(self.box,xmin=0.)])
        self.assertEqual(result['boxes'][0]['reason'],'TRUNCATED_BOX')
        self.assertIsNone(result['boxes'][0]['conditional_position'])
    def test_valid_and_uncertain_boxes_both_retained(self):
        bad=replace(self.box,xmin=200.,xmax=260.)
        result,_=self.audit(boxes=[self.box,bad],points=self.points+[(x,4.1,1.) for x in (9.9,10.2,10.6)])
        self.assertEqual([b['reason'] for b in result['boxes']],['POSITION_SUPPORTED_CONDITIONAL_MODEL','DEPTH_SPREAD_TOO_LARGE'])
    def test_received_empty_is_not_a_free_space_claim(self):
        result,_=self.audit(boxes=[])
        self.assertEqual(result['boxes'],[])
        self.assertNotIn('safe',result)


class BagTests(unittest.TestCase):
    def setUp(self):
        import check_fusion_ros as F
        self.temp=tempfile.TemporaryDirectory()
        self.root=Path(self.temp.name)
        self.packet=F.Harness.__new__(F.Harness).packet(10)
    def tearDown(self):self.temp.cleanup()
    def fixture(self,modify=None,duplicate=None,omit=(),repeat_ego=False,storage="sqlite3",tf_conflict=False,dynamic=False,tf_bad=False,tf_parent=False):
        import rosbag2_py
        from rclpy.serialization import serialize_message
        from geometry_msgs.msg import TransformStamped
        from tf2_msgs.msg import TFMessage
        from rosgraph_msgs.msg import Clock
        packet=deepcopy(self.packet)
        if modify:modify(packet)
        bag=self.root/'bag'
        writer=rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id=storage),rosbag2_py.ConverterOptions('',''))
        names={'ego':A.EGO,'image':A.IMAGE,'info':A.INFO,'points':A.POINTS,'detections':A.DETECTIONS}
        stamp=packet['ego'].header.stamp.sec*10**9+packet['ego'].header.stamp.nanosec
        li=TransformStamped();li.header.frame_id='base_link';li.child_frame_id='lidar_top';li.transform.rotation.w=1.
        op=TransformStamped();op.header.frame_id='base_link';op.child_frame_id='camera_front_optical'
        op.transform.translation.z=1.5
        op.transform.rotation.x=-.5;op.transform.rotation.y=.5;op.transform.rotation.z=-.5;op.transform.rotation.w=.5
        messages=[('/tf_static',TFMessage(transforms=[li,op])),('/clock',Clock(clock=deepcopy(packet['ego'].header.stamp)))]
        if tf_conflict:
            bad=deepcopy(li);bad.transform.translation.x=.1
            messages.append(('/tf_static',TFMessage(transforms=[bad])))
        if tf_bad:
            li.transform.rotation.w=0.
        if tf_parent:
            bad=deepcopy(li);bad.header.frame_id='other_parent'
            messages.append(('/tf_static',TFMessage(transforms=[bad])))
        if dynamic:
            messages[0]=('/tf_static',TFMessage(transforms=[li]))
            op.header.stamp=deepcopy(packet['ego'].header.stamp)
            messages.append(('/tf',TFMessage(transforms=[op])))
        messages.extend((topic,packet[name]) for name,topic in names.items() if name not in omit)
        if duplicate:messages.append((names[duplicate],packet[duplicate]))
        if repeat_ego:messages.append((A.EGO,packet['ego']))
        registered=set()
        for topic,msg in messages:
            if topic not in registered:
                writer.create_topic(rosbag2_py.TopicMetadata(name=topic,type=A.TYPES[topic],serialization_format='cdr'));registered.add(topic)
            writer.write(topic,serialize_message(msg),stamp)
        del writer;gc.collect()
        (bag/'.synthetic_fixture.json').write_text('{"synthetic":true}')
        capture=self.root/'capture.json'
        manifest=dict(head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=A.ROOT,text=True).strip(),
            source_sha256={n:A.digest(A.ROOT/n) for n in (*A.GEOMETRY_SOURCES,A.CONFIG)},
            bag_sha256={p.name:A.digest(p) for p in A.source_files(bag)})
        capture.write_text(json.dumps(manifest))
        return bag,capture
    def run_audit(self,**kwargs):
        bag,capture=self.fixture(**kwargs)
        before={p.name:A.digest(p) for p in A.source_files(bag)}
        result=A.audit_bag(bag,capture,[10],self.root/'audit',synthetic=True,images=True)
        self.assertEqual(before,{p.name:A.digest(p) for p in A.source_files(bag)})
        self.assertEqual(result['new_control_replays'],0)
        return result
    def test_actual_CDR_bag_audit_and_overlay_preserve_source(self):
        result=self.run_audit()
        self.assertEqual(result['status'],'audited')
        self.assertEqual(result['frames'][0]['geometry']['boxes'][0]['reason'],'POSITION_SUPPORTED_CONDITIONAL_MODEL')
        svg=(self.root/'audit/10_overlay.svg').read_text()
        self.assertIn('data:image/png;base64,',svg)
        self.assertTrue((self.root/'audit/10_points.csv').exists())
    def test_native_MCAP_sensor_bag(self):
        result=self.run_audit(storage='mcap')
        self.assertEqual(result['status'],'audited')
        self.assertTrue(next(iter(result['bag_sha256'])).endswith('.mcap'))
    def test_dynamic_extrinsic_uses_recorded_frame_time(self):
        result=self.run_audit(dynamic=True)
        self.assertEqual(result['status'],'audited')
        self.assertAlmostEqual(result['frames'][0]['geometry']['boxes'][0]['ground_ray']['ground_depth_optical'],10.)
    def test_conflicting_static_TF_cannot_authorize_geometry(self):
        bag,capture=self.fixture(tf_conflict=True)
        with self.assertRaisesRegex(ValueError,'CONFLICTING_STATIC_TF'):
            A.audit_bag(bag,capture,[10],self.root/'audit',synthetic=True)
    def test_invalid_TF_quaternion_cannot_be_silently_skipped(self):
        bag,capture=self.fixture(tf_bad=True)
        with self.assertRaisesRegex(ValueError,'INVALID_POSE_QUATERNION'):
            A.audit_bag(bag,capture,[10],self.root/'audit',synthetic=True)
    def test_multiple_TF_parents_are_rejected(self):
        bag,capture=self.fixture(tf_parent=True)
        with self.assertRaisesRegex(ValueError,'CONFLICTING_TF_PARENT'):
            A.audit_bag(bag,capture,[10],self.root/'audit',synthetic=True)
    def test_geometry_or_config_hash_mismatch_is_rejected(self):
        bag,capture=self.fixture();data=json.loads(capture.read_text())
        data['source_sha256'][A.GEOMETRY_SOURCES[0]]='invalid'
        capture.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError,'GEOMETRY_DIFFERS'):
            A.audit_bag(bag,capture,[10],self.root/'audit',synthetic=True)
        data['source_sha256'][A.CONFIG]='invalid';capture.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError,'PINNED_CONFIG_HASH'):
            A.audit_bag(bag,capture,[10],self.root/'audit',synthetic=True)
    def test_missing_sensor_is_not_received_empty(self):
        result=self.run_audit(omit=('detections',))
        self.assertEqual(result['status'],'incomplete')
        self.assertNotIn('geometry',result['frames'][0])
    def test_duplicate_current_sensor_rejected(self):
        result=self.run_audit(duplicate='points')
        self.assertEqual(result['frames'][0]['status'],'invalid_input')
    def test_wrong_detection_stamp_is_not_ignored_as_empty(self):
        result=self.run_audit(modify=lambda p:setattr(p['detections'].header.stamp,'nanosec',1))
        self.assertIn('HEADER_MISMATCH',result['frames'][0]['error'])
    def test_wrong_sensor_header_rejected(self):
        result=self.run_audit(modify=lambda p:setattr(p['points'].header,'frame_id','wrong'))
        self.assertIn('HEADER_MISMATCH',result['frames'][0]['error'])
    def test_empty_detection_message_audited_without_clearance_claim(self):
        result=self.run_audit(modify=lambda p:setattr(p['detections'],'detections',[]))
        self.assertEqual(result['frames'][0]['geometry']['boxes'],[])
    def test_duplicate_ego_sessions_rejected_before_output(self):
        bag,capture=self.fixture(repeat_ego=True)
        with self.assertRaisesRegex(ValueError,'NON_MONOTONIC'):
            A.audit_bag(bag,capture,[10],self.root/'audit',synthetic=True)
        self.assertFalse((self.root/'audit').exists())
    def test_hash_tampering_rejected_before_output(self):
        bag,capture=self.fixture();data=json.loads(capture.read_text());data['bag_sha256']={}
        capture.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError,'BAG_HASH_MISMATCH'):
            A.audit_bag(bag,capture,[10],self.root/'audit',synthetic=True)
    def test_fixture_requires_explicit_label(self):
        bag,capture=self.fixture()
        with self.assertRaisesRegex(ValueError,'FIXTURE_MODE'):
            A.audit_bag(bag,capture,[10],self.root/'audit')
    def test_unavailable_tick_does_not_invent_frame(self):
        bag,capture=self.fixture()
        with self.assertRaisesRegex(ValueError,'EGO_TICKS_MISSING'):
            A.audit_bag(bag,capture,[99],self.root/'audit',synthetic=True)
    def test_output_inside_bag_rejected(self):
        bag,capture=self.fixture()
        with self.assertRaisesRegex(ValueError,'MODIFY_INPUTS'):
            A.audit_bag(bag,capture,[10],bag/'audit',synthetic=True)


if __name__=='__main__':unittest.main()
