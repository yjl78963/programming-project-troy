#!/usr/bin/env python3
"""Synthetic ROS CDR/bag tests for detection evaluation. Never a real model score."""
import argparse
from copy import deepcopy
import csv
import gc
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/pp_eval'))
from pp_eval.detection_bag import EGO, GT, DET, TYPES, evaluate_bag, frame_from_messages
from pp_eval.detection_metrics_core import evaluate
from check_detection_metrics import fixture
from pp_msgs.msg import Actor, ActorArray, Detection2D, Detection2DArray, EgoState
from rclpy.serialization import serialize_message
import rosbag2_py


def messages(frame):
    ego=EgoState(tick=frame.tick)
    ego.header.frame_id='map'
    ego.header.stamp.sec,ego.header.stamp.nanosec=divmod(frame.stamp_ns,1_000_000_000)
    ego.pose.position.x,ego.pose.position.y,ego.pose.orientation.w=100.0,20.0,1.0
    truth=ActorArray(header=deepcopy(ego.header),tick=frame.tick)
    for item in frame.ground_truth or ():
        actor=Actor(carla_id=item.object_id,type='walker',visible_pixels=item.visible_pixels)
        actor.pose.position.x=100.0+item.distance_m
        actor.pose.position.y=20.0
        actor.pose.orientation.w=1.0
        actor.visible_bbox=[float(v) for v in (item.bbox or (0.0,0.0,0.0,0.0))]
        truth.actors.append(actor)
    detected=Detection2DArray(header=deepcopy(ego.header),tick=frame.tick)
    detected.header.frame_id='camera_front_optical'
    for item in frame.predictions or ():
        detected.detections.append(Detection2D(class_name=item.class_name,score=float(item.score),
            x_min=float(item.bbox[0]),y_min=float(item.bbox[1]),
            x_max=float(item.bbox[2]),y_max=float(item.bbox[3])))
    return ego,truth,detected


def write_bag(path, *, omit=(), duplicate=False, orphan=False):
    writer=rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
    for topic,typename in TYPES.items():
        if (topic,None) not in omit:
            writer.create_topic(rosbag2_py.TopicMetadata(name=topic,type=typename,serialization_format='cdr'))
    for frame in fixture():
        ego,truth,detected=messages(frame)
        for topic,message in ((GT,truth),(DET,detected),(EGO,ego)):
            if (topic,None) not in omit and (topic,frame.tick) not in omit:
                writer.write(topic,serialize_message(message),frame.stamp_ns)
                if duplicate and topic==DET and frame.tick==1:
                    writer.write(topic,serialize_message(message),frame.stamp_ns+1)
    if orphan:
        ego,truth,detected=messages(fixture()[0])
        detected.tick=99
        writer.write(DET,serialize_message(detected),2_000_000_000)
    del writer
    gc.collect()
    (path/'evaluation_fixture.json').write_text(json.dumps(dict(origin='synthetic_handcount',
        gt_visibility_confirmed=True,note='Constructed ROS messages; no image or model inference'),indent=2)+'\n')


class AdapterTests(unittest.TestCase):
    root=None
    def bag(self,name,**kwargs):
        path=self.root/name
        write_bag(path,**kwargs)
        return path
    def test_ros_messages_match_hand_counts(self):
        converted=[frame_from_messages(*messages(f)) for f in fixture()]
        self.assertEqual(evaluate(converted)['counts_on_complete_frames'],evaluate(fixture())['counts_on_complete_frames'])
    def test_received_empty_truth_counts_fp(self):
        f=frame_from_messages(*messages(fixture()[1]))
        self.assertEqual(f.ground_truth,())
        self.assertEqual(evaluate([f])['counts_on_complete_frames']['fp'],1)
    def test_missing_is_none(self):
        ego,truth,detected=messages(fixture()[0])
        self.assertIsNone(frame_from_messages(ego,None,detected).ground_truth)
        self.assertIsNone(frame_from_messages(ego,truth,None).predictions)
    def test_frame_names_rejected(self):
        for index in range(3):
            data=list(messages(fixture()[0]))
            data[index].header.frame_id='wrong'
            with self.subTest(index=index),self.assertRaises(ValueError):
                frame_from_messages(*data)
    def test_tick_and_stamp_rejected(self):
        for index in (1,2):
            for field in ('tick','stamp'):
                data=list(messages(fixture()[0]))
                if field=='tick': data[index].tick+=1
                else: data[index].header.stamp.nanosec+=1
                with self.subTest(index=index,field=field),self.assertRaises(ValueError):
                    frame_from_messages(*data)
    def test_planar_map_distance(self):
        ego,truth,detected=messages(fixture()[0])
        truth.actors[0].pose.position.x,truth.actors[0].pose.position.y=103.0,24.0
        truth.actors[0].pose.position.z=100.0
        self.assertEqual(frame_from_messages(ego,truth,detected).ground_truth[0].distance_m,5.0)
    def test_non_walker_not_person_gt(self):
        ego,truth,detected=messages(fixture()[0])
        truth.actors[0].type='vehicle'
        self.assertEqual(len(frame_from_messages(ego,truth,detected).ground_truth),1)
    def test_bad_position_rejected(self):
        ego,truth,detected=messages(fixture()[0])
        truth.actors[0].pose.position.x=float('nan')
        with self.assertRaises(ValueError): frame_from_messages(ego,truth,detected)
    def test_bag_roundtrip(self):
        r=evaluate_bag(self.bag('positive'),visibility_confirmed=True)
        self.assertEqual(r['status'],'complete')
        self.assertEqual(r['selected_topic_counts'],{EGO:5,GT:5,DET:5})
        self.assertEqual(r['counts_on_complete_frames'],evaluate(fixture())['counts_on_complete_frames'])
        self.assertEqual(r['metrics']['recall'],.6)
    def test_missing_detection_incomplete(self):
        r=evaluate_bag(self.bag('missing_detection',omit=((DET,5),)),visibility_confirmed=True)
        self.assertEqual(r['coverage']['missing_prediction_frames'],1)
        self.assertIsNone(r['metrics'])
    def test_no_gt_topic_incomplete(self):
        r=evaluate_bag(self.bag('no_gt',omit=((GT,None),)),visibility_confirmed=True)
        self.assertEqual(r['coverage']['missing_gt_frames'],5)
        self.assertIsNone(r['metrics'])
    def test_visibility_unknown_blocks_metrics(self):
        r=evaluate_bag(self.bag('unknown_visibility'))
        self.assertIn('GT_VISIBILITY_UNCONFIRMED',r['blocking_reasons'])
        self.assertIsNone(r['metrics'])
    def test_duplicate_rejected(self):
        with self.assertRaises(ValueError):
            evaluate_bag(self.bag('duplicate',duplicate=True),visibility_confirmed=True)
    def test_orphan_rejected(self):
        with self.assertRaises(ValueError):
            evaluate_bag(self.bag('orphan',orphan=True),visibility_confirmed=True)
    def test_scan_limit_not_complete(self):
        bag=self.bag('limit')
        for maximum in (1,3,4):
            with self.subTest(maximum=maximum):
                r=evaluate_bag(bag,visibility_confirmed=True,max_messages=maximum)
                self.assertIn('SCAN_LIMIT_REACHED',r['blocking_reasons'])
                self.assertIsNone(r['metrics'])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day8')
    args=parser.parse_args()
    args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='detection_bag_',dir=args.output_root))
    AdapterTests.root=out/'test_bags'
    AdapterTests.root.mkdir()
    result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(AdapterTests))
    report=dict(status='failed',scope='Synthetic ROS message and sqlite3 bag adapter check',
        real_model_performance_evaluated=False,tests_run=result.testsRun,
        failures=len(result.failures),errors=len(result.errors))
    if result.wasSuccessful():
        example=evaluate_bag(AdapterTests.root/'positive',visibility_confirmed=True)
        example.update(origin='synthetic_handcount_fixture',real_model_performance_evaluated=False)
        report.update(status='passed',example=example)
        with (out/'frames.csv').open('w',newline='') as stream:
            writer=csv.DictWriter(stream,fieldnames=('tick','status','tp','fp','fn'),extrasaction='ignore')
            writer.writeheader();writer.writerows(example['frames'])
        print('SYNTHETIC_BAG_EXAMPLE: TP=3 FP=3 FN=2; recall=0.600',flush=True)
    (out/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print('RESULT_DIR='+str(out),flush=True)
    print('DETECTION_BAG_CHECK_PASS' if result.wasSuccessful() else 'DETECTION_BAG_CHECK_FAIL',flush=True)
    return 0 if result.wasSuccessful() else 1


if __name__=='__main__':
    raise SystemExit(main())
