#!/usr/bin/env python3
"""Hand-counted synthetic tests for the new detection metric core; no ROS or YOLO."""
import argparse
from dataclasses import replace
import csv
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/pp_eval'))
from pp_eval.detection_metrics_core import Frame, Policy, Prediction, Truth, evaluate, iou

A, B, C = (0, 0, 10, 10), (30, 0, 40, 10), (100, 0, 110, 10)
def gt(identifier=1, bbox=A, distance=10.0, pixels=100):
    return Truth(identifier, bbox, distance, pixels)
def frame(tick=1, truth=(), predictions=()):
    return Frame(tick, 1_000_000_000+tick*100_000_000, truth, predictions)
def counts(*args):
    return evaluate(args)['counts_on_complete_frames']
def fixture():
    return [frame(1, (gt(), gt(2, B, 20.0)), (Prediction(A, .9), Prediction(A, .8), Prediction(C, .7))),
            frame(2, (), (Prediction(C),)),
            frame(3, (gt(), gt(2, B, 20.0)), (Prediction(A), Prediction(B))),
            frame(4, (gt(3, C, 31.0),), (Prediction(C),)), frame(5, (gt(4),), ())]


class MetricTests(unittest.TestCase):
    def test_iou_geometry(self):
        self.assertEqual(iou(A, A), 1.0)
        self.assertEqual(iou(A, B), 0.0)
        self.assertAlmostEqual(iou(A, (5, 0, 15, 10)), 1/3)
    def test_multiple_people(self):
        self.assertEqual(counts(frame(truth=(gt(), gt(2, B)), predictions=(Prediction(A), Prediction(B))))['tp'], 2)
    def test_duplicate_prediction(self):
        r=counts(frame(truth=(gt(),), predictions=(Prediction(A), Prediction(A))))
        self.assertEqual((r['tp'], r['fp'], r['fn']), (1, 1, 0))
    def test_one_prediction_cannot_hit_two_people(self):
        r=counts(frame(truth=(gt(), gt(2)), predictions=(Prediction(A),)))
        self.assertEqual((r['tp'], r['fn']), (1, 1))
    def test_maximum_cardinality_not_greedy(self):
        r=counts(frame(truth=(gt(), gt(2, (6,0,16,10))),
                       predictions=(Prediction((3,0,13,10), .9), Prediction(A, .8))))
        self.assertEqual(r['tp'], 2)
    def test_background_frame_counts_fp(self):
        r=evaluate([frame(predictions=(Prediction(A),))])
        self.assertEqual(r['counts_on_complete_frames']['fp'], 1)
        self.assertEqual(r['metrics'],dict(precision=0.0,recall=None,f1=0.0))
    def test_received_empty_is_fn(self):
        r=evaluate([frame(truth=(gt(),))])
        self.assertEqual(r['counts_on_complete_frames']['fn'], 1)
        self.assertEqual(r['metrics'],dict(precision=None,recall=0.0,f1=0.0))
    def test_missing_prediction_is_not_empty(self):
        r=evaluate([frame(truth=(gt(),), predictions=None)])
        self.assertEqual(r['coverage']['missing_prediction_frames'], 1)
        self.assertIsNone(r['metrics'])
        self.assertIsNone(r['frames'][0]['fn'])
    def test_missing_gt_blocks_metrics(self):
        self.assertIsNone(evaluate([frame(truth=None)])['metrics'])
    def test_partial_input_blocks_summary(self):
        r=evaluate([frame(1, (gt(),), (Prediction(A),)), frame(2, None, ())])
        self.assertEqual(r['counts_on_complete_frames']['tp'], 1)
        self.assertIsNone(r['metrics'])
        self.assertIsNone(r['per_object'])
    def test_no_denominator_is_null(self):
        r=evaluate([frame()])
        self.assertEqual(r['metrics'], dict(precision=None, recall=None, f1=None))
    def test_empty_dataset_incomplete(self):
        self.assertEqual(evaluate([])['status'], 'incomplete')
    def test_range_and_visibility_boundaries(self):
        self.assertEqual(counts(frame(truth=(gt(distance=30.0,pixels=40),), predictions=(Prediction(A),)))['tp'], 1)
        for distance,pixels in ((30.01,40),(30.0,39)):
            with self.subTest(distance=distance,pixels=pixels):
                r=counts(frame(truth=(gt(distance=distance,pixels=pixels),), predictions=(Prediction(A),)))
                self.assertEqual((r['tp'],r['fp'],r['fn'],r['ignored_predictions']), (0,0,0,1))
    def test_hidden_gt_has_no_eligible_target(self):
        r=counts(frame(truth=(gt(bbox=None,pixels=0),)))
        self.assertEqual(r['eligible_gt'], 0)
    def test_class_and_confidence_filter(self):
        r=counts(frame(truth=(gt(),), predictions=(Prediction(A,.24), Prediction(A,.9,'car'))))
        self.assertEqual((r['tp'],r['fp'],r['fn']), (0,0,1))
        self.assertEqual(counts(frame(truth=(gt(),), predictions=(Prediction(A,.25),)))['tp'], 1)
        matched=evaluate([frame(truth=(gt(),), predictions=(Prediction(A,.9,'car'), Prediction(A,.9)))])
        self.assertEqual(matched['frames'][0]['matches'][0]['prediction_index'], 1)
    def test_first_detection_per_id(self):
        r=evaluate(fixture())
        person=next(p for p in r['per_object'] if p['gt_id']==2)
        self.assertEqual(person['first_detection']['tick'], 3)
        self.assertAlmostEqual(person['first_detection']['delay_seconds'], .2)
        self.assertIsNone(next(p for p in r['per_object'] if p['gt_id']==4)['first_detection'])
    def test_duplicate_or_rewound_frames_rejected(self):
        for frames in ([frame(), frame()], [frame(2),frame(1)], [frame(), replace(frame(2),stamp_ns=1)]):
            with self.subTest(frames=frames), self.assertRaises(ValueError):
                evaluate(frames)
    def test_invalid_data_rejected(self):
        invalid=[frame(truth=(gt(),gt())), frame(truth=(gt(distance=-1),)),
                 frame(truth=(gt(pixels=-1),)), frame(predictions=(Prediction((0,0,0,1)),)),
                 frame(predictions=(Prediction(A,float('nan')),)), frame(predictions=(Prediction(A,1.1),)),
                 frame(truth=tuple(gt(i) for i in range(257)))]
        for item in invalid:
            with self.subTest(item=item), self.assertRaises(ValueError):
                evaluate([item])
    def test_invalid_policy_rejected(self):
        for p in (Policy(iou_threshold=0), Policy(confidence_threshold=2), Policy(max_range_m=-1), Policy(min_visible_pixels=0)):
            with self.subTest(policy=p), self.assertRaises(ValueError):
                evaluate([],p)
        report=evaluate([frame()])
        report['policy']['iou_threshold']=0
        self.assertEqual(evaluate([frame()])['policy']['iou_threshold'], .5)
    def test_hand_count_totals(self):
        r=evaluate(fixture())
        self.assertEqual(r['counts_on_complete_frames'], dict(tp=3,fp=3,fn=2,ignored_predictions=1,eligible_gt=5))
        self.assertEqual(r['metrics']['precision'], .5)
        self.assertEqual(r['metrics']['recall'], .6)
        self.assertAlmostEqual(r['metrics']['f1'], 6/11)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day8')
    args=parser.parse_args()
    args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='detection_metrics_',dir=args.output_root))
    result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(MetricTests))
    report=dict(status='failed',scope='Hand-counted synthetic fixture only',real_model_performance_evaluated=False,
                tests_run=result.testsRun, failures=len(result.failures), errors=len(result.errors))
    if result.wasSuccessful():
        calculated=evaluate(fixture())
        report.update(status='passed',example=calculated)
        with (out/'frames.csv').open('w',newline='') as stream:
            keys=('tick','stamp_ns','status','tp','fp','fn','ignored_predictions','eligible_gt')
            writer=csv.DictWriter(stream,fieldnames=keys,extrasaction='ignore')
            writer.writeheader()
            writer.writerows(calculated['frames'])
        print('SYNTHETIC_EXAMPLE: TP=3 FP=3 FN=2; precision=0.500 recall=0.600 f1=0.545455',flush=True)
    (out/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print('RESULT_DIR='+str(out),flush=True)
    print('DETECTION_METRICS_CORE_CHECK_PASS' if result.wasSuccessful() else 'DETECTION_METRICS_CORE_CHECK_FAIL',flush=True)
    return 0 if result.wasSuccessful() else 1


if __name__=='__main__':
    raise SystemExit(main())
