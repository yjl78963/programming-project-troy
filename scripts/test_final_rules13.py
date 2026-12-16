import json
import unittest
from analyze_rules13 import boxes, iou, stationary_suffix, summarize_rows


def row(tick, prediction=(), truth=(), speed=0., reason='POSITION_UNCONFIRMED'):
    return dict(tick=str(tick),stamp_ns=str(tick*50_000_000),speed=str(speed),route_s='10',
        predictions_json=json.dumps(prediction),ground_truth_json=json.dumps(truth),
        detection_count='1',fusion_status=reason,risk_reason='FUSION_OBSERVATION_HOLD:'+reason,
        mode_reason='READY',risk_request_count='1',target_count='1',command_received='True',diagnostic_values_json='{}')


class Rules13Tests(unittest.TestCase):
    def test_iou_handles_invisible_gt_without_inventing_match(self):
        self.assertEqual(iou([0,0,5,5],None),0.)
        self.assertEqual(iou([0,0,5,5],[0,0,5,5]),1.)
        self.assertEqual(iou([0,0,5,5],[8,8,9,9]),0.)

    def test_real_truncated_person_is_not_counted_as_unmatched(self):
        p=dict(bbox=[0,450,50,660],score=.9)
        result=boxes([row(1,[p],[dict(bbox=p['bbox'])])])
        self.assertEqual(result['boxes_matching_visible_GT_iou_ge_half'],1)
        self.assertEqual(result['bbox_pixel_score']['xmin']['minimum'],0.)

    def test_detection_gap_counts_empty_not_positive_clearance(self):
        result=boxes([row(1),row(2)])
        self.assertEqual(result['received_empty_frames'],2)
        self.assertIsNone(result['bbox_pixel_score']['score'])
        self.assertNotIn('safe',result)

    def test_missing_detection_message_is_not_received_empty(self):
        r=row(1);r['detection_count']='0'
        result=boxes([r])
        self.assertEqual(result['received_empty_frames'],0)
        self.assertEqual(result['missing_or_invalid_detection_frames'],1)

    def test_identity_is_not_inferred_across_missing_tick(self):
        p=dict(bbox=[0,0,2,4],score=.8)
        result=boxes([row(1,[p]),row(3,[p])])
        self.assertIsNone(result['adjacent_frame_best_iou'])

    def test_stationary_suffix_starts_after_last_motion(self):
        rows=[row(1),row(2,speed=.2),row(3),row(4,speed=-.001)]
        self.assertEqual([r['tick'] for r in stationary_suffix(rows)],['3','4'])

    def test_latch_is_distinct_from_current_hold_with_request(self):
        rows=[row(1),row(2)]
        result=summarize_rows(rows)
        self.assertEqual(result['missing_risk_responses'],0)
        self.assertEqual(result['final_stationary_suffix']['mode_reasons'],{'READY':2})

    def test_missing_responses_are_not_silently_dropped(self):
        r=row(1);r.update(risk_request_count='0',target_count='0',command_received='False')
        result=summarize_rows([r])
        self.assertEqual(result['missing_risk_responses'],1)
        self.assertEqual(result['missing_targets'],1)
        self.assertEqual(result['missing_commands'],1)


if __name__=='__main__':unittest.main()
