"""Recorded-phase arithmetic fixtures; no CARLA simulation."""
from copy import deepcopy
import json
import unittest
from analyze_yield_sequence import prepare,sequence


def fixture():
    rows=[]
    for tick in range(1,81):
        stopped=6<=tick<=25 or 31<=tick<=60
        data={}
        if tick in (20,55):
            identifier=7 if tick==20 else 8
            data={'/planning/risk_status':[dict(values=dict(
                released_track_ids=str(identifier),
                release_evidence=json.dumps({str(identifier):dict(
                    basis='OBSERVED_OPPOSITE_SIDE',elapsed_ns=10**9,released=True)})))]}
        rows.append(dict(tick=str(tick),stamp_ns=str(10**11+tick*50_000_000),
            speed='0' if stopped else '.3',target_count='1',target_speed='0' if stopped else '1',
            risk_target_speed='0' if stopped else '1',mode='1',
            risk_decision='PEDESTRIAN_YIELD' if stopped else 'OCCLUSION_STOPPABLE',
            diagnostic_values_json=json.dumps(data)))
    def event(tick,name,actor=0):
        return dict(tick=tick,stamp_ns=10**11+tick*50_000_000,event=name,actor_id=actor)
    events=[event(5,'pedestrian_trigger',32),event(30,'pedestrian_trigger',33),
            event(79,'route_finished')]
    return rows,events


class SequenceTests(unittest.TestCase):
    def report(self,raw=None,events=None,threshold=.2):
        base_rows,base_events=fixture()
        return sequence(prepare(base_rows if raw is None else raw),base_events if events is None else events,
                        restart_speed=threshold)

    def test_two_distinct_children_all_phases_observed(self):
        result=self.report()
        self.assertTrue(result['sequence_observed'])
        self.assertEqual(result['phases'][0]['released_tracking_ids'],[7])
        self.assertEqual(result['phases'][0]['actor_id'],32)
        self.assertIsNone(result['scenario_passed'])
        self.assertIsNone(result['collision_log_complete'])

    def test_no_second_trigger_is_not_a_two_child_success(self):
        raw,events=fixture();events=events[:1]+events[2:]
        result=self.report(raw,events)
        self.assertFalse(result['sequence_observed'])
        self.assertFalse(result['checks']['expected_trigger_count'])

    def test_official_one_mps_restart_not_satisfied_by_point_three(self):
        result=self.report(threshold=1.)
        self.assertFalse(result['checks']['pedestrian_1_actual_restart'])
        self.assertFalse(result['checks']['second_trigger_after_first_restart'])

    def test_mrm_stop_does_not_count_as_normal_pedestrian_completion(self):
        raw,events=fixture();raw[35]['mode']='3'
        result=self.report(raw,events)
        self.assertFalse(result['checks']['no_MRM_MRC_in_sequence'])
        self.assertFalse(result['sequence_observed'])

    def test_no_release_evidence_is_unknown(self):
        raw,events=fixture()
        data=json.loads(raw[19]['diagnostic_values_json'])
        data['/planning/risk_status'][0]['values'].pop('release_evidence')
        raw[19]['diagnostic_values_json']=json.dumps(data)
        result=self.report(raw,events)
        self.assertIsNone(result['checks']['pedestrian_1_positive_clearance'])
        self.assertFalse(result['sequence_observed'])

    def test_missing_risk_decision_cannot_turn_zero_speed_into_yield(self):
        raw,events=fixture()
        for row in raw:row['risk_decision']=''
        self.assertFalse(self.report(raw,events)['checks']['pedestrian_1_pedestrian_stop_request'])

    def test_event_stamp_mismatch_and_duplicate_ticks_rejected(self):
        raw,events=fixture();events[0]['stamp_ns']+=1
        with self.assertRaises(ValueError):self.report(raw,events)
        raw,events=fixture();raw[10]['tick']=raw[9]['tick']
        with self.assertRaises(ValueError):self.report(raw,events)

    def test_missing_mode_and_collision_not_hidden(self):
        raw,events=fixture();raw[20]['mode']=''
        events.append(dict(tick=61,stamp_ns=10**11+61*50_000_000,event='collision',actor_id=33))
        result=self.report(raw,events)
        self.assertIsNone(result['checks']['no_MRM_MRC_in_sequence'])
        self.assertTrue(result['collision_observed'])
        self.assertIsNone(result['scenario_passed'])


if __name__=='__main__':
    unittest.main(verbosity=2)
