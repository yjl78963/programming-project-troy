"""Timeline guards for recorded F1 and common scenario review."""
from copy import deepcopy
import json
import unittest
from final_scenario_review import samples, fault_timeline, review, detection_metrics, observation_to_brake
from run_final_carla_validation import parser,commands

def raw():
    result=[]
    for tick in range(1,61):
        speed=8. if tick<18 else max(0.,8.-(tick-17)*.7)
        result.append(dict(tick=tick,stamp_ns=100_000_000_000+tick*50_000_000,
            route_s=float(tick),speed=speed,accel=-2. if 18<=tick<=29 else 0.,
            target_count=1,target_speed=0. if tick>=17 else 8.,source='zone',
            zone_target_speed=8.,zone_reason='lidar:APPROACH_LOWER_LIMIT',emergency=False,
            mode_count=1,mode=2 if tick>=17 else 1,cmd_count=1,brake=.5 if tick>=17 else 0.,
            throttle=0.,health_count=1,camera_ok=tick<17))
    return result

def fault():
    return dict(tick=11,stamp_ns=100_550_000_000,fault_id='F1',target='camera_front',active=True)

class ScenarioReviewTests(unittest.TestCase):
    def test_injection_health_MRM_command_motion_and_stop_are_separate(self):
        phase=fault_timeline(samples(raw()),[fault()])['phases'][0]
        self.assertEqual(phase['first_MRM']['tick'],17)
        self.assertEqual(phase['first_brake_command']['tick'],17)
        self.assertEqual(phase['first_measured_deceleration']['tick'],18)
        self.assertTrue(phase['deceleration_within_0p5s'])
        self.assertTrue(phase['stop_completed'])

    def test_late_physical_response_fails_even_if_command_was_early(self):
        rr=raw()
        for row in rr[10:23]:row.update(speed=8.,accel=0.)
        phase=fault_timeline(samples(rr),[fault()])['phases'][0]
        self.assertTrue(phase['first_brake_command']['delay_s']<.5)
        self.assertFalse(phase['deceleration_within_0p5s'])

    def test_stationary_injection_does_not_prove_stopping_performance(self):
        rr=raw()
        for row in rr:row.update(speed=0.,accel=0.)
        phase=fault_timeline(samples(rr),[fault()])['phases'][0]
        self.assertIsNone(phase['deceleration_within_0p5s'])
        self.assertIsNone(phase['stop_completed'])

    def test_missing_acceleration_and_duplicate_mode_remain_unknown(self):
        rr=raw();rr[17]['accel']=None;rr[16]['mode_count']=2
        phase=fault_timeline(samples(rr),[fault()])['phases'][0]
        self.assertIsNone(phase['deceleration_within_0p5s'])
        self.assertIsNone(phase['MRM_observed'])

    def test_existing_deceleration_is_not_attributed_to_fault(self):
        rr=raw();rr[9]['accel']=-1.
        phase=fault_timeline(samples(rr),[fault()])['phases'][0]
        self.assertTrue(phase['decelerating_before_injection'])
        self.assertIsNone(phase['deceleration_within_0p5s'])

    def test_visibility_receipt_and_missing_predictions_gate_recall(self):
        rr=raw()[:2]
        truth=[dict(object_id=7,bbox=[1.,1.,20.,40.],distance_m=15.,visible_pixels=100)]
        prediction=[dict(bbox=[1.,1.,20.,40.],score=.9,class_name='person')]
        for i,row in enumerate(rr):
            row.update(gt_visibility_frame_available=True,ground_truth_json=json.dumps(truth),
                predictions_json=json.dumps(prediction if i==0 else []))
        self.assertEqual(detection_metrics(samples(rr))['metrics']['recall'],.5)
        rr[1]['gt_visibility_frame_available']=False
        self.assertIsNone(detection_metrics(samples(rr))['metrics'])

    def test_reaction_requires_object_ID_link_and_new_braking(self):
        rr=raw()
        for row in rr:
            row.update(object_track_ids=json.dumps([7]) if row['tick']>=11 else '[]',
                       critical_track_id=7 if row['tick']==13 else 0,
                       risk_decision='PEDESTRIAN_YIELD' if row['tick']==13 else 'FREE')
            if row['tick']>=13:row['brake']=.5
        phase=observation_to_brake(samples(rr))['phases'][0]
        self.assertTrue(phase['at_most_two_ticks'])
        self.assertAlmostEqual(phase['delay_s'],.1)
        rr[9]['brake']=.5
        self.assertIsNone(observation_to_brake(samples(rr))['phases'][0]['delay_s'])

    def test_wrong_stamp_or_sequence_is_rejected(self):
        with self.assertRaisesRegex(ValueError,'STAMP_MISMATCH'):
            fault_timeline(samples(raw()),[dict(fault(),stamp_ns=1)])
        rr=raw();rr[4]['tick']=1
        with self.assertRaises(ValueError):samples(rr)

    def test_scenario_specific_lane_defaults_and_explicit_override(self):
        common=['--output','/tmp/no-output','--carla-root','/tmp/no-carla','--plan']
        for case,expected in [('s6_bus',(3.5,0,1)),('s6_van',(3.5,0,1)),
                              ('s1',(4.,1,0)),('s2_r1',(4.,1,0)),('s2_8',(3.5,1,0))]:
            args=parser().parse_args(['--case',case,*common]);commands(args)
            self.assertEqual((args.lane_width,args.left_lanes,args.right_lanes),expected)
        args=parser().parse_args(['--case','s6_bus',*common,'--left-lanes','2','--right-lanes','0'])
        commands(args);self.assertEqual(args.left_lanes,2)

    def test_incomplete_school_and_unmeasured_metrics_not_passed(self):
        scene=dict(id='S5',zones=[dict(type='SCHOOL_ZONE',s_start=10.,s_end=90.,speed_limit=8.33)])
        result=review(samples(raw()),[],[],scene,{})
        self.assertFalse(result['schools'][0]['coverage'])
        for name in ('scenario_passed','perception_judgment_50ms_confirmed'):
            self.assertIsNone(result[name])
        self.assertIsNone(result['visible_pedestrian_detection']['metrics'])


    def test_perception_judgment_span_is_inside_same_process_cycle(self):
        from final_validation_core import frame_metrics
        sample=dict(tick=1,stamp_ns=10)
        receipt=dict(tick=1,stamp_ns=10,start_ns=100,end_ns=300,pedestrians=[],
            command_received=True,perception_inputs_current=True,
            perception_judgment_start_ns=150,perception_judgment_end_ns=250)
        self.assertEqual(frame_metrics(sample,receipt)['perception_judgment_ns'],100)
        receipt['perception_inputs_current']=False
        self.assertIsNone(frame_metrics(sample,receipt)['perception_judgment_ns'])
        receipt['perception_judgment_end_ns']=350
        with self.assertRaises(ValueError):frame_metrics(sample,receipt)

if __name__=='__main__':
    unittest.main()
