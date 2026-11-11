#!/usr/bin/env python3
"""Acceptance criteria fixtures; not real CARLA evidence."""
import unittest
from replay_full_sensor_bag import summarize_lidar,summarize_aeb,summarize_zone,summarize_stopped_hold


def lidar_row(tick,s,gap=.3,present=True):
    return dict(tick=tick,stamp_ns=tick*50_000_000,ego_s=s,zone_info_messages=1,occluder_status='PUBLISHED',
        candidates=[dict(id=9,s_start=52.,s_end=58.,lateral_gap=gap,stationary_confirmed=True)] if present else [])


def aeb_row(tick,speed=1.,reason='AEB_TTC',objects=None,responses=1):
    return dict(tick=tick,stamp_ns=tick*50_000_000,ego_s=55.,ego_speed=speed,
        raw_aeb_reason=reason,ttc=.3 if reason=='AEB_TTC' else None,
        aeb_braking=responses==1,aeb_reason='AEB_BRAKE_HOLD',aeb_response_missing=responses==0,aeb_response_count=responses,
        objects_count=None if objects is None else objects,objects_message_counts=[] if objects is None else [objects],
        objects_publish_state='미발행' if objects is None else '빈 목록 발행' if objects==0 else '발행',
        fusion_status='WITHHELD' if objects is None else 'PUBLISHED',brake_hold_active=abs(speed)>=.1,
        brake_transition='STOPPED' if abs(speed)<.1 else 'BRAKING')


class Criteria(unittest.TestCase):
    def test_normal_retirement_after_s61_is_not_candidate_loss(self):
        r=summarize_lidar([lidar_row(1,51.),lidar_row(2,52.8),lidar_row(3,60.9),lidar_row(4,61.1,present=False)])
        self.assertTrue(all(r['checks'].values()));self.assertEqual(r['normal_post_pass_retirement']['tick'],4)
    def test_loss_before_s61_fails(self):
        r=summarize_lidar([lidar_row(1,51.),lidar_row(2,52.8),lidar_row(3,60.9,present=False),lidar_row(4,62.,present=False)])
        self.assertFalse(r['checks']['no_missing_candidate_in_passing_segment']);self.assertEqual(r['first_failure']['tick'],3)
    def test_early_bad_confirmed_gap_is_not_skipped(self):
        r=summarize_lidar([lidar_row(1,51.,gap=.6),lidar_row(2,52.8),lidar_row(3,60.9),lidar_row(4,62.,present=False)])
        self.assertEqual(r['first_failure']['tick'],1)
    def test_stopping_before_full_pass_does_not_count_as_pass(self):
        r=summarize_lidar([lidar_row(1,51.),lidar_row(2,52.8),lidar_row(3,60.9)])
        self.assertFalse(r['checks']['complete_passing_segment'])
    def test_withheld_objects_and_known_aeb_braking_pass(self):
        rows=[aeb_row(10,objects=1),aeb_row(11,reason='REPLY_DEADLINE:OBJECTS'),aeb_row(12,speed=.05,reason='PERSON_OBSERVATION_UNCONFIRMED')]
        r=summarize_aeb(rows,12);self.assertTrue(all(r['checks'].values()));self.assertEqual(r['through_stop']['withheld_objects_ticks'],[11,12])
    def test_actual_empty_objects_fail_even_with_braking(self):
        rows=[aeb_row(10,objects=1),aeb_row(11,objects=0),aeb_row(12,speed=.05)]
        r=summarize_aeb(rows,12);self.assertFalse(r['through_stop']['passed']);self.assertEqual(r['through_stop']['empty_objects_ticks'],[11])
    def test_missing_aeb_at_stop_is_reported(self):
        r=summarize_aeb([aeb_row(10),aeb_row(11,speed=.05,responses=0)],11)
        self.assertFalse(r['through_stop']['passed']);self.assertEqual(r['through_stop']['missing_aeb_response_ticks'],[11])
    def test_negative_speed_magnitude_point15_is_not_stopped(self):
        r=summarize_aeb([aeb_row(10),aeb_row(11,speed=-.15),aeb_row(12,speed=-.052)],12)
        self.assertEqual(r['first_measured_stop']['tick'],12)
    def test_requested_tick_needs_no_new_TTC_trigger(self):
        r=summarize_aeb([aeb_row(10),aeb_row(11,reason='REPLY_DEADLINE:OBJECTS'),aeb_row(12,speed=.05,reason='PERSON_OBSERVATION_UNCONFIRMED')],12)
        self.assertTrue(r['through_requested_tick']['passed'])
    def test_duplicate_aeb_request_fails(self):
        r=summarize_aeb([aeb_row(10),aeb_row(11,speed=.05,responses=2)],11)
        self.assertEqual(r['through_stop']['invalid_aeb_response_multiplicity_ticks'],[11])
    def test_stopped_audit_does_not_hide_missing_response_after_stop(self):
        r=summarize_stopped_hold([aeb_row(10),aeb_row(11,speed=.05),aeb_row(12,speed=.01,responses=0)],12)
        self.assertFalse(r['checks']['every_AEB_response_once'])
        self.assertEqual(r['stopped_hold_window']['missing_response_ticks'],[12])
    def test_zone_partial_route_reports_coverage_and_maximum_independently(self):
        rows=[lidar_row(1,52.8),lidar_row(2,53.)]
        for row in rows:row.update(processing_ms=10.,publish_latency_ms=20.,reused_confirmed=False,unknown_stop=False,zone_occlusions=[])
        r=summarize_zone(rows);self.assertTrue(all(r['checks'].values()))
        self.assertFalse(r['geometry']['checks']['complete_passing_segment'])
        rows[-1]['processing_ms']=51.
        self.assertFalse(summarize_zone(rows)['checks']['processing_target_50ms'])
if __name__=='__main__':unittest.main()
