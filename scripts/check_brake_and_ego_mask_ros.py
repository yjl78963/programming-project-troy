#!/usr/bin/env python3
"""Targeted ROS regressions for the reported faults; synthetic inputs, not real bag validation."""
import argparse
from copy import deepcopy
from html import escape
import json
from pathlib import Path
import struct
import tempfile
import traceback
import numpy as np
import rclpy
from sensor_msgs.msg import PointCloud2,PointField
from pp_msgs.msg import EgoState
from rosgraph_msgs.msg import Clock
import check_integration_recovery_ros as Q


def cloud_step(h,tick,ego_s,*,body_only=False):
    ego=EgoState(tick=tick,speed=0.,route_s=float(ego_s))
    ego.header.frame_id='map';ego.header.stamp.sec=100;ego.header.stamp.nanosec=tick*50_000_000
    ego.pose.position.x=float(ego_s);ego.pose.orientation.w=1.
    h.clock_pub.publish(Clock(clock=deepcopy(ego.header.stamp)))
    h.spin(lambda:h.node.get_clock().now().nanoseconds==h.node.stamp_ns(ego))
    body=[(x,y,z-1.6) for x in np.linspace(.1,2.5,30) for y in np.linspace(-1.1,1.1,30) for z in (.3,1.8)]
    van=[] if body_only else [(s-ego_s,y,z-1.6) for s in np.arange(52.,58.01,.25)
        for y in (-1.28,-1.7,-2.1) for z in (.3,1.8)]
    points=body+van
    msg=PointCloud2(header=deepcopy(ego.header),height=1,width=len(points),point_step=12,row_step=len(points)*12)
    msg.header.frame_id='lidar_top';msg.fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z'))]
    msg.data=b''.join(struct.pack('<fff',*p) for p in points)
    h.cloud_pub.publish(msg);h.ego_pub.publish(ego);h.flush(.05)


def run():
    cases=[]
    def exercise(name,factory,test):
        h=None
        try:
            h=factory();test(h);cases.append(dict(name=name,status='passed'))
            print('BRAKE_MASK_CASE='+name+':passed',flush=True)
        finally:
            if h is not None:h.close()
            elif rclpy.ok():rclpy.shutdown()
    def empty(h):
        h.ready();h.step(5,speed=8.,people=[(5.,0.,0.,0.,3)])
        assert h.aeb.brake_hold.active
        for tick,speed in ((6,7.2),(7,6.),(8,4.9)):
            target,_=h.step(tick,speed=speed,people=[])
            current=[m for m in h.requests if m.tick==tick]
            assert len(current)==1 and current[0].speed==0. and target.speed==0.
            assert current[0].reason.startswith('AEB_BRAKE_HOLD:')
        target,_=h.step(9,speed=.099,people=[])
        assert h.aeb.brake_hold.active and target.speed==0.
        assert any(m.tick==9 and m.reason.startswith('AEB_STOPPED_HOLD:') for m in h.requests)
    exercise('TTC_then_empty_lists_hold_zero_even_after_measured_stop',Q.aeb_harness,empty)
    def safe(h):
        h.ready();h.step(5,speed=8.,people=[(5.,0.,0.,0.,3)])
        for tick in (6,7,8):
            target,_=h.step(tick,speed=7.,people=[(50.,0.,0.,0.,3)])
            assert target.speed==(8. if tick==8 else 0.)
        assert not h.aeb.brake_hold.active
    exercise('three_current_safe_TTC_frames_release_brake',Q.aeb_harness,safe)
    def no_ttc(h):
        h.ready();h.step(5,speed=8.,people=[(5.,0.,0.,0.,3)])
        for tick in (6,7,8):
            target,_=h.step(tick,speed=7.,people=[(50.,20.,0.,0.,3)])
            assert target.speed==0. and h.aeb.brake_hold.safe_count==0
    exercise('nonempty_but_no_valid_TTC_does_not_credit_safe_streak',Q.aeb_harness,no_ttc)
    def rebound(h):
        h.ready();h.step(5,speed=8.,people=[(5.,0.,0.,0.,3)])
        target,_=h.step(6,speed=-.15,people=[])
        assert target.speed==0. and h.aeb.brake_hold.active
        target,_=h.step(7,speed=-.052,people=[])
        assert h.aeb.brake_hold.active and h.aeb.brake_hold.stopped and target.speed==0.
    exercise('hold_stop_uses_raw_magnitude_before_rebound_normalization',Q.aeb_harness,rebound)
    def missing(h):
        h.ready();h.step(5,speed=8.,people=[(5.,0.,0.,0.,3)])
        target,_=h.step(6,speed=6.,people=None)
        assert target.speed==0. and h.aeb.brake_hold.active and not h.supervisor.state.latched
        assert all(m.speed==0. for m in h.requests if m.tick==6)
    exercise('missing_objects_after_TTC_publish_known_brake_hold',Q.aeb_harness,missing)
    def stopped_missing(h):
        h.ready();h.step(5,speed=8.,people=[(5.,0.,0.,0.,3)])
        for tick in (6,7,8,9):
            target,_=h.step(tick,speed=-.002,people=None)
            current=[m for m in h.requests if m.tick==tick]
            assert len(current)==1 and current[0].speed==0. and current[0].reason.startswith('AEB_STOPPED_HOLD:')
            assert target.speed==0. and not h.supervisor.state.latched and h.aeb.brake_hold.safe_count==0
        for tick in (10,11,12):
            # A reobserved approaching person has a finite, safe TTC even with
            # stationary ego. A known empty array alone does not count.
            target,_=h.step(tick,speed=0.,people=[(50.,0.,-3.,0.,3)])
            assert target.speed==(8. if tick==12 else 0.)
        assert not h.aeb.brake_hold.active
    exercise('stopped_unknown_replies_once_and_releases_only_after_three_finite_safe_TTC',Q.aeb_harness,stopped_missing)
    def unlocalized(h):
        for tick in (1,2,3):h.step(tick,empty=True)
        h.step(4,empty=True)
        def moving(packet):packet['ego'].speed=8.
        h.step(5,x=5.,corrupt=moving);h.step(6,x=5.,corrupt=moving)
        assert h.aeb.brake_hold.active
        def unknown(packet):
            packet['ego'].speed=7.2
            box=packet['detections'].detections[0];box.x_min=500.;box.x_max=530.
        target=h.step(7,x=5.,corrupt=unknown)
        assert not any(m.tick==7 for m in h.outputs)
        assert any(s['tick']==7 and s['reason'].startswith('UNLOCALIZED_DETECTIONS_WITHHELD') for s in h.statuses)
        assert target.speed==0. and not h.supervisor.state.latched
        assert any(m.tick==7 and m.speed==0. and m.source=='aeb_baseline' for m in h.requests)
    exercise('unmatched_box_is_withheld_not_empty_and_AEB_stays_braking',Q.FullChain,unlocalized)
    def unknown_gap(h):
        for tick in (1,2,3,4):h.step(tick,empty=True)
        def moving(packet):packet['ego'].speed=8.
        h.step(5,x=5.,corrupt=moving);h.step(6,x=5.,corrupt=moving)
        def unknown(packet):
            packet['ego'].speed=7.2;box=packet['detections'].detections[0]
            box.x_min=500.;box.x_max=530.
        h.step(7,x=5.,corrupt=unknown)
        for tick in (8,9):
            h.step(tick,empty=True,corrupt=moving)
            assert not any(m.tick==tick for m in h.outputs)
            assert any(s['tick']==tick and s['reason'].startswith('UNLOCALIZED_DETECTION_GAP_WITHHELD') for s in h.statuses)
            requests=[m for m in h.requests if m.tick==tick and m.source=='aeb_baseline']
            assert len(requests)==1 and requests[0].speed==0.
    exercise('short_detector_gap_after_unlocalized_box_is_not_confirmed_empty',Q.FullChain,unknown_gap)
    Q.L.LidarZoneInfoManager=Q.lidar
    def self_points(h):
        for tick,ego_s in enumerate((30.,30.,30.,30.,30.,50.,51.,52.,52.74,53.5),1):
            cloud_step(h,tick,ego_s);h.spin(lambda:any(m.tick==tick for m in h.infos))
            c=h.infos[-1].occlusions[0]
            assert c.s_start==52. and c.s_end==58. and .2<c.lateral_gap<.5
        assert len({m.occlusions[0].obstacle_id for m in h.infos})==1
        assert any(v.key=='ego_points_removed' and int(v.value)==1800 for m in h.statuses for s in m.status for v in s.values)
    exercise('base_link_self_mask_keeps_van_gap_through_s_52_point_74',Q.L.LidarHarness,self_points)
    def body_only(h):
        cloud_step(h,1,30.,body_only=True);h.spin(lambda:bool(h.infos))
        assert not h.infos[0].occlusions
    exercise('valid_body_only_cloud_is_not_a_missing_sensor',Q.L.LidarHarness,body_only)
    return dict(status='passed',case_count=len(cases),cases=cases,synthetic_inputs=True,
        real_recorded_bags_replayed=False,CARLA_started=False)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/brake_ego_mask')
    args=p.parse_args();args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='brake_mask_',dir=args.output_root))
    try:result=run();code=0
    except Exception as error:result=dict(status='error',error=str(error),traceback=traceback.format_exc());code=1
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    (out/'index.html').write_text('<meta charset="utf-8"><h1>Brake and ego mask synthetic regressions</h1><pre>'+escape(json.dumps(result,ensure_ascii=False,indent=2))+'</pre>')
    print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+('BRAKE_EGO_MASK_ROS_CHECK_PASS' if code==0 else 'BRAKE_EGO_MASK_ROS_CHECK_FAIL'),flush=True)
    return code


if __name__=='__main__':raise SystemExit(main())
