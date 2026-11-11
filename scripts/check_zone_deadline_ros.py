#!/usr/bin/env python3
"""Force late calculations across ticks; exercise actual ROS publication guards."""
import argparse,json,struct,threading,time
from copy import deepcopy
from pathlib import Path
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2,PointField
import numpy as np
import check_occlusion_trials_ros as Q
from pp_planning.lidar_zone_trial import LidarZoneInfoManager
from pp_tracking.fusion_ros_adapter import xyz_array,xyz_points


def factory(**kw):
    params=kw.pop('parameter_overrides',[])
    return LidarZoneInfoManager(parameter_overrides=[*params,Parameter('lidar_sparse_recovery',value=True)],**kw)


def run():
    cases=[];Q.LidarZoneInfoManager=factory
    def exercise(name,test,**kw):
        h=Q.LidarHarness(**kw)
        try:
            extra=test(h);cases.append(dict(name=name,status='passed',observations=extra))
            print('ZONE_DEADLINE_CASE',name,'passed',flush=True)
        finally:h.close()
    def infos(h,tick):return [m for m in h.infos if m.tick==tick]
    def statuses(h,tick):return [dict((v.key,v.value) for v in s.values) for m in h.statuses for s in m.status if any(v.key=='tick' and v.value==str(tick) for v in s.values)]
    def late(h):
        for tick in range(1,6):h.step(tick)
        assert len(infos(h,5))==1 and infos(h,5)[0].occlusions
        prior=infos(h,5)[0].occlusions[0]
        gate=threading.Event();old=h.node.calculate
        def delayed(*args):
            gate.wait(timeout=1.);return old(*args)
        h.node.calculate=delayed
        try:
            for tick in (6,7):
                h.step(tick);values=infos(h,tick);assert len(values)==1
                c=values[0].occlusions[0]
                assert c==prior and not c.cleared
                s=statuses(h,tick)[-1];assert s['zone_source']=='PREVIOUS_CONFIRMED'
                assert float(s['publish_latency_ms'])<50.
        finally:gate.set()
        h.flush(.08)
        assert len(infos(h,6))==len(infos(h,7))==1
        assert any(x.get('event')=='COMPUTE_COMPLETED' for x in statuses(h,6))
        h.node.calculate=old;h.step(8)
        assert len(infos(h,8))==1
        # Session rewind cannot reuse the old confirmed snapshot or late result.
        h.step(1);assert len(infos(h,1))==2  # different session, same numeric tick
        assert infos(h,1)[-1].speed_limit==0. and not infos(h,1)[-1].occlusions
        return dict(late_ticks=[6,7],missing=0,duplicates=0,cleared=False,rewind_stop=True)
    exercise('confirmed_snapshot_deadline_late_result_no_duplicates_and_rewind',late)
    def startup(h):
        gate=threading.Event();old=h.node.calculate
        def delayed(*args):gate.wait(timeout=1.);return old(*args)
        h.node.calculate=delayed
        try:
            h.step(1);v=infos(h,1);assert len(v)==1 and not v[0].occlusions and v[0].speed_limit==0.
            assert any(m.tick==1 and m.speed==0. and m.reason=='LIDAR_UNKNOWN_STOP' for m in h.requests)
        finally:gate.set()
        h.flush(.08);assert len(infos(h,1))==1
        return dict(unknown_zone_limit=0,original_tick_republished=False)
    exercise('no_confirmed_startup_is_known_stop_not_free_space',startup)
    def late_sensor(h):
        for tick in range(1,6):h.step(tick)
        h.step(6,cloud=False)
        assert len(infos(h,6))==1
        # The current ZoneInfo is already sent. Late input still updates the
        # detector for the next tick, without reopening this publication.
        old=h.node.clouds[max(h.node.clouds)];msg=deepcopy(old)
        msg.header.stamp.nanosec=6*50_000_000
        h.cloud_pub.publish(msg);h.flush(.05)
        assert h.node.detector.last[0]==6 and len(infos(h,6))==1
        return dict(late_sensor_calculated=True,duplicate_publications=0)
    exercise('sensor_arriving_after_publication_updates_next_snapshot_once',late_sensor)
    def missing(h):
        h.step(1);v=infos(h,1);assert len(v)==1 and not v[0].occlusions and v[0].speed_limit==0.
        return dict(zone_count=1,unknown_stop=True)
    exercise('missing_TF_cannot_invent_candidate',missing,tf=False)
    exercise('missing_route_cannot_invent_candidate',missing,route=False)
    for big in (False,True):
        p=PointCloud2(height=2,width=2,point_step=24,row_step=56,is_bigendian=big)
        p.fields=[PointField(name=n,offset=i*8,datatype=8,count=1) for i,n in enumerate(('x','y','z'))]
        data=bytearray(112)
        for row in range(2):
            for col in range(2):struct.pack_into(('>' if big else '<')+'ddd',data,row*56+col*24,row,col,row+col+.3)
        p.data=bytes(data);np.testing.assert_array_equal(xyz_array(p,10),np.asarray(xyz_points(p,10)))
    cases.append(dict(name='vectorized_XYZ_preserves_endian_FLOAT64_and_row_padding',status='passed'))
    return dict(status='passed',synthetic_inputs=True,CARLA_started=False,cases=cases,case_count=len(cases))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    result=run();a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2)+'\n')
